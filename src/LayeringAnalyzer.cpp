/*
* Copyright (c) 2026, 武汉际上导航科技有限公司
* All rights reserved.
*
* 文件名称：LayeringAnalyzer.cpp
* 文件标识：见 LayeringAnalyzer.h
* 摘    要：分层评估的实现：单元级评估（按来源的 RANSAC、贴近单元边界时的合并评估、参考平面、
*           点带位置、层间错位）、局部地面高程、分类、立面聚合、地物生成。
*
* 当前版本：1.0
* 作    者：wusha
* 完成日期：2026年11月27日
*/

#include "LayeringAnalyzer.h"
#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <thread>
#include <unordered_set>
#include "LayeringError.h"

// 三个坐标轴上的单位位移
const vec3d CLayeringAnalyzer::arrAxisUnit[3] = {vec3d(1.0, 0.0, 0.0), vec3d(0.0, 1.0, 0.0), vec3d(0.0, 0.0, 1.0)};

i4 CLayeringAnalyzer::Evaluate(const CCellAccumulator::RowMap& mapRows, const STEvaluateParams& theParams,
                               STAnalysisResult& theResult)
{
    // 入口检查：单元边长、内点距离为正，线程数不少于 1
    if ((theParams.m_f8CellM <= 0.0) || (theParams.m_f8RansacTolM <= 0.0) || (theParams.m_i4ThreadCount < 1))
    {
        return LV_ERR_CONFIG;
    }

    // 保留数据标识，清掉旧结果
    theResult.m_vecCells.clear();
    theResult.m_vecFits.clear();
    theResult.m_vecPatches.clear();
    theResult.m_f8CellM = theParams.m_f8CellM;
    theResult.m_f8RansacTolM = theParams.m_f8RansacTolM;
    theResult.m_vec3iBase = theParams.m_vec3iBase;
    if (mapRows.empty())
    {
        return LV_ERR_NO_DATA;
    }

    // 统计行按行键排序：行键的高 60 位是单元键，同一单元的行相邻
    std::vector<const STStatsRow*> vecRows;
    vecRows.reserve(mapRows.size());
    for (const CCellAccumulator::RowMap::value_type& thePair : mapRows)
    {
        vecRows.push_back(&thePair.second);
    }
    std::sort(vecRows.begin(), vecRows.end(),
        [](const STStatsRow* pRowA, const STStatsRow* pRowB) { return pRowA->m_u64Key < pRowB->m_u64Key; });
    return EvaluateSorted(vecRows, theParams, theResult);
}

i4 CLayeringAnalyzer::EvaluateSorted(const std::vector<const STStatsRow*>& vecRows, const STEvaluateParams& theParams,
                                     STAnalysisResult& theResult)
{
    // 1. 分段并行评估：段边界不拆开同一单元的行（先在 size_t 下取 min，避免行数超 INT_MAX 时截断）
    const size_t u4ReqThreads = (theParams.m_i4ThreadCount > 0)
        ? static_cast<size_t>(theParams.m_i4ThreadCount) : static_cast<size_t>(1);
    const i4 i4ThreadCount = static_cast<i4>((std::min<size_t>)(u4ReqThreads, vecRows.size()));
    std::vector<size_t> vecBegin(static_cast<size_t>(i4ThreadCount) + 1, 0);
    std::vector<STEvalOutput> vecOutput(static_cast<size_t>(i4ThreadCount));
    for (i4 i = 0; i <= i4ThreadCount; ++i)
    {
        size_t u4Pos = static_cast<size_t>(i) * vecRows.size() / static_cast<size_t>(i4ThreadCount);
        while ((u4Pos > 0) && (u4Pos < vecRows.size())
            && ((vecRows[u4Pos]->m_u64Key >> 4) == (vecRows[u4Pos - 1]->m_u64Key >> 4)))
        {
            ++u4Pos;
        }
        vecBegin[static_cast<size_t>(i)] = u4Pos;
    }

    // 主线程算第 0 段，其余各段各开一个线程；进度与取消标志由各段共用
    std::atomic<size_t> u4Done(0);
    std::atomic<i4> i4LastPercent(0);
    std::atomic<bool> bCancel(false);
    for (i4 i = 0; i < i4ThreadCount; ++i)
    {
        vecOutput[static_cast<size_t>(i)].m_pu4Done = &u4Done;
        vecOutput[static_cast<size_t>(i)].m_pi4LastPercent = &i4LastPercent;
        vecOutput[static_cast<size_t>(i)].m_pbCancel = &bCancel;
    }
    m_pParams = &theParams;
    std::vector<std::thread> vecThreads;
    try
    {
        for (i4 i = 1; i < i4ThreadCount; ++i)
        {
            vecThreads.emplace_back(&CLayeringAnalyzer::EvaluateRange, this, std::cref(vecRows),
                vecBegin[static_cast<size_t>(i)], vecBegin[static_cast<size_t>(i) + 1],
                std::ref(vecOutput[static_cast<size_t>(i)]));
        }
    }
    catch (...)
    {
        bCancel.store(true);
        for (std::thread& theThread : vecThreads)
        {
            if (theThread.joinable())
            {
                theThread.join();
            }
        }
        m_pParams = NULL;
        return LV_ERR_IO;
    }
    EvaluateRange(vecRows, vecBegin[0], vecBegin[1], vecOutput[0]);
    for (std::thread& theThread : vecThreads)
    {
        theThread.join();
    }
    if (bCancel.load())
    {
        m_pParams = NULL;
        return LV_ERR_CANCELLED;
    }

    // 2. 汇总各段：段内、段间都按单元键升序；去掉合并评估的重复结果
    for (i4 i = 0; i < i4ThreadCount; ++i)
    {
        AppendOutput(vecOutput[static_cast<size_t>(i)], theResult);
    }
    DropDuplicateMerged(theResult);
    if (theResult.m_vecCells.empty())
    {
        m_pParams = NULL;
        return LV_ERR_NO_DATA;
    }

    // 3. 局部地面高程、分类、立面聚合（在统一片平面上重算片级点带与错位）
    i4 i4Ret = EstimateGround(theResult.m_vecCells);
    if (LV_OK == i4Ret)
    {
        ClassifyCells(theResult);
        i4Ret = BuildPatches(vecRows, theResult);
    }
    m_mapGround.clear();
    m_pParams = NULL;
    return i4Ret;
}

void CLayeringAnalyzer::AppendOutput(const STEvalOutput& theOutput, STAnalysisResult& theResult)
{
    // 拟合结果的起点加上偏移
    const i4 i4FitOffset = static_cast<i4>(theResult.m_vecFits.size());
    theResult.m_vecCells.reserve(theResult.m_vecCells.size() + theOutput.m_vecCells.size());
    theResult.m_vecFits.reserve(theResult.m_vecFits.size() + theOutput.m_vecFits.size());
    for (const STCellResult& theCell : theOutput.m_vecCells)
    {
        theResult.m_vecCells.push_back(theCell);
        theResult.m_vecCells.back().m_i4FitBegin += i4FitOffset;
    }
    theResult.m_vecFits.insert(theResult.m_vecFits.end(), theOutput.m_vecFits.begin(), theOutput.m_vecFits.end());
}

void CLayeringAnalyzer::ReportEval(STEvalOutput& theOutput, size_t u4Total, size_t u4Add) const
{
    // 进度 = 已评估的统计行数 / 总行数；每涨 1% 至多报告一次
    const size_t u4Done = theOutput.m_pu4Done->fetch_add(u4Add) + u4Add;
    if (!m_pParams->m_fnProgress)
    {
        return;
    }
    const i4 i4Percent = static_cast<i4>(u4Done * 100 / u4Total);
    i4 i4Last = theOutput.m_pi4LastPercent->load();
    while (i4Percent > i4Last)
    {
        if (theOutput.m_pi4LastPercent->compare_exchange_weak(i4Last, i4Percent))
        {
            if (!m_pParams->m_fnProgress(i4Percent))
            {
                theOutput.m_pbCancel->store(true);
            }
            break;
        }
    }
}

i4 CLayeringAnalyzer::EvaluateRange(const std::vector<const STStatsRow*>& vecRows, size_t u4Begin, size_t u4End,
                                    STEvalOutput& theOutput)
{
    STEvalContext theContext;
    theContext.m_pvecRows = &vecRows;
    i4 i4CellCount = 0;
    size_t u4BatchRows = 0;
    size_t u4Pos = u4Begin;
    while (u4Pos < u4End)
    {
        // 每 1024 个单元报告一次进度、检查一次取消
        ++i4CellCount;
        if (0 == (i4CellCount & 0x3FF))
        {
            if (theOutput.m_pbCancel->load())
            {
                return LV_ERR_CANCELLED;
            }
            ReportEval(theOutput, vecRows.size(), u4BatchRows);
            u4BatchRows = 0;
        }

        // 同一单元的行相邻：找出本单元的行范围
        const CELLKEY i8Key = static_cast<CELLKEY>(vecRows[u4Pos]->m_u64Key >> 4);
        size_t u4Next = u4Pos + 1;
        while ((u4Next < u4End) && (i8Key == static_cast<CELLKEY>(vecRows[u4Next]->m_u64Key >> 4)))
        {
            ++u4Next;
        }
        u4BatchRows += (u4Next - u4Pos);
        STCellResult theCell;
        theCell.m_u64Key = i8Key;
        const i4 i4Ret = EvaluateCell(&vecRows[u4Pos], static_cast<i4>(u4Next - u4Pos), theCell, theContext);
        if (LV_OK == i4Ret)
        {
            // 拟合结果追加到本段
            theCell.m_i4FitBegin = static_cast<i4>(theOutput.m_vecFits.size());
            theCell.m_i4FitCount = static_cast<i4>(theContext.m_vecCellFits.size());
            theOutput.m_vecFits.insert(theOutput.m_vecFits.end(), theContext.m_vecCellFits.begin(),
                theContext.m_vecCellFits.end());
            theOutput.m_vecCells.push_back(theCell);
        }
        u4Pos = u4Next;
    }
    ReportEval(theOutput, vecRows.size(), u4BatchRows);
    return LV_OK;
}

i4 CLayeringAnalyzer::EvaluateCell(const STStatsRow* const* ppRows, i4 i4RowCount, STCellResult& theCell,
                                   STEvalContext& theContext) const
{
    // 入口检查
    if ((NULL == ppRows) || (i4RowCount < 1))
    {
        return LV_ERR_CONFIG;
    }
    const CELLKEY i8Key = theCell.m_u64Key;
    theCell = STCellResult();
    theCell.m_u64Key = i8Key;

    // 1. 各来源分别做 RANSAC，通过内点判据的进入 m_vecWork
    const vec3d vec3dCenter = STCellKeyOp::Center(i8Key, m_pParams->m_vec3iBase, m_pParams->m_f8CellM);
    theContext.m_vecWork.clear();
    for (i4 i = 0; i < i4RowCount; ++i)
    {
        FitOneSource(*ppRows[i], vec3dCenter, theContext);
    }
    if (theContext.m_vecWork.empty())
    {
        return LV_ERR_RANSAC;           // 没有来源满足内点判据：本单元没有主导平面
    }

    // 2. 主导来源与参考平面
    MakeReferencePlane(theContext);
    theCell.m_vec3dCenter = theContext.m_vec3dRefCenter;
    theCell.m_vec3dNormal = theContext.m_vec3dRefNormal;
    theCell.m_i4DominantSource = theContext.m_vecWork[0].m_u1Source;

    // 3. 各有效来源的点带位置、采集时刻；单元级层间错位
    MeasureBands(theContext, theContext.m_vecCellFits);
    ComputeGap(theContext.m_vecCellFits, 0, static_cast<i4>(theContext.m_vecCellFits.size()), theCell.m_theGap);
    return LV_OK;
}

void CLayeringAnalyzer::FitOneSource(const STStatsRow& theRow, const vec3d& vec3dCenter, STEvalContext& theContext) const
{
    // 样本数不足的来源不参与
    const i4 i4SampleCount = static_cast<i4>(theRow.m_vecSamples.size());
    if (i4SampleCount < i4MinSamples)
    {
        return;
    }

    // 样本：单元内相对坐标（RANSAC 在相对坐标下做，避免大坐标损失精度）与 GPS 周内秒
    theContext.m_vecPoints.clear();
    theContext.m_vecTimes.clear();
    for (i4 i = 0; i < i4SampleCount; ++i)
    {
        const STSample& theSample = theRow.m_vecSamples[static_cast<size_t>(i)];
        theContext.m_vecPoints.push_back(vec3d(theSample.m_f4X, theSample.m_f4Y, theSample.m_f4Z));
        theContext.m_vecTimes.push_back(theRow.m_f8TimeBase + static_cast<f8>(theSample.m_f4GpsTime));
    }
    const CELLKEY i8Key = static_cast<CELLKEY>(theRow.m_u64Key >> 4);
    const u1 u1Source = static_cast<u1>(theRow.m_u64Key & 0x0F);
    STRansacResult& theRansac = theContext.m_theRansac;
    if (LV_OK != CRansacPlane::FitPlane(theContext.m_vecPoints, m_pParams->m_f8RansacTolM,
        CRansacPlane::i4DefaultIterations, SeedOf(i8Key, u1Source), theRansac))
    {
        return;
    }

    // 内点判据：内点 ≥ 6，且占样本的 ≥ 40%
    if ((theRansac.m_i4InlierCount < i4MinInliers)
        || (static_cast<f8>(theRansac.m_i4InlierCount) < f8MinInlierRatio * static_cast<f8>(i4SampleCount)))
    {
        return;
    }

    // 自身平面与内点换算到 ENH 坐标；每个样本代表它所在单元内的点数
    STFitWork theWork;
    theWork.m_u1Source = u1Source;
    theWork.m_i4SampleCount = i4SampleCount;
    theWork.m_i4InlierCount = theRansac.m_i4InlierCount;
    theWork.m_vec3dNormal = theRansac.m_vec3dNormal;
    theWork.m_f8D = theRansac.m_f8D - theRansac.m_vec3dNormal.dot(vec3dCenter);
    theWork.m_vec3dCentroid = theRansac.m_vec3dInlierCentroid + vec3dCenter;
    const f8 f8Weight = static_cast<f8>(theRow.m_u32Count) / static_cast<f8>(i4SampleCount);
    for (i4 i = 0; i < i4SampleCount; ++i)
    {
        if (0 != theRansac.m_vecU1Inlier[static_cast<size_t>(i)])
        {
            theWork.m_vecInlierPoints.push_back(theContext.m_vecPoints[static_cast<size_t>(i)] + vec3dCenter);
            theWork.m_vecInlierTimes.push_back(theContext.m_vecTimes[static_cast<size_t>(i)]);
            theWork.m_vecInlierWeights.push_back(f8Weight);
        }
    }

    // 贴近单元边界：先与那一面另一侧的相邻单元合并评估，合并不了才标“贴近边界”
    const i4 i4Near = NearFaceCode(theRansac.m_vec3dNormal, theRansac.m_vec3dInlierCentroid,
        0.5 * m_pParams->m_f8CellM, m_pParams->m_f8RansacTolM);
    if (0 != i4Near)
    {
        theWork.m_bNearFace = true;
        theWork.m_i4NearAxis = (std::abs(i4Near) - 1);
        theWork.m_i4NearSide = (i4Near > 0) ? 1 : -1;
        MergeNeighbor(theWork, theRow, vec3dCenter, theContext);
    }
    theContext.m_vecWork.push_back(std::move(theWork));
}

void CLayeringAnalyzer::MergeNeighbor(STFitWork& theWork, const STStatsRow& theRow, const vec3d& vec3dCenter,
                                      STEvalContext& theContext) const
{
    // 找贴近的那一面另一侧的相邻统计行（行键 = 相邻单元键左移 4 位 | 来源序号）
    const std::vector<const STStatsRow*>& vecRows = *theContext.m_pvecRows;
    const CELLKEY i8Neighbor = NeighborKey(static_cast<CELLKEY>(theRow.m_u64Key >> 4), theWork.m_i4NearAxis,
        theWork.m_i4NearSide);
    const u8 u64Row = (static_cast<u8>(i8Neighbor) << 4) | (theRow.m_u64Key & 0x0F);
    std::vector<const STStatsRow*>::const_iterator itRow = std::lower_bound(vecRows.begin(), vecRows.end(), u64Row,
        [](const STStatsRow* pRow, u8 u64Find) { return pRow->m_u64Key < u64Find; });
    if ((vecRows.end() == itRow) || ((*itRow)->m_u64Key != u64Row) || (0 == (*itRow)->m_u32Count))
    {
        return;                         // 相邻单元没有该来源：保留原结果并标“贴近边界”
    }
    const STStatsRow& theOther = **itRow;
    const i4 i4OwnSamples = theWork.m_i4SampleCount;
    const i4 i4OtherSamples = static_cast<i4>(theOther.m_vecSamples.size());
    if (i4OtherSamples < i4MinNeighborInliers)
    {
        return;
    }

    // 合并样本：相邻单元的样本换算到本单元的坐标系；权重 = 各自行内的点数 / 样本数
    const vec3d vec3dShift = static_cast<f8>(theWork.m_i4NearSide) * m_pParams->m_f8CellM
        * arrAxisUnit[theWork.m_i4NearAxis];
    const f8 f8OwnWeight = static_cast<f8>(theRow.m_u32Count) / static_cast<f8>(i4OwnSamples);
    const f8 f8OtherWeight = static_cast<f8>(theOther.m_u32Count) / static_cast<f8>(i4OtherSamples);
    std::vector<vec3d> vecPoints = theContext.m_vecPoints;
    std::vector<f8> vecTimes = theContext.m_vecTimes;
    std::vector<f8> vecWeights(static_cast<size_t>(i4OwnSamples), f8OwnWeight);
    for (i4 i = 0; i < i4OtherSamples; ++i)
    {
        const STSample& theSample = theOther.m_vecSamples[static_cast<size_t>(i)];
        vecPoints.push_back(vec3d(theSample.m_f4X, theSample.m_f4Y, theSample.m_f4Z) + vec3dShift);
        vecTimes.push_back(theOther.m_f8TimeBase + static_cast<f8>(theSample.m_f4GpsTime));
        vecWeights.push_back(f8OtherWeight);
    }

    // 在合并后的样本上重做 RANSAC（同一种子）；内点判据、两侧各自内点数与“仍贴近那一面”都须满足
    const CELLKEY i8Key = static_cast<CELLKEY>(theRow.m_u64Key >> 4);
    const u1 u1Source = static_cast<u1>(theRow.m_u64Key & 0x0F);
    STRansacResult theRansac;
    if (LV_OK != CRansacPlane::FitPlane(vecPoints, m_pParams->m_f8RansacTolM, CRansacPlane::i4DefaultIterations,
        SeedOf(i8Key, u1Source), theRansac))
    {
        return;
    }
    const i4 i4Samples = static_cast<i4>(vecPoints.size());
    if ((theRansac.m_i4InlierCount < i4MinInliers)
        || (static_cast<f8>(theRansac.m_i4InlierCount) < f8MinInlierRatio * static_cast<f8>(i4Samples)))
    {
        return;
    }
    i4 i4OwnInliers = 0;
    i4 i4OtherInliers = 0;
    for (i4 i = 0; i < i4Samples; ++i)
    {
        if (0 != theRansac.m_vecU1Inlier[static_cast<size_t>(i)])
        {
            if (i < i4OwnSamples)
            {
                ++i4OwnInliers;
            }
            else
            {
                ++i4OtherInliers;
            }
        }
    }
    if ((i4OwnInliers < i4MinNeighborInliers) || (i4OtherInliers < i4MinNeighborInliers))
    {
        return;                         // 本格或相邻单元对合并平面贡献的内点不足：不合并
    }
    if (NearFaceCode(theRansac.m_vec3dNormal, theRansac.m_vec3dInlierCentroid,
        0.5 * m_pParams->m_f8CellM, m_pParams->m_f8RansacTolM)
        != (theWork.m_i4NearAxis + 1) * theWork.m_i4NearSide)
    {
        return;                         // 合并后的平面不再贴近那一面：两侧不是同一个表面，不合并
    }

    // 采用合并结果：同步更新参与拟合的合并样本数、内点、权重与合并轴方向
    theWork.m_i4SampleCount = i4Samples;
    theWork.m_i4InlierCount = theRansac.m_i4InlierCount;
    theWork.m_vec3dNormal = theRansac.m_vec3dNormal;
    theWork.m_f8D = theRansac.m_f8D - theRansac.m_vec3dNormal.dot(vec3dCenter);
    theWork.m_vec3dCentroid = theRansac.m_vec3dInlierCentroid + vec3dCenter;
    theWork.m_vecInlierPoints.clear();
    theWork.m_vecInlierTimes.clear();
    theWork.m_vecInlierWeights.clear();
    for (i4 i = 0; i < i4Samples; ++i)
    {
        if (0 != theRansac.m_vecU1Inlier[static_cast<size_t>(i)])
        {
            theWork.m_vecInlierPoints.push_back(vecPoints[static_cast<size_t>(i)] + vec3dCenter);
            theWork.m_vecInlierTimes.push_back(vecTimes[static_cast<size_t>(i)]);
            theWork.m_vecInlierWeights.push_back(vecWeights[static_cast<size_t>(i)]);
        }
    }
    theWork.m_bNearFace = false;
    theWork.m_u1Merged = (theWork.m_i4NearSide > 0) ? 2 : 1;
    theWork.m_u1MergedAxis = static_cast<u1>(theWork.m_i4NearAxis);
}

void CLayeringAnalyzer::MakeReferencePlane(STEvalContext& theContext) const
{
    // 主导来源：内点最多（并列时来源序号小者在前）
    std::stable_sort(theContext.m_vecWork.begin(), theContext.m_vecWork.end(),
        [](const STFitWork& theWorkA, const STFitWork& theWorkB)
        { return theWorkA.m_i4InlierCount > theWorkB.m_i4InlierCount; });
    const vec3d vec3dDominant = theContext.m_vecWork[0].m_vec3dNormal;

    // 各来源法向统一成与主导来源同向；夹角超过 15° 的来源不参与
    vec3d vec3dSum = vec3d::Zero();
    for (STFitWork& theWork : theContext.m_vecWork)
    {
        const f8 f8Dot = theWork.m_vec3dNormal.dot(vec3dDominant);
        if (std::fabs(f8Dot) < f8MinAlignDot)
        {
            theWork.m_bValid = false;
            continue;
        }
        if (f8Dot < 0.0)
        {
            theWork.m_vec3dNormal = -theWork.m_vec3dNormal;
            theWork.m_f8D = -theWork.m_f8D;
        }
        vec3dSum += static_cast<f8>(theWork.m_i4InlierCount) * theWork.m_vec3dNormal;
    }

    // 参考平面：法向按内点数加权后单位化，z 分量取非负；位置取主导来源的内点质心
    theContext.m_vec3dRefNormal = vec3dSum.normalized();
    if (theContext.m_vec3dRefNormal.z() < 0.0)
    {
        theContext.m_vec3dRefNormal = -theContext.m_vec3dRefNormal;
    }
    theContext.m_vec3dRefCenter = theContext.m_vecWork[0].m_vec3dCentroid;
}

void CLayeringAnalyzer::MeasureBands(const STEvalContext& theContext, std::vector<STSourceFit>& vecFits) const
{
    vecFits.clear();
    for (const STFitWork& theWork : theContext.m_vecWork)
    {
        if (theWork.m_bValid)
        {
            STSourceFit theFit;
            MeasureSource(theWork, theContext, theFit);
            vecFits.push_back(theFit);
        }
    }

    // 按来源序号升序（层间错位的带符号差按“序号小者减到大者”取号）
    std::sort(vecFits.begin(), vecFits.end(),
        [](const STSourceFit& theFitA, const STSourceFit& theFitB)
        { return theFitA.m_u1Source < theFitB.m_u1Source; });
}

void CLayeringAnalyzer::MeasureSource(const STFitWork& theWork, const STEvalContext& theContext,
                                      STSourceFit& theFit) const
{
    theFit = STSourceFit();
    theFit.m_u1Source = theWork.m_u1Source;
    theFit.m_i4SampleCount = theWork.m_i4SampleCount;
    theFit.m_i4InlierCount = theWork.m_i4InlierCount;
    theFit.m_vec3dNormal = theWork.m_vec3dNormal;
    theFit.m_f8D = theWork.m_f8D;
    theFit.m_vec3dCentroid = theWork.m_vec3dCentroid;
    theFit.m_u1NearFace = theWork.m_bNearFace ? 1 : 0;
    theFit.m_u1Merged = theWork.m_u1Merged;
    theFit.m_u1MergedAxis = theWork.m_u1MergedAxis;

    // 内点到参考平面的有向距离：按值排序后取加权分位数
    const i4 i4Count = static_cast<i4>(theWork.m_vecInlierPoints.size());
    std::vector<f8> vecDistance(static_cast<size_t>(i4Count));
    for (i4 i = 0; i < i4Count; ++i)
    {
        vecDistance[static_cast<size_t>(i)] = theContext.m_vec3dRefNormal.dot(
            theWork.m_vecInlierPoints[static_cast<size_t>(i)] - theContext.m_vec3dRefCenter);
    }
    std::vector<i4> vecOrder(static_cast<size_t>(i4Count));
    std::iota(vecOrder.begin(), vecOrder.end(), 0);
    std::sort(vecOrder.begin(), vecOrder.end(),
        [&vecDistance](i4 i4A, i4 i4B)
        { return vecDistance[static_cast<size_t>(i4A)] < vecDistance[static_cast<size_t>(i4B)]; });
    theFit.m_f8BandPos = WeightedQuantile(vecDistance, theWork.m_vecInlierWeights, vecOrder, 0.5);
    theFit.m_f8P10 = WeightedQuantile(vecDistance, theWork.m_vecInlierWeights, vecOrder, 0.1);
    theFit.m_f8P90 = WeightedQuantile(vecDistance, theWork.m_vecInlierWeights, vecOrder, 0.9);

    // 采集时刻：内点 GPS 周内秒的最小值、加权中位数、最大值
    typedef std::vector<f8>::const_iterator TimeIterator;
    const std::pair<TimeIterator, TimeIterator> theBounds = std::minmax_element(
        theWork.m_vecInlierTimes.begin(), theWork.m_vecInlierTimes.end());
    theFit.m_f8TMin = *theBounds.first;
    theFit.m_f8TMax = *theBounds.second;
    std::vector<i4> vecTimeOrder(static_cast<size_t>(i4Count));
    std::iota(vecTimeOrder.begin(), vecTimeOrder.end(), 0);
    std::sort(vecTimeOrder.begin(), vecTimeOrder.end(),
        [&theWork](i4 i4A, i4 i4B)
        { return theWork.m_vecInlierTimes[static_cast<size_t>(i4A)] < theWork.m_vecInlierTimes[static_cast<size_t>(i4B)]; });
    theFit.m_f8TMed = WeightedQuantile(theWork.m_vecInlierTimes, theWork.m_vecInlierWeights, vecTimeOrder, 0.5);
}

void CLayeringAnalyzer::ComputeGap(const std::vector<STSourceFit>& vecFits, i4 i4Begin, i4 i4Count, STGap& theGap)
{
    // 入口检查：范围合法（不合法时层间错位为 0）
    theGap = STGap();
    if ((i4Begin < 0) || (i4Count < 0) || (i4Begin + i4Count > static_cast<i4>(vecFits.size())))
    {
        return;
    }
    for (i4 i = i4Begin; i < i4Begin + i4Count; ++i)
    {
        for (i4 j = i + 1; j < i4Begin + i4Count; ++j)
        {
            // 拟合结果按来源序号升序：i 在前，带符号差为 m_b − m_a
            const f8 f8Diff = vecFits[static_cast<size_t>(j)].m_f8BandPos - vecFits[static_cast<size_t>(i)].m_f8BandPos;
            if ((theGap.m_i4SourceA < 0) || (std::fabs(f8Diff) > theGap.m_f8Gap))
            {
                theGap.m_f8Gap = std::fabs(f8Diff);
                theGap.m_f8Signed = f8Diff;
                theGap.m_i4SourceA = vecFits[static_cast<size_t>(i)].m_u1Source;
                theGap.m_i4SourceB = vecFits[static_cast<size_t>(j)].m_u1Source;
            }
        }
    }
}

void CLayeringAnalyzer::DropDuplicateMerged(STAnalysisResult& theResult)
{
    // 负侧单元的全部有效来源都来自与正侧合并评估，且正侧相邻单元存在有效结果时，丢弃重复的负侧单元
    const i4 i4Count = static_cast<i4>(theResult.m_vecCells.size());
    std::unordered_set<CELLKEY> setCellKeys;
    setCellKeys.reserve(static_cast<size_t>(i4Count));
    for (const STCellResult& theCell : theResult.m_vecCells)
    {
        setCellKeys.insert(theCell.m_u64Key);
    }

    std::vector<u1> vecKeep(static_cast<size_t>(i4Count), 1);
    for (i4 i = 0; i < i4Count; ++i)
    {
        const STCellResult& theCell = theResult.m_vecCells[static_cast<size_t>(i)];
        if (theCell.m_i4FitCount <= 0)
        {
            continue;
        }
        bool bAllMergedPos = true;
        i4 i4CommonAxis = -1;
        for (i4 j = theCell.m_i4FitBegin; j < theCell.m_i4FitBegin + theCell.m_i4FitCount; ++j)
        {
            const STSourceFit& theFit = theResult.m_vecFits[static_cast<size_t>(j)];
            if (2 != theFit.m_u1Merged)
            {
                bAllMergedPos = false;
                break;
            }
            const i4 i4Axis = static_cast<i4>(theFit.m_u1MergedAxis);
            if ((i4Axis < 0) || (i4Axis > 2) || ((i4CommonAxis >= 0) && (i4CommonAxis != i4Axis)))
            {
                bAllMergedPos = false;
                break;
            }
            i4CommonAxis = i4Axis;
        }
        if (!bAllMergedPos || (i4CommonAxis < 0))
        {
            continue;
        }
        const CELLKEY i8PosNeighbor = NeighborKey(theCell.m_u64Key, i4CommonAxis, 1);
        if ((i8PosNeighbor != theCell.m_u64Key) && (setCellKeys.count(i8PosNeighbor) > 0))
        {
            vecKeep[static_cast<size_t>(i)] = 0;
        }
    }
    if (vecKeep.end() == std::find(vecKeep.begin(), vecKeep.end(), 0))
    {
        return;
    }

    // 原地压缩：单元与拟合结果都保留被保留的，拟合结果的起点重新分配
    i4 i4FitPos = 0;
    std::vector<STCellResult> vecCells;
    std::vector<STSourceFit> vecFits;
    vecCells.reserve(theResult.m_vecCells.size());
    vecFits.reserve(theResult.m_vecFits.size());
    for (i4 i = 0; i < i4Count; ++i)
    {
        STCellResult theCell = theResult.m_vecCells[static_cast<size_t>(i)];
        const i4 i4Begin = theCell.m_i4FitBegin;
        const i4 i4FitCount = theCell.m_i4FitCount;
        theCell.m_i4FitBegin = i4FitPos;
        if (0 != vecKeep[static_cast<size_t>(i)])
        {
            for (i4 j = i4Begin; j < i4Begin + i4FitCount; ++j)
            {
                vecFits.push_back(theResult.m_vecFits[static_cast<size_t>(j)]);
            }
            i4FitPos += i4FitCount;
            vecCells.push_back(theCell);
        }
    }
    theResult.m_vecCells.swap(vecCells);
    theResult.m_vecFits.swap(vecFits);
}

i4 CLayeringAnalyzer::EstimateGround(const std::vector<STCellResult>& vecCells)
{
    m_mapGround.clear();

    // 水平候选单元（|nz| ≥ 0.9）按柱分组，收集各柱的高程
    std::unordered_map<u8, std::vector<f8>> mapColumns;
    for (const STCellResult& theCell : vecCells)
    {
        if ((std::fabs(theCell.m_vec3dNormal.z()) < f8RoadNzMin) || !std::isfinite(theCell.m_vec3dCenter.z()))
        {
            continue;
        }
        i4 i4I = 0;
        i4 i4J = 0;
        i4 i4K = 0;
        STCellKeyOp::Decode(theCell.m_u64Key, i4I, i4J, i4K);
        mapColumns[ColumnKey(FloorDiv(i4I, i4ColCells), FloorDiv(i4J, i4ColCells))].push_back(theCell.m_vec3dCenter.z());
    }

    // 各柱取“最低且有支撑”的高程
    for (std::unordered_map<u8, std::vector<f8>>::value_type& thePair : mapColumns)
    {
        std::sort(thePair.second.begin(), thePair.second.end());
        m_mapGround[thePair.first] = GroundOfColumn(thePair.second);
    }
    return LV_OK;
}

f8 CLayeringAnalyzer::GroundOfColumn(const std::vector<f8>& vecSorted)
{
    // 从低到高找第一个“紧挨着的下一个候选离它不超过 0.3 m”的高程
    const i4 i4Count = static_cast<i4>(vecSorted.size());
    for (i4 i = 0; i + 1 < i4Count; ++i)
    {
        if (vecSorted[static_cast<size_t>(i) + 1] - vecSorted[static_cast<size_t>(i)] <= f8GroundSupportM)
        {
            return vecSorted[static_cast<size_t>(i)];
        }
    }
    return vecSorted.empty() ? std::numeric_limits<f8>::quiet_NaN() : vecSorted.front();
}

f8 CLayeringAnalyzer::GroundZOfColumn(i4 i4ColI, i4 i4ColJ) const
{
    // 本柱有候选单元：直接取
    typedef std::unordered_map<u8, f8>::const_iterator GroundIterator;
    const GroundIterator itOwn = m_mapGround.find(ColumnKey(i4ColI, i4ColJ));
    if (itOwn != m_mapGround.end())
    {
        return itOwn->second;
    }

    // 没有：取周围 8 个柱的中位数
    std::vector<f8> vecValue;
    for (i4 i = -1; i <= 1; ++i)
    {
        for (i4 j = -1; j <= 1; ++j)
        {
            if ((0 == i) && (0 == j))
            {
                continue;
            }
            const GroundIterator itNeighbor = m_mapGround.find(ColumnKey(i4ColI + i, i4ColJ + j));
            if (itNeighbor != m_mapGround.end())
            {
                vecValue.push_back(itNeighbor->second);
            }
        }
    }
    if (vecValue.empty())
    {
        return std::numeric_limits<f8>::quiet_NaN();
    }
    std::sort(vecValue.begin(), vecValue.end());
    return Quantile(vecValue, 0.5);
}

void CLayeringAnalyzer::ClassifyCells(STAnalysisResult& theResult)
{
    // 第一遍：分类、立面朝向；路面单元里自身平面不在路面离地范围内的来源标记为删除
    for (STCellResult& theCell : theResult.m_vecCells)
    {
        theCell.m_emClass = ClassNone;
        theCell.m_f8GroundZ = std::numeric_limits<f8>::quiet_NaN();
        i4 i4I = 0;
        i4 i4J = 0;
        i4 i4K = 0;
        STCellKeyOp::Decode(theCell.m_u64Key, i4I, i4J, i4K);
        const f8 f8Ground = GroundZOfColumn(FloorDiv(i4I, i4ColCells), FloorDiv(i4J, i4ColCells));
        if (!std::isfinite(f8Ground))
        {
            continue;
        }
        theCell.m_f8GroundZ = f8Ground;
        const f8 f8Nz = std::fabs(theCell.m_vec3dNormal.z());
        const f8 f8Height = theCell.m_vec3dCenter.z() - f8Ground;
        if ((f8Nz >= f8RoadNzMin) && (f8Height >= f8RoadLowM) && (f8Height <= f8RoadHighM))
        {
            theCell.m_emClass = ClassRoad;
            // 该来源自身的平面不在路面的离地范围内时，它看到的是另一个表面（如车顶），不参与比对
            for (i4 j = theCell.m_i4FitBegin; j < theCell.m_i4FitBegin + theCell.m_i4FitCount; ++j)
            {
                STSourceFit& theFit = theResult.m_vecFits[static_cast<size_t>(j)];
                if ((theFit.m_vec3dCentroid.z() - f8Ground < f8RoadLowM)
                    || (theFit.m_vec3dCentroid.z() - f8Ground > f8RoadHighM))
                {
                    theFit.m_u1Source = u1RemovedSource;
                }
            }
        }
        else if ((f8Nz <= f8FacadeNzMax) && (f8Height >= f8FacadeMinHeightM))
        {
            theCell.m_emClass = ClassFacade;
            OrientTowardSensor(theResult, theCell);
        }
    }

    // 第二遍：压缩拟合结果，路面单元的层间错位在删除后重算
    i4 i4FitPos = 0;
    std::vector<STSourceFit> vecFits;
    vecFits.reserve(theResult.m_vecFits.size());
    for (STCellResult& theCell : theResult.m_vecCells)
    {
        const i4 i4Begin = theCell.m_i4FitBegin;
        const i4 i4FitCount = theCell.m_i4FitCount;
        theCell.m_i4FitBegin = i4FitPos;
        theCell.m_i4FitCount = 0;
        for (i4 j = i4Begin; j < i4Begin + i4FitCount; ++j)
        {
            if (u1RemovedSource != theResult.m_vecFits[static_cast<size_t>(j)].m_u1Source)
            {
                vecFits.push_back(theResult.m_vecFits[static_cast<size_t>(j)]);
                ++theCell.m_i4FitCount;
            }
        }
        i4FitPos = static_cast<i4>(vecFits.size());
        if (ClassRoad == theCell.m_emClass)
        {
            ComputeGap(vecFits, theCell.m_i4FitBegin, theCell.m_i4FitCount, theCell.m_theGap);
        }
    }
    theResult.m_vecFits.swap(vecFits);
}

void CLayeringAnalyzer::OrientTowardSensor(STAnalysisResult& theResult, STCellResult& theCell) const
{
    // 轨迹为空时不统一朝向
    if (NULL == m_pParams->m_pTrajectory)
    {
        return;
    }

    // 主导来源的中位采集时刻对应的轨迹点，即传感器位置
    const CPosTrajectory& theTrajectory = *m_pParams->m_pTrajectory;
    bool bFound = false;
    f8 f8Time = 0.0;
    for (i4 j = theCell.m_i4FitBegin; j < theCell.m_i4FitBegin + theCell.m_i4FitCount; ++j)
    {
        const STSourceFit& theFit = theResult.m_vecFits[static_cast<size_t>(j)];
        if (theFit.m_u1Source == static_cast<u1>(theCell.m_i4DominantSource))
        {
            f8Time = theFit.m_f8TMed;
            bFound = true;
        }
    }
    i4 i4Epoch = -1;
    if (!bFound || (0 != theTrajectory.FindEpoch(f8Time, i4Epoch)))
    {
        return;
    }

    // 法向与“单元指向传感器”的方向相反时取反，并同步翻转该单元的有向距离与带符号差
    const STEpoch& theEpoch = theTrajectory.Epochs()[static_cast<size_t>(i4Epoch)];
    const vec3d vec3dSensor(theEpoch.m_f8E, theEpoch.m_f8N, theEpoch.m_f8H);
    if (theCell.m_vec3dNormal.dot(vec3dSensor - theCell.m_vec3dCenter) < 0.0)
    {
        theCell.m_vec3dNormal = -theCell.m_vec3dNormal;
        theCell.m_theGap.m_f8Signed = -theCell.m_theGap.m_f8Signed;
        for (i4 j = theCell.m_i4FitBegin; j < theCell.m_i4FitBegin + theCell.m_i4FitCount; ++j)
        {
            STSourceFit& theFit = theResult.m_vecFits[static_cast<size_t>(j)];
            theFit.m_f8BandPos = -theFit.m_f8BandPos;
            const f8 f8OldP10 = theFit.m_f8P10;
            theFit.m_f8P10 = -theFit.m_f8P90;
            theFit.m_f8P90 = -f8OldP10;
        }
    }
}

i4 CLayeringAnalyzer::BuildPatches(const std::vector<const STStatsRow*>& vecRows, STAnalysisResult& theResult)
{
    // 1. 立面单元：局部编号 0~n-1
    std::vector<i4> vecCandidate;
    std::vector<i4> vecMember(theResult.m_vecCells.size(), -1);        // 单元序号 -> 候选编号
    for (i4 i = 0; i < static_cast<i4>(theResult.m_vecCells.size()); ++i)
    {
        if (ClassFacade == theResult.m_vecCells[static_cast<size_t>(i)].m_emClass)
        {
            vecMember[static_cast<size_t>(i)] = static_cast<i4>(vecCandidate.size());
            vecCandidate.push_back(i);
        }
    }
    if (vecCandidate.empty())
    {
        return LV_OK;
    }

    // 2. 并查集：水平 8 邻域同层、上下相邻一层的立面单元，法向夹角 ≤ 10° 且共面的连边
    std::vector<i4> vecParent(vecCandidate.size());
    std::iota(vecParent.begin(), vecParent.end(), 0);
    for (i4 i = 0; i < static_cast<i4>(vecCandidate.size()); ++i)
    {
        UnionNeighbors(theResult, vecMember, i, vecCandidate[static_cast<size_t>(i)], vecParent);
    }

    // 3. 每个连通分量生成一个立面片（成员按单元序号升序），立面片按首个成员的序号排序
    std::vector<std::vector<i4>> vecGroups;
    GroupMembers(vecParent, vecCandidate, vecGroups);
    for (const std::vector<i4>& vecMembers : vecGroups)
    {
        if (!vecMembers.empty())
        {
            STFacadePatch thePatch;
            MakePatch(vecRows, vecMembers, theResult, thePatch);
            theResult.m_vecPatches.push_back(std::move(thePatch));
        }
    }
    std::sort(theResult.m_vecPatches.begin(), theResult.m_vecPatches.end(),
        [](const STFacadePatch& thePatchA, const STFacadePatch& thePatchB)
        { return thePatchA.m_vecCells.front() < thePatchB.m_vecCells.front(); });
    return LV_OK;
}

void CLayeringAnalyzer::UnionNeighbors(const STAnalysisResult& theResult, const std::vector<i4>& vecMember,
                                       i4 i4Candidate, i4 i4CellIndex, std::vector<i4>& vecParent) const
{
    const STCellResult& theCell = theResult.m_vecCells[static_cast<size_t>(i4CellIndex)];
    i4 i4I = 0;
    i4 i4J = 0;
    i4 i4K = 0;
    STCellKeyOp::Decode(theCell.m_u64Key, i4I, i4J, i4K);

    // 只连候选编号更大的邻居，每条边只处理一次
    for (i4 i = 0; i < 10; ++i)
    {
        const i4 i4NI = i4I + arrFacadeOffset[i][0];
        const i4 i4NJ = i4J + arrFacadeOffset[i][1];
        const i4 i4NK = i4K + arrFacadeOffset[i][2];
        if (!STCellKeyOp::InRange(i4NI) || !STCellKeyOp::InRange(i4NJ) || !STCellKeyOp::InRange(i4NK))
        {
            continue;
        }
        const i4 i4Other = FindCell(theResult.m_vecCells, STCellKeyOp::Make(i4NI, i4NJ, i4NK));
        if ((i4Other < 0) || (vecMember[static_cast<size_t>(i4Other)] <= i4Candidate))
        {
            continue;
        }
        if (CanJoin(theCell, theResult.m_vecCells[static_cast<size_t>(i4Other)]))
        {
            UnionRoot(vecParent, i4Candidate, vecMember[static_cast<size_t>(i4Other)]);
        }
    }
}

void CLayeringAnalyzer::UnionRoadNeighbors(const STAnalysisResult& theResult, const std::vector<i4>& vecMember,
                                           i4 i4Candidate, i4 i4CellIndex, std::vector<i4>& vecParent) const
{
    i4 i4I = 0;
    i4 i4J = 0;
    i4 i4K = 0;
    STCellKeyOp::Decode(theResult.m_vecCells[static_cast<size_t>(i4CellIndex)].m_u64Key, i4I, i4J, i4K);

    // 只连候选编号更大的邻居，每条边只处理一次
    for (i4 i = 0; i < 6; ++i)
    {
        const i4 i4NI = i4I + arrRoadOffset[i][0];
        const i4 i4NJ = i4J + arrRoadOffset[i][1];
        const i4 i4NK = i4K + arrRoadOffset[i][2];
        if (!STCellKeyOp::InRange(i4NI) || !STCellKeyOp::InRange(i4NJ) || !STCellKeyOp::InRange(i4NK))
        {
            continue;
        }
        const i4 i4Other = FindCell(theResult.m_vecCells, STCellKeyOp::Make(i4NI, i4NJ, i4NK));
        if ((i4Other >= 0) && (vecMember[static_cast<size_t>(i4Other)] > i4Candidate))
        {
            UnionRoot(vecParent, i4Candidate, vecMember[static_cast<size_t>(i4Other)]);
        }
    }
}

void CLayeringAnalyzer::GroupMembers(const std::vector<i4>& vecParent, const std::vector<i4>& vecCandidate,
                                     std::vector<std::vector<i4>>& vecGroups)
{
    vecGroups.assign(vecParent.size(), std::vector<i4>());
    std::vector<i4> vecLink = vecParent;           // 查根时会做路径压缩，所以在副本上查
    for (i4 i = 0; i < static_cast<i4>(vecCandidate.size()); ++i)
    {
        vecGroups[static_cast<size_t>(FindRoot(vecLink, i))].push_back(vecCandidate[static_cast<size_t>(i)]);
    }
}

bool CLayeringAnalyzer::CanJoin(const STCellResult& theCellA, const STCellResult& theCellB)
{
    // 法向夹角 ≤ 10°
    if (std::fabs(theCellA.m_vec3dNormal.dot(theCellB.m_vec3dNormal)) < f8FacadeAngleDot)
    {
        return false;
    }

    // 互相对方平面的距离 ≤ 0.1 m
    const vec3d vec3dDelta = theCellB.m_vec3dCenter - theCellA.m_vec3dCenter;
    return (std::fabs(theCellA.m_vec3dNormal.dot(vec3dDelta)) <= f8FacadePlaneTolM)
        && (std::fabs(theCellB.m_vec3dNormal.dot(vec3dDelta)) <= f8FacadePlaneTolM);
}

void CLayeringAnalyzer::MakePatch(const std::vector<const STStatsRow*>& vecRows, const std::vector<i4>& vecMembers,
                                  STAnalysisResult& theResult, STFacadePatch& thePatch) const
{
    // 1. 片平面：法向与参考点按内点数加权（累加前先将法向与首个单元对齐，避免反向法向抵消）
    thePatch = STFacadePatch();
    thePatch.m_vecCells = vecMembers;
    vec3d vec3dRefDir = vec3d::Zero();
    vec3d vec3dSumNormal = vec3d::Zero();
    vec3d vec3dSumCenter = vec3d::Zero();
    f8 f8WeightSum = 0.0;
    std::vector<STGap> vecCellGaps;
    std::unordered_set<CELLKEY> setMemberKeys;
    setMemberKeys.reserve(vecMembers.size());
    for (const i4 i4CellIndex : vecMembers)
    {
        const STCellResult& theCell = theResult.m_vecCells[static_cast<size_t>(i4CellIndex)];
        setMemberKeys.insert(theCell.m_u64Key);
        f8 f8Weight = 0.0;
        for (i4 j = theCell.m_i4FitBegin; j < theCell.m_i4FitBegin + theCell.m_i4FitCount; ++j)
        {
            const STSourceFit& theFit = theResult.m_vecFits[static_cast<size_t>(j)];
            f8Weight += static_cast<f8>(theFit.m_i4InlierCount);
        }
        if (f8Weight > 0.0)
        {
            if (vec3dRefDir.isZero())
            {
                vec3dRefDir = theCell.m_vec3dNormal;
            }
            const f8 f8Sign = (vec3dRefDir.dot(theCell.m_vec3dNormal) < 0.0) ? -1.0 : 1.0;
            vec3dSumNormal += (f8Weight * f8Sign) * theCell.m_vec3dNormal;
            vec3dSumCenter += f8Weight * theCell.m_vec3dCenter;
            f8WeightSum += f8Weight;
        }
        if (theCell.m_theGap.m_i4SourceA >= 0)
        {
            vecCellGaps.push_back(theCell.m_theGap);
            if ((thePatch.m_i4MaxGapCellIndex < 0) || (theCell.m_theGap.m_f8Gap > thePatch.m_f8MaxCellGap))
            {
                thePatch.m_f8MaxCellGap = theCell.m_theGap.m_f8Gap;
                thePatch.m_i4MaxGapCellIndex = i4CellIndex;
            }
        }
    }
    thePatch.m_vec3dNormal = vec3dRefDir;
    if (vec3dSumNormal.squaredNorm() > 0.0)
    {
        thePatch.m_vec3dNormal = vec3dSumNormal.normalized();
    }
    thePatch.m_vec3dCenter = vec3d::Zero();
    if (f8WeightSum > 0.0)
    {
        thePatch.m_vec3dCenter = vec3dSumCenter / f8WeightSum;
    }

    // 2. 在统一片平面上汇总全片内点并重算各来源点带位置、厚度、采集时刻与片级层间错位
    auto fnFindRow = [&vecRows](CELLKEY i8Key, u1 u1Source) -> const STStatsRow*
    {
        const u8 u64Row = (static_cast<u8>(i8Key) << 4) | static_cast<u8>(u1Source);
        std::vector<const STStatsRow*>::const_iterator itRow = std::lower_bound(vecRows.begin(), vecRows.end(), u64Row,
            [](const STStatsRow* pRow, u8 u64Find) { return pRow->m_u64Key < u64Find; });
        if ((vecRows.end() == itRow) || ((*itRow)->m_u64Key != u64Row) || (*itRow)->m_vecSamples.empty())
        {
            return NULL;
        }
        return *itRow;
    };

    std::vector<STSourceFit> vecPatchFits;
    for (i4 i4Src = 0; i4Src < i4MaxSources; ++i4Src)
    {
        const u1 u1Source = static_cast<u1>(i4Src);
        i4 i4TotalSamples = 0;
        i4 i4MemberCellsWithSource = 0;
        i4 i4NearFaceCells = 0;
        vec3d vec3dWeightedCentroid = vec3d::Zero();
        f8 f8TotalWeight = 0.0;
        std::vector<f8> vecDist;
        std::vector<f8> vecTimes;
        std::vector<f8> vecWeights;
        std::unordered_set<CELLKEY> setCountedRows;

        auto fnAddRowInliers = [&](CELLKEY i8RowKey, const STSourceFit& theLocalFit)
        {
            if (!setCountedRows.insert(i8RowKey).second)
            {
                return;
            }
            const STStatsRow* pRow = fnFindRow(i8RowKey, u1Source);
            if (NULL == pRow)
            {
                return;
            }
            const i4 i4N = static_cast<i4>(pRow->m_vecSamples.size());
            i4TotalSamples += i4N;
            const f8 f8W = static_cast<f8>(pRow->m_u32Count) / static_cast<f8>(i4N);
            const vec3d vec3dCellCenter = STCellKeyOp::Center(i8RowKey, m_pParams->m_vec3iBase, m_pParams->m_f8CellM);
            for (i4 k = 0; k < i4N; ++k)
            {
                const STSample& theSample = pRow->m_vecSamples[static_cast<size_t>(k)];
                const vec3d vec3dPt = vec3dCellCenter + vec3d(theSample.m_f4X, theSample.m_f4Y, theSample.m_f4Z);
                if (std::fabs(theLocalFit.m_vec3dNormal.dot(vec3dPt) + theLocalFit.m_f8D) <= m_pParams->m_f8RansacTolM)
                {
                    vecDist.push_back(thePatch.m_vec3dNormal.dot(vec3dPt - thePatch.m_vec3dCenter));
                    vecTimes.push_back(pRow->m_f8TimeBase + static_cast<f8>(theSample.m_f4GpsTime));
                    vecWeights.push_back(f8W);
                    vec3dWeightedCentroid += f8W * vec3dPt;
                    f8TotalWeight += f8W;
                }
            }
        };

        for (const i4 i4CellIndex : vecMembers)
        {
            const STCellResult& theCell = theResult.m_vecCells[static_cast<size_t>(i4CellIndex)];
            for (i4 j = theCell.m_i4FitBegin; j < theCell.m_i4FitBegin + theCell.m_i4FitCount; ++j)
            {
                const STSourceFit& theFit = theResult.m_vecFits[static_cast<size_t>(j)];
                if (theFit.m_u1Source != u1Source)
                {
                    continue;
                }
                if (std::fabs(theFit.m_vec3dNormal.dot(thePatch.m_vec3dNormal)) < f8MinAlignDot)
                {
                    break;
                }
                ++i4MemberCellsWithSource;
                if (0 != theFit.m_u1NearFace)
                {
                    ++i4NearFaceCells;
                }
                fnAddRowInliers(theCell.m_u64Key, theFit);
                if (0 != theFit.m_u1Merged)
                {
                    const i4 i4Side = (1 == theFit.m_u1Merged) ? -1 : 1;
                    const CELLKEY i8Neighbor = NeighborKey(theCell.m_u64Key, static_cast<i4>(theFit.m_u1MergedAxis), i4Side);
                    if ((i8Neighbor != theCell.m_u64Key) && (0 == setMemberKeys.count(i8Neighbor)))
                    {
                        fnAddRowInliers(i8Neighbor, theFit);
                    }
                }
                break;
            }
        }

        const i4 i4InlierCount = static_cast<i4>(vecDist.size());
        if (i4InlierCount < i4MinInliers)
        {
            continue;
        }
        STSourceFit thePatchFit;
        thePatchFit.m_u1Source = u1Source;
        thePatchFit.m_i4SampleCount = i4TotalSamples;
        thePatchFit.m_i4InlierCount = i4InlierCount;
        thePatchFit.m_vec3dCentroid = thePatch.m_vec3dCenter;
        if (f8TotalWeight > 0.0)
        {
            thePatchFit.m_vec3dCentroid = vec3dWeightedCentroid / f8TotalWeight;
        }
        thePatchFit.m_vec3dNormal = thePatch.m_vec3dNormal;
        thePatchFit.m_f8D = -thePatch.m_vec3dNormal.dot(thePatchFit.m_vec3dCentroid);
        thePatchFit.m_u1NearFace = (2 * i4NearFaceCells > i4MemberCellsWithSource) ? 1 : 0;
        if (0 != thePatchFit.m_u1NearFace)
        {
            thePatch.m_u1NearFace = 1;
        }

        std::vector<i4> vecOrder(static_cast<size_t>(i4InlierCount));
        std::iota(vecOrder.begin(), vecOrder.end(), 0);
        std::sort(vecOrder.begin(), vecOrder.end(),
            [&vecDist](i4 i4A, i4 i4B) { return vecDist[static_cast<size_t>(i4A)] < vecDist[static_cast<size_t>(i4B)]; });
        thePatchFit.m_f8BandPos = WeightedQuantile(vecDist, vecWeights, vecOrder, 0.5);
        thePatchFit.m_f8P10 = WeightedQuantile(vecDist, vecWeights, vecOrder, 0.1);
        thePatchFit.m_f8P90 = WeightedQuantile(vecDist, vecWeights, vecOrder, 0.9);

        typedef std::vector<f8>::const_iterator TimeIterator;
        const std::pair<TimeIterator, TimeIterator> theBounds = std::minmax_element(vecTimes.begin(), vecTimes.end());
        thePatchFit.m_f8TMin = *theBounds.first;
        thePatchFit.m_f8TMax = *theBounds.second;
        std::vector<i4> vecTimeOrder(static_cast<size_t>(i4InlierCount));
        std::iota(vecTimeOrder.begin(), vecTimeOrder.end(), 0);
        std::sort(vecTimeOrder.begin(), vecTimeOrder.end(),
            [&vecTimes](i4 i4A, i4 i4B) { return vecTimes[static_cast<size_t>(i4A)] < vecTimes[static_cast<size_t>(i4B)]; });
        thePatchFit.m_f8TMed = WeightedQuantile(vecTimes, vecWeights, vecTimeOrder, 0.5);
        vecPatchFits.push_back(thePatchFit);
    }

    if (!vecPatchFits.empty())
    {
        thePatch.m_i4FitBegin = static_cast<i4>(theResult.m_vecFits.size());
        thePatch.m_i4FitCount = static_cast<i4>(vecPatchFits.size());
        theResult.m_vecFits.insert(theResult.m_vecFits.end(), vecPatchFits.begin(), vecPatchFits.end());
        ComputeGap(theResult.m_vecFits, thePatch.m_i4FitBegin, thePatch.m_i4FitCount, thePatch.m_theGap);
    }
    else if (!vecCellGaps.empty())
    {
        std::stable_sort(vecCellGaps.begin(), vecCellGaps.end(),
            [](const STGap& theA, const STGap& theB) { return theA.m_f8Gap < theB.m_f8Gap; });
        const i4 i4Last = static_cast<i4>(vecCellGaps.size()) - 1;
        i4 i4Med = static_cast<i4>(std::lround(0.5 * static_cast<f8>(i4Last)));
        i4Med = (std::max<i4>)(0, (std::min<i4>)(i4Last, i4Med));
        thePatch.m_theGap = vecCellGaps[static_cast<size_t>(i4Med)];
    }
    thePatch.m_f8MaxCellGap = (std::max<f8>)(thePatch.m_f8MaxCellGap, thePatch.m_theGap.m_f8Gap);

    // 面积 = 成员单元数 × cell² × sqrt(1 − nz²)：按片的倾角折算到片平面上
    const f8 f8Nz = (std::min<f8>)(1.0, std::fabs(thePatch.m_vec3dNormal.z()));
    thePatch.m_f8Area = static_cast<f8>(vecMembers.size()) * m_pParams->m_f8CellM * m_pParams->m_f8CellM
        * std::sqrt((std::max<f8>)(0.0, 1.0 - f8Nz * f8Nz));
}

void CLayeringAnalyzer::BuildFacadeFeatures(const STAnalysisResult& theResult, const STBuildParams& theParams,
                                            std::vector<STFeature>& vecFeatures) const
{
    for (const STFacadePatch& thePatch : theResult.m_vecPatches)
    {
        // 面积达标、存在有效来源对，且片错位或成员单元最大错位达标
        if ((thePatch.m_f8Area < theParams.m_f8FacadeMinAreaM2) || (thePatch.m_theGap.m_i4SourceA < 0))
        {
            continue;
        }
        if ((thePatch.m_theGap.m_f8Gap < theParams.m_f8GapM) && (thePatch.m_f8MaxCellGap < theParams.m_f8GapM))
        {
            continue;
        }
        STFeature theFeature;
        theFeature.m_emClass = ClassFacade;
        theFeature.m_vecCells = thePatch.m_vecCells;
        theFeature.m_f8Area = thePatch.m_f8Area;
        theFeature.m_vec3dNormal = thePatch.m_vec3dNormal;
        theFeature.m_theGap = thePatch.m_theGap;
        theFeature.m_f8MaxCellGap = thePatch.m_f8MaxCellGap;
        theFeature.m_i4MaxGapCellIndex = thePatch.m_i4MaxGapCellIndex;
        CompleteFacadeFeature(theResult, thePatch, theParams, theFeature);
        vecFeatures.push_back(std::move(theFeature));
    }
}

void CLayeringAnalyzer::CompleteFacadeFeature(const STAnalysisResult& theResult, const STFacadePatch& thePatch,
                                              const STBuildParams& theParams, STFeature& theFeature) const
{
    if ((thePatch.m_i4FitCount <= 0) || (thePatch.m_i4FitBegin < 0)
        || (thePatch.m_i4FitBegin + thePatch.m_i4FitCount > static_cast<i4>(theResult.m_vecFits.size())))
    {
        CompleteFeature(theResult, theParams, theFeature);
        return;
    }

    // 使用统一片平面上重算的片级拟合结果填来源汇总与贴近边界个数
    theFeature.m_i4NearFaceCount = 0;
    theFeature.m_f8MaxThick = 0.0;
    const size_t u4SourceLimit = theResult.m_vecSources.size();
    for (i4 j = thePatch.m_i4FitBegin; j < thePatch.m_i4FitBegin + thePatch.m_i4FitCount; ++j)
    {
        const STSourceFit& theFit = theResult.m_vecFits[static_cast<size_t>(j)];
        theFeature.m_i4NearFaceCount += theFit.m_u1NearFace;
        if (theFit.m_u1Source >= u4SourceLimit)
        {
            continue;
        }
        STFeatureSource theSource;
        theSource.m_u1Source = theFit.m_u1Source;
        theSource.m_strLabel = SourceLabel(theResult, theFit.m_u1Source);
        theSource.m_i4SampleCount = theFit.m_i4SampleCount;
        theSource.m_i4InlierCount = theFit.m_i4InlierCount;
        theSource.m_f8BandPos = theFit.m_f8BandPos;
        theSource.m_f8Thick = (std::max<f8>)(0.0, theFit.m_f8P90 - theFit.m_f8P10);
        theSource.m_f8TMin = theFit.m_f8TMin;
        theSource.m_f8TMed = theFit.m_f8TMed;
        theSource.m_f8TMax = theFit.m_f8TMax;
        if (theSource.m_f8Thick > theFeature.m_f8MaxThick)
        {
            theFeature.m_f8MaxThick = theSource.m_f8Thick;
        }
        theFeature.m_vecSources.push_back(theSource);
    }
    FinishFeature(theResult, *theParams.m_pTrajectory, theFeature);
}

void CLayeringAnalyzer::BuildRoadFeatures(const STAnalysisResult& theResult, const STBuildParams& theParams,
                                          std::vector<STFeature>& vecFeatures) const
{
    // 1. 层间错位达标且存在有效来源对的路面单元：局部编号 0~n-1
    std::vector<i4> vecCandidate;
    std::vector<i4> vecMember(theResult.m_vecCells.size(), -1);        // 单元序号 -> 候选编号
    for (i4 i = 0; i < static_cast<i4>(theResult.m_vecCells.size()); ++i)
    {
        const STCellResult& theCell = theResult.m_vecCells[static_cast<size_t>(i)];
        if ((ClassRoad == theCell.m_emClass) && (theCell.m_theGap.m_i4SourceA >= 0)
            && (theCell.m_theGap.m_f8Gap >= theParams.m_f8GapM))
        {
            vecMember[static_cast<size_t>(i)] = static_cast<i4>(vecCandidate.size());
            vecCandidate.push_back(i);
        }
    }
    if (vecCandidate.empty())
    {
        return;
    }

    // 2. 6 邻域连通；每个连通分量生成一个路面地物
    std::vector<i4> vecParent(vecCandidate.size());
    std::iota(vecParent.begin(), vecParent.end(), 0);
    for (i4 i = 0; i < static_cast<i4>(vecCandidate.size()); ++i)
    {
        UnionRoadNeighbors(theResult, vecMember, i, vecCandidate[static_cast<size_t>(i)], vecParent);
    }
    std::vector<std::vector<i4>> vecGroups;
    GroupMembers(vecParent, vecCandidate, vecGroups);
    for (const std::vector<i4>& vecMembers : vecGroups)
    {
        if (!vecMembers.empty())
        {
            STFeature theFeature;
            MakeRoadFeature(vecMembers, theResult, theParams, theFeature);
            vecFeatures.push_back(std::move(theFeature));
        }
    }
}

void CLayeringAnalyzer::MakeRoadFeature(const std::vector<i4>& vecMembers, const STAnalysisResult& theResult,
                                        const STBuildParams& theParams, STFeature& theFeature) const
{
    theFeature = STFeature();
    theFeature.m_emClass = ClassRoad;
    theFeature.m_vecCells = vecMembers;
    theFeature.m_f8Area = static_cast<f8>(vecMembers.size()) * theResult.m_f8CellM * theResult.m_f8CellM;

    // 层间错位取成员单元的最大值及其来源对；参考平面法向按内点数加权
    vec3d vec3dSumNormal = vec3d::Zero();
    for (const i4 i4CellIndex : vecMembers)
    {
        const STCellResult& theCell = theResult.m_vecCells[static_cast<size_t>(i4CellIndex)];
        if ((theCell.m_theGap.m_i4SourceA >= 0)
            && ((theFeature.m_theGap.m_i4SourceA < 0) || (theCell.m_theGap.m_f8Gap > theFeature.m_theGap.m_f8Gap)))
        {
            theFeature.m_theGap = theCell.m_theGap;
            theFeature.m_i4MaxGapCellIndex = i4CellIndex;
        }
        f8 f8Weight = 0.0;
        for (i4 j = theCell.m_i4FitBegin; j < theCell.m_i4FitBegin + theCell.m_i4FitCount; ++j)
        {
            f8Weight += static_cast<f8>(theResult.m_vecFits[static_cast<size_t>(j)].m_i4InlierCount);
        }
        vec3dSumNormal += f8Weight * theCell.m_vec3dNormal;
    }
    theFeature.m_f8MaxCellGap = theFeature.m_theGap.m_f8Gap;
    theFeature.m_vec3dNormal = vec3d(0.0, 0.0, 1.0);
    if (vec3dSumNormal.squaredNorm() > 0.0)
    {
        theFeature.m_vec3dNormal = vec3dSumNormal.normalized();
    }
    CompleteFeature(theResult, theParams, theFeature);
}

void CLayeringAnalyzer::CompleteFeature(const STAnalysisResult& theResult, const STBuildParams& theParams,
                                        STFeature& theFeature) const
{
    // 贴近单元边界的成员来源个数；各来源的汇总由成员单元的拟合结果得到
    theFeature.m_i4NearFaceCount = 0;
    for (const i4 i4CellIndex : theFeature.m_vecCells)
    {
        const STCellResult& theCell = theResult.m_vecCells[static_cast<size_t>(i4CellIndex)];
        for (i4 j = theCell.m_i4FitBegin; j < theCell.m_i4FitBegin + theCell.m_i4FitCount; ++j)
        {
            theFeature.m_i4NearFaceCount += theResult.m_vecFits[static_cast<size_t>(j)].m_u1NearFace;
        }
    }
    theFeature.m_f8MaxThick = 0.0;
    for (i4 i = 0; i < static_cast<i4>(theResult.m_vecSources.size()); ++i)
    {
        STFeatureSource theSource;
        SummarizeSource(theResult, theFeature.m_vecCells, static_cast<u1>(i), theSource);
        if (theSource.m_i4SampleCount > 0)
        {
            if (theSource.m_f8Thick > theFeature.m_f8MaxThick)
            {
                theFeature.m_f8MaxThick = theSource.m_f8Thick;
            }
            theFeature.m_vecSources.push_back(theSource);
        }
    }
    FinishFeature(theResult, *theParams.m_pTrajectory, theFeature);
}

void CLayeringAnalyzer::SummarizeSource(const STAnalysisResult& theResult, const std::vector<i4>& vecCells,
                                        u1 u1Source, STFeatureSource& theSource) const
{
    STSourceSum theSum;
    for (const i4 i4CellIndex : vecCells)
    {
        const STCellResult& theCell = theResult.m_vecCells[static_cast<size_t>(i4CellIndex)];
        for (i4 j = theCell.m_i4FitBegin; j < theCell.m_i4FitBegin + theCell.m_i4FitCount; ++j)
        {
            const STSourceFit& theFit = theResult.m_vecFits[static_cast<size_t>(j)];
            if (theFit.m_u1Source != u1Source)
            {
                continue;
            }
            theSum.m_i4SampleCount += theFit.m_i4SampleCount;
            theSum.m_i4InlierCount += theFit.m_i4InlierCount;
            theSum.m_vecBand.push_back(theFit.m_f8BandPos);
            theSum.m_vecThick.push_back(theFit.m_f8P90 - theFit.m_f8P10);
            theSum.m_vecTMin.push_back(theFit.m_f8TMin);
            theSum.m_vecTMed.push_back(theFit.m_f8TMed);
            theSum.m_vecTMax.push_back(theFit.m_f8TMax);
        }
    }

    theSource = STFeatureSource();
    theSource.m_u1Source = u1Source;
    theSource.m_strLabel = SourceLabel(theResult, u1Source);
    if (theSum.m_vecBand.empty())
    {
        return;
    }

    // 样本数、内点数取和；点带位置、厚度、中位时刻取各成员单元的中位数；采集时刻的范围取极值
    theSource.m_i4SampleCount = theSum.m_i4SampleCount;
    theSource.m_i4InlierCount = theSum.m_i4InlierCount;
    theSource.m_f8BandPos = Median(theSum.m_vecBand);
    theSource.m_f8Thick = Median(theSum.m_vecThick);
    theSource.m_f8TMin = *std::min_element(theSum.m_vecTMin.begin(), theSum.m_vecTMin.end());
    theSource.m_f8TMed = Median(theSum.m_vecTMed);
    theSource.m_f8TMax = *std::max_element(theSum.m_vecTMax.begin(), theSum.m_vecTMax.end());
}

void CLayeringAnalyzer::FinishFeature(const STAnalysisResult& theResult, const CPosTrajectory& theTrajectory,
                                      STFeature& theFeature) const
{
    // 代表位置：成员单元参考点的均值；包围盒
    vec3d vec3dSum = vec3d::Zero();
    vec3d vec3dMin = vec3d::Constant((std::numeric_limits<f8>::infinity)());
    vec3d vec3dMax = vec3d::Constant(-(std::numeric_limits<f8>::infinity)());
    for (const i4 i4CellIndex : theFeature.m_vecCells)
    {
        const vec3d& vec3dCenter = theResult.m_vecCells[static_cast<size_t>(i4CellIndex)].m_vec3dCenter;
        vec3dSum += vec3dCenter;
        vec3dMin = vec3dMin.cwiseMin(vec3dCenter);
        vec3dMax = vec3dMax.cwiseMax(vec3dCenter);
    }
    theFeature.m_i4CellCount = static_cast<i4>(theFeature.m_vecCells.size());
    theFeature.m_vec3dCenter = vec3dSum / static_cast<f8>(theFeature.m_vecCells.size());
    theFeature.m_f8MinE = vec3dMin.x();
    theFeature.m_f8MaxE = vec3dMax.x();
    theFeature.m_f8MinN = vec3dMin.y();
    theFeature.m_f8MaxN = vec3dMax.y();
    theFeature.m_f8MinZ = vec3dMin.z();
    theFeature.m_f8MaxZ = vec3dMax.z();

    // 各来源：中位采集时刻对应的轨迹点；时间超出 POS 范围时序号为 -1
    for (STFeatureSource& theSource : theFeature.m_vecSources)
    {
        i4 i4Epoch = -1;
        theSource.m_i4EpochIndex = -1;
        theSource.m_vec3dSensor = vec3d::Zero();
        if (0 == theTrajectory.FindEpoch(theSource.m_f8TMed, i4Epoch))
        {
            const STEpoch& theEpoch = theTrajectory.Epochs()[static_cast<size_t>(i4Epoch)];
            theSource.m_i4EpochIndex = i4Epoch;
            theSource.m_vec3dSensor = vec3d(theEpoch.m_f8E, theEpoch.m_f8N, theEpoch.m_f8H);
        }
    }
}

i4 CLayeringAnalyzer::BuildFeatures(const STAnalysisResult& theResult, const STBuildParams& theParams,
                                    std::vector<STFeature>& vecFeatures) const
{
    // 入口检查：阈值与最小面积不为负，轨迹非空
    if ((theParams.m_f8GapM < 0.0) || (theParams.m_f8FacadeMinAreaM2 < 0.0) || (NULL == theParams.m_pTrajectory))
    {
        return LV_ERR_CONFIG;
    }
    vecFeatures.clear();
    BuildFacadeFeatures(theResult, theParams, vecFeatures);
    BuildRoadFeatures(theResult, theParams, vecFeatures);

    // 按层间错位从大到小排序，从 1 起编号
    std::stable_sort(vecFeatures.begin(), vecFeatures.end(),
        [](const STFeature& theFeatureA, const STFeature& theFeatureB)
        { return theFeatureA.m_theGap.m_f8Gap > theFeatureB.m_theGap.m_f8Gap; });
    for (i4 i = 0; i < static_cast<i4>(vecFeatures.size()); ++i)
    {
        vecFeatures[static_cast<size_t>(i)].m_i4Id = i + 1;
    }
    return LV_OK;
}

ENUM_PAIR_GROUP CLayeringAnalyzer::PairGroup(const STSourceConfig& theSourceA, const STSourceConfig& theSourceB)
{
    if ((theSourceA.m_i4LidarNo < 0) || (theSourceB.m_i4LidarNo < 0))
    {
        return GroupOther;
    }
    if (theSourceA.m_i4LidarNo == theSourceB.m_i4LidarNo)
    {
        return GroupSameLidar;
    }
    return (theSourceA.m_strDirection == theSourceB.m_strDirection) ? GroupSameDir : GroupCrossDir;
}

std::string CLayeringAnalyzer::PairGroupText(ENUM_PAIR_GROUP emGroup)
{
    switch (emGroup)
    {
    case GroupSameLidar:
        return "同雷达去/回";
    case GroupSameDir:
        return "雷达间同向";
    case GroupCrossDir:
        return "雷达间异向";
    default:
        return "其他";
    }
}

void CLayeringAnalyzer::BuildDiagnostics(const STAnalysisResult& theResult, f8 f8GapM, STDiagnosticSummary& theSummary)
{
    theSummary = STDiagnosticSummary();
    theSummary.m_f8GapM = (f8GapM > 0.0) ? f8GapM : 0.0;
    const i4 i4SourceCount = static_cast<i4>(theResult.m_vecSources.size());
    if ((i4SourceCount <= 0) || theResult.m_vecCells.empty())
    {
        return;
    }

    // 桶索引：类别 0=路面、1=建筑立面；分组顺序：同雷达去/回、雷达间同向、雷达间异向、其他
    const ENUM_CELL_CLASS arrClass[2] = {ClassRoad, ClassFacade};
    const ENUM_PAIR_GROUP arrGroupOrder[4] = {GroupSameLidar, GroupSameDir, GroupCrossDir, GroupOther};
    auto fnGroupSlot = [](ENUM_PAIR_GROUP emGroup) -> i4
    {
        switch (emGroup)
        {
        case GroupSameLidar:
            return 0;
        case GroupSameDir:
            return 1;
        case GroupCrossDir:
            return 2;
        default:
            return 3;
        }
    };

    struct STPairBucket
    {
        std::vector<f8> m_vecAbs;
        std::vector<f8> m_vecSigned;
    };
    const size_t u4PairStride = static_cast<size_t>(i4SourceCount) * static_cast<size_t>(i4SourceCount);
    std::vector<STPairBucket> vecPairBuckets(2 * u4PairStride);
    std::vector<std::vector<f8>> vecGroupAbs(8);                             // 4 分组 × 2 类别
    std::vector<std::vector<f8>> vecSourceThick(2 * static_cast<size_t>(i4SourceCount));

    // 遍历所有已分类单元：统计单来源厚度及全部两两来源对错位（不限于单单元最差一对）
    for (const STCellResult& theCell : theResult.m_vecCells)
    {
        i4 i4Cls = -1;
        if (ClassRoad == theCell.m_emClass)
        {
            i4Cls = 0;
        }
        else if (ClassFacade == theCell.m_emClass)
        {
            i4Cls = 1;
        }
        else
        {
            continue;
        }
        if ((theCell.m_i4FitBegin < 0) || (theCell.m_i4FitCount <= 0)
            || (theCell.m_i4FitBegin + theCell.m_i4FitCount > static_cast<i4>(theResult.m_vecFits.size())))
        {
            continue;
        }
        for (i4 i = theCell.m_i4FitBegin; i < theCell.m_i4FitBegin + theCell.m_i4FitCount; ++i)
        {
            const STSourceFit& theFitA = theResult.m_vecFits[static_cast<size_t>(i)];
            const i4 i4SrcA = static_cast<i4>(theFitA.m_u1Source);
            if (i4SrcA >= i4SourceCount)
            {
                continue;
            }
            const f8 f8Thick = theFitA.m_f8P90 - theFitA.m_f8P10;
            if (std::isfinite(f8Thick))
            {
                vecSourceThick[static_cast<size_t>(i4Cls * i4SourceCount + i4SrcA)].push_back(
                    (std::max<f8>)(0.0, f8Thick));
            }
            for (i4 j = i + 1; j < theCell.m_i4FitBegin + theCell.m_i4FitCount; ++j)
            {
                const STSourceFit& theFitB = theResult.m_vecFits[static_cast<size_t>(j)];
                const i4 i4SrcB = static_cast<i4>(theFitB.m_u1Source);
                if ((i4SrcB >= i4SourceCount) || (i4SrcA == i4SrcB))
                {
                    continue;
                }
                i4 i4A = i4SrcA;
                i4 i4B = i4SrcB;
                f8 f8Signed = theFitB.m_f8BandPos - theFitA.m_f8BandPos;
                if (i4A > i4B)
                {
                    std::swap(i4A, i4B);
                    f8Signed = -f8Signed;
                }
                if (!std::isfinite(f8Signed))
                {
                    continue;
                }
                const f8 f8Abs = std::fabs(f8Signed);
                const size_t u4PairIdx = static_cast<size_t>(i4Cls) * u4PairStride
                    + static_cast<size_t>(i4A) * static_cast<size_t>(i4SourceCount) + static_cast<size_t>(i4B);
                vecPairBuckets[u4PairIdx].m_vecAbs.push_back(f8Abs);
                vecPairBuckets[u4PairIdx].m_vecSigned.push_back(f8Signed);

                const ENUM_PAIR_GROUP emGroup = PairGroup(
                    theResult.m_vecSources[static_cast<size_t>(i4A)],
                    theResult.m_vecSources[static_cast<size_t>(i4B)]);
                vecGroupAbs[static_cast<size_t>(fnGroupSlot(emGroup) * 2 + i4Cls)].push_back(f8Abs);
            }
        }
    }

    // 1. 按（分组，类别）汇总
    for (i4 g = 0; g < 4; ++g)
    {
        for (i4 c = 0; c < 2; ++c)
        {
            std::vector<f8>& vecAbs = vecGroupAbs[static_cast<size_t>(g * 2 + c)];
            if (vecAbs.empty())
            {
                continue;
            }
            std::sort(vecAbs.begin(), vecAbs.end());
            STGroupDiag theDiag;
            theDiag.m_emGroup = arrGroupOrder[g];
            theDiag.m_emClass = arrClass[c];
            theDiag.m_i4PairCellCount = static_cast<i4>(vecAbs.size());
            theDiag.m_f8P50Gap = Quantile(vecAbs, 0.5);
            theDiag.m_f8P90Gap = Quantile(vecAbs, 0.9);
            theDiag.m_f8MaxGap = vecAbs.back();
            const std::vector<f8>::const_iterator itOver = std::lower_bound(vecAbs.begin(), vecAbs.end(),
                theSummary.m_f8GapM);
            theDiag.m_i4OverThresholdCount = static_cast<i4>(vecAbs.end() - itOver);
            theSummary.m_vecGroups.push_back(theDiag);
        }
    }

    // 2. 按（来源对，类别）汇总：按分组顺序、类别、来源序号排列
    for (i4 g = 0; g < 4; ++g)
    {
        for (i4 c = 0; c < 2; ++c)
        {
            for (i4 i4A = 0; i4A < i4SourceCount; ++i4A)
            {
                for (i4 i4B = i4A + 1; i4B < i4SourceCount; ++i4B)
                {
                    const ENUM_PAIR_GROUP emGroup = PairGroup(
                        theResult.m_vecSources[static_cast<size_t>(i4A)],
                        theResult.m_vecSources[static_cast<size_t>(i4B)]);
                    if (emGroup != arrGroupOrder[g])
                    {
                        continue;
                    }
                    const size_t u4PairIdx = static_cast<size_t>(c) * u4PairStride
                        + static_cast<size_t>(i4A) * static_cast<size_t>(i4SourceCount) + static_cast<size_t>(i4B);
                    STPairBucket& theBucket = vecPairBuckets[u4PairIdx];
                    if (theBucket.m_vecAbs.empty())
                    {
                        continue;
                    }
                    std::sort(theBucket.m_vecAbs.begin(), theBucket.m_vecAbs.end());
                    std::sort(theBucket.m_vecSigned.begin(), theBucket.m_vecSigned.end());
                    STPairDiag theDiag;
                    theDiag.m_i4SourceA = i4A;
                    theDiag.m_i4SourceB = i4B;
                    theDiag.m_emGroup = emGroup;
                    theDiag.m_emClass = arrClass[c];
                    theDiag.m_i4CellCount = static_cast<i4>(theBucket.m_vecAbs.size());
                    theDiag.m_f8P50Gap = Quantile(theBucket.m_vecAbs, 0.5);
                    theDiag.m_f8P90Gap = Quantile(theBucket.m_vecAbs, 0.9);
                    theDiag.m_f8MaxGap = theBucket.m_vecAbs.back();
                    theDiag.m_f8SignedMedian = Quantile(theBucket.m_vecSigned, 0.5);
                    const std::vector<f8>::const_iterator itOver = std::lower_bound(
                        theBucket.m_vecAbs.begin(), theBucket.m_vecAbs.end(), theSummary.m_f8GapM);
                    theDiag.m_i4OverThresholdCount = static_cast<i4>(theBucket.m_vecAbs.end() - itOver);
                    theSummary.m_vecPairs.push_back(theDiag);
                }
            }
        }
    }

    // 3. 按（来源，类别）的点带厚度汇总
    for (i4 i4Src = 0; i4Src < i4SourceCount; ++i4Src)
    {
        for (i4 c = 0; c < 2; ++c)
        {
            std::vector<f8>& vecThick = vecSourceThick[static_cast<size_t>(c * i4SourceCount + i4Src)];
            if (vecThick.empty())
            {
                continue;
            }
            std::sort(vecThick.begin(), vecThick.end());
            STSourceDiag theDiag;
            theDiag.m_u1Source = static_cast<u1>(i4Src);
            theDiag.m_emClass = arrClass[c];
            theDiag.m_i4CellCount = static_cast<i4>(vecThick.size());
            theDiag.m_f8P50Thick = Quantile(vecThick, 0.5);
            theDiag.m_f8P90Thick = Quantile(vecThick, 0.9);
            theDiag.m_f8MaxThick = vecThick.back();
            theSummary.m_vecSources.push_back(theDiag);
        }
    }
}

i4 CLayeringAnalyzer::FindCell(const std::vector<STCellResult>& vecCells, CELLKEY i8Key)
{
    // 单元结果按单元键升序：二分查找
    std::vector<STCellResult>::const_iterator itCell = std::lower_bound(vecCells.begin(), vecCells.end(), i8Key,
        [](const STCellResult& theCell, CELLKEY i8Find) { return theCell.m_u64Key < i8Find; });
    if ((itCell == vecCells.end()) || (itCell->m_u64Key != i8Key))
    {
        return -1;
    }
    return static_cast<i4>(itCell - vecCells.begin());
}

CELLKEY CLayeringAnalyzer::NeighborKey(CELLKEY i8Key, i4 i4Axis, i4 i4Step)
{
    i4 i4I = 0;
    i4 i4J = 0;
    i4 i4K = 0;
    STCellKeyOp::Decode(i8Key, i4I, i4J, i4K);
    i4& i4Ref = (0 == i4Axis) ? i4I : ((1 == i4Axis) ? i4J : i4K);
    i4Ref += i4Step;
    if (!STCellKeyOp::InRange(i4I) || !STCellKeyOp::InRange(i4J) || !STCellKeyOp::InRange(i4K))
    {
        return i8Key;                   // 越出可表示范围：返回原键（查不到相邻统计行，自然不合并）
    }
    return STCellKeyOp::Make(i4I, i4J, i4K);
}

i4 CLayeringAnalyzer::FindRoot(std::vector<i4>& vecParent, i4 i4Index)
{
    // 入口检查
    if ((i4Index < 0) || (i4Index >= static_cast<i4>(vecParent.size())))
    {
        return i4Index;
    }
    while (vecParent[static_cast<size_t>(i4Index)] != i4Index)
    {
        // 路径折半：祖父节点直接作为新的父节点
        vecParent[static_cast<size_t>(i4Index)] = vecParent[static_cast<size_t>(vecParent[static_cast<size_t>(i4Index)])];
        i4Index = vecParent[static_cast<size_t>(i4Index)];
    }
    return i4Index;
}

void CLayeringAnalyzer::UnionRoot(std::vector<i4>& vecParent, i4 i4A, i4 i4B)
{
    const i4 i4RootA = FindRoot(vecParent, i4A);
    const i4 i4RootB = FindRoot(vecParent, i4B);
    if (i4RootA < i4RootB)
    {
        vecParent[static_cast<size_t>(i4RootB)] = i4RootA;
    }
    else if (i4RootB < i4RootA)
    {
        vecParent[static_cast<size_t>(i4RootA)] = i4RootB;
    }
}

i4 CLayeringAnalyzer::NearFaceCode(const vec3d& vec3dNormal, const vec3d& vec3dCentroidRel, f8 f8HalfCellM, f8 f8TolM)
{
    // 法向最贴近的坐标轴（路面对应高程轴，立面对应东向或北向轴）
    const f8 arrAbsolute[3] = {std::fabs(vec3dNormal.x()), std::fabs(vec3dNormal.y()), std::fabs(vec3dNormal.z())};
    const f8 arrCentroid[3] = {vec3dCentroidRel.x(), vec3dCentroidRel.y(), vec3dCentroidRel.z()};
    i4 i4Axis = 0;
    for (i4 i = 1; i < 3; ++i)
    {
        if (arrAbsolute[i] > arrAbsolute[i4Axis])
        {
            i4Axis = i;
        }
    }
    if (f8HalfCellM - std::fabs(arrCentroid[i4Axis]) >= f8TolM)
    {
        return 0;                       // 离最近的面不小于内点距离：不贴近
    }
    const i4 i4Side = (arrCentroid[i4Axis] >= 0.0) ? 1 : -1;
    return (i4Axis + 1) * i4Side;
}

u8 CLayeringAnalyzer::SeedOf(CELLKEY i8Key, u1 u1Source)
{
    // 单元键与来源序号散列后经 splitmix64 混合
    u8 u8Value = static_cast<u8>(i8Key) * 0x9E3779B97F4A7C15ULL
        ^ (static_cast<u8>(u1Source) + 0x9E3779B97F4A7C15ULL);
    u8Value = (u8Value ^ (u8Value >> 30)) * 0xBF58476D1CE4E5B9ULL;
    u8Value = (u8Value ^ (u8Value >> 27)) * 0x94D049BB133111EBULL;
    return u8Value ^ (u8Value >> 31);
}

f8 CLayeringAnalyzer::Quantile(const std::vector<f8>& vecSorted, f8 f8Q)
{
    // 入口检查：空数组返回 0
    const i4 i4Last = static_cast<i4>(vecSorted.size()) - 1;
    if (i4Last < 0)
    {
        return 0.0;
    }
    i4 i4Index = static_cast<i4>(std::lround(f8Q * static_cast<f8>(i4Last)));
    i4Index = (std::max<i4>)(0, (std::min<i4>)(i4Last, i4Index));
    return vecSorted[static_cast<size_t>(i4Index)];
}

f8 CLayeringAnalyzer::WeightedQuantile(const std::vector<f8>& vecValue, const std::vector<f8>& vecWeight,
                                       const std::vector<i4>& vecOrder, f8 f8Q)
{
    // 入口检查：没有值返回 0
    if (vecOrder.empty() || (vecValue.size() != vecWeight.size()))
    {
        return 0.0;
    }
    f8 f8Total = 0.0;
    for (const f8 f8Weight : vecWeight)
    {
        f8Total += f8Weight;
    }
    const f8 f8Target = f8Q * f8Total;
    f8 f8Accumulated = 0.0;
    for (const i4 i4Index : vecOrder)
    {
        f8Accumulated += vecWeight[static_cast<size_t>(i4Index)];
        if (f8Accumulated >= f8Target - f8Epsilon)
        {
            return vecValue[static_cast<size_t>(i4Index)];
        }
    }
    return vecValue[static_cast<size_t>(vecOrder.back())];
}

u8 CLayeringAnalyzer::ColumnKey(i4 i4ColI, i4 i4ColJ)
{
    return (static_cast<u8>(i4ColJ + STCellKeyOp::i4Half) << STCellKeyOp::i4Bits)
        | static_cast<u8>(i4ColI + STCellKeyOp::i4Half);
}

i4 CLayeringAnalyzer::FloorDiv(i4 i4Value, i4 i4Divisor)
{
    const i4 i4Quotient = i4Value / i4Divisor;
    return ((i4Value % i4Divisor) < 0) ? i4Quotient - 1 : i4Quotient;
}

f8 CLayeringAnalyzer::Median(std::vector<f8>& vecValue)
{
    if (vecValue.empty())
    {
        return 0.0;
    }
    std::sort(vecValue.begin(), vecValue.end());
    return Quantile(vecValue, 0.5);
}

std::string CLayeringAnalyzer::SourceLabel(const STAnalysisResult& theResult, u1 u1Source)
{
    if (u1Source < theResult.m_vecSources.size())
    {
        return theResult.m_vecSources[static_cast<size_t>(u1Source)].m_strLabel;
    }
    return std::string();
}
