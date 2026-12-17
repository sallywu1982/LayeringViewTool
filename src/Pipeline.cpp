/*
* Copyright (c) 2026, 武汉际上导航科技有限公司
* All rights reserved.
*
* 文件名称：Pipeline.cpp
* 文件标识：见 Pipeline.h
* 摘    要：流程编排的实现。
*
* 当前版本：1.0
* 作    者：wusha
* 完成日期：2026年11月27日
*/

#include "Pipeline.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include "LayeringError.h"
#include "Logger.h"
#include "PathCodec.h"

i4 CPipeline::Open(const std::string& strIniPath, const PROGRESSFN& fnProgress)
{
    // 入口检查：进度回调非空
    if (!fnProgress)
    {
        return LV_ERR_CONFIG;
    }
    const std::chrono::steady_clock::time_point tpStart = std::chrono::steady_clock::now();
    m_vecHeaders.clear();
    m_vecIndexes.clear();
    m_pResult.reset();
    m_vecFeatures.clear();
    m_mapRows.clear();
    m_u8TotalPoints = 0;
    m_u8OutOfRange = 0;

    // 读工作区配置、读 POS 并投影、解析各 LAS 文件头
    if (!fnProgress(0, "读取工作区配置"))
    {
        return LV_ERR_CANCELLED;
    }
    i4 i4Ret = CWorkspaceConfig::Load(strIniPath, m_theConfig);
    if (LV_OK != i4Ret)
    {
        return i4Ret;
    }
    if (!fnProgress(2, "读取 POS 并投影"))
    {
        return LV_ERR_CANCELLED;
    }
    i4Ret = m_theTrajectory.Load(m_theConfig.m_strPosPath, m_theConfig.m_f8CentralMeridianDeg,
        m_theConfig.m_f8FalseEastingM);
    if (LV_OK != i4Ret)
    {
        CLogger::Write("POS 文件无法读取或校验不通过：" + m_theConfig.m_strPosPath);
        return i4Ret;
    }
    if (!fnProgress(4, "解析 LAS 文件头"))
    {
        return LV_ERR_CANCELLED;
    }
    i4Ret = LoadSources();
    if (LV_OK == i4Ret)
    {
        i4Ret = OpenAnalysis(fnProgress);
    }
    if (LV_OK == i4Ret)
    {
        const f8 f8Seconds = std::chrono::duration<f8>(std::chrono::steady_clock::now() - tpStart).count();
        CLogger::Write("打开工作区完成，耗时 " + STTextOp::Number(f8Seconds, 1) + " s");
    }
    return i4Ret;
}

i4 CPipeline::Rebuild(f8 f8GapM, f8 f8FacadeMinAreaM2, std::vector<STFeature>& vecFeatures) const
{
    // 入口检查：工作区已打开
    if (!IsOpened())
    {
        return LV_ERR_NO_DATA;
    }
    STBuildParams theParams;
    theParams.m_f8GapM = f8GapM;
    theParams.m_f8FacadeMinAreaM2 = f8FacadeMinAreaM2;
    theParams.m_pTrajectory = &m_theTrajectory;
    CLayeringAnalyzer theAnalyzer;
    return theAnalyzer.BuildFeatures(*m_pResult, theParams, vecFeatures);
}

i4 CPipeline::QueryWindow(i4 i4Index, i4 i4N, STWindowQuery& theQuery) const
{
    // 入口检查：工作区已打开
    theQuery = STWindowQuery();
    if (!IsOpened())
    {
        return LV_ERR_NO_DATA;
    }
    i4 i4Ret = m_theTrajectory.WindowOf(i4Index, i4N, theQuery.m_f8Begin, theQuery.m_f8End,
        theQuery.m_i4First, theQuery.m_i4Last);
    if (0 != i4Ret)
    {
        return LV_ERR_POS;
    }
    theQuery.m_i4Index = i4Index;

    // 各份 LAS 各查一次；时间索引的文件流不可并发使用，查询期间加锁
    std::lock_guard<std::mutex> theGuard(m_theQueryMutex);
    theQuery.m_vecCounts.assign(m_vecIndexes.size(), 0);
    for (i4 i = 0; i < static_cast<i4>(m_vecIndexes.size()); ++i)
    {
        const u1 u1Source = static_cast<u1>(i);
        const STSourceConfig& theSourceCfg = m_theConfig.m_vecSources[static_cast<size_t>(i)];
        CLasTimeIndex::PointFn fnPoint = [&theQuery, &theSourceCfg, u1Source](const STLasPoint& thePoint)
        {
            if (!theSourceCfg.MatchPoint(thePoint))
            {
                return;
            }
            theQuery.m_vecPoints.push_back(vec3d(thePoint.m_f8X, thePoint.m_f8Y, thePoint.m_f8Z));
            theQuery.m_vecSources.push_back(u1Source);
            ++theQuery.m_vecCounts[static_cast<size_t>(u1Source)];
        };
        i4Ret = m_vecIndexes[static_cast<size_t>(i)]->QueryWindow(theQuery.m_f8Begin, theQuery.m_f8End, fnPoint);
        if (LV_OK != i4Ret)
        {
            return i4Ret;
        }
    }
    return LV_OK;
}

const STWorkspaceConfig& CPipeline::Config() const
{
    return m_theConfig;
}

const CPosTrajectory& CPipeline::Trajectory() const
{
    return m_theTrajectory;
}

const STAnalysisResult& CPipeline::Result() const
{
    return *m_pResult;
}

bool CPipeline::IsOpened() const
{
    return NULL != m_pResult;
}

bool CPipeline::FindNearestActiveEpoch(i4 i4FromEpoch, i4& i4TargetEpoch) const
{
    i4TargetEpoch = -1;
    if (!IsOpened() || (m_theTrajectory.Count() <= 0))
    {
        return false;
    }
    const f8 f8PosMin = m_theTrajectory.MinTime();
    const f8 f8PosMax = m_theTrajectory.MaxTime();
    i4 i4BestDist = (std::numeric_limits<i4>::max)();

    auto fnConsiderTime = [&](f8 f8Time)
    {
        if (!std::isfinite(f8Time) || (f8Time < f8PosMin) || (f8Time > f8PosMax))
        {
            return;
        }
        i4 i4Idx = -1;
        if ((0 == m_theTrajectory.FindEpoch(f8Time, i4Idx)) && (i4Idx >= 0))
        {
            const i4 i4Dist = (i4Idx >= i4FromEpoch) ? (i4Idx - i4FromEpoch) : (i4FromEpoch - i4Idx);
            if (i4Dist < i4BestDist)
            {
                i4BestDist = i4Dist;
                i4TargetEpoch = i4Idx;
            }
        }
    };

    // 优先使用已通过来源过滤与平面拟合的单元采集时刻
    for (const STSourceFit& theFit : m_pResult->m_vecFits)
    {
        fnConsiderTime(theFit.m_f8TMed);
    }
    if (i4TargetEpoch >= 0)
    {
        return true;
    }

    // 兜底：从各 LAS 时间索引块与 POS 时间重叠的区间取最近时刻
    for (const std::unique_ptr<CLasTimeIndex>& pIndex : m_vecIndexes)
    {
        if (NULL == pIndex)
        {
            continue;
        }
        for (const STLasBlock& theBlock : pIndex->Blocks())
        {
            if ((theBlock.m_f8MaxTime < f8PosMin) || (theBlock.m_f8MinTime > f8PosMax))
            {
                continue;
            }
            const f8 f8OverlapBegin = (std::max<f8>)(f8PosMin, theBlock.m_f8MinTime);
            const f8 f8OverlapEnd = (std::min<f8>)(f8PosMax, theBlock.m_f8MaxTime);
            fnConsiderTime(0.5 * (f8OverlapBegin + f8OverlapEnd));
        }
    }
    return (i4TargetEpoch >= 0);
}

i4 CPipeline::LoadSources()
{
    // 单元键基准：POS 范围的中点所在的整格
    const vec3d vec3dCenter = m_theTrajectory.Center();
    const f8 f8CellM = m_theConfig.m_f8CellM;
    m_vec3iBase = vec3i(static_cast<i4>(std::floor(vec3dCenter.x() / f8CellM)),
        static_cast<i4>(std::floor(vec3dCenter.y() / f8CellM)),
        static_cast<i4>(std::floor(vec3dCenter.z() / f8CellM)));

    // 逐份解析文件头并判断是否支持
    for (i4 i = 0; i < static_cast<i4>(m_theConfig.m_vecSources.size()); ++i)
    {
        const STSourceConfig& theSource = m_theConfig.m_vecSources[static_cast<size_t>(i)];
        STLasHeader theHead;
        const i4 i4Ret = CLasTimeIndex::ParseHeader(theSource.m_strLasPath, theHead);
        if (LV_OK != i4Ret)
        {
            std::string strText;
            CLvError::Text(i4Ret, strText);
            CLogger::Write("来源 " + theSource.m_strLabel + " 无法使用：" + theSource.m_strLasPath
                + "；" + strText);
            return i4Ret;
        }
        const std::string strFilter = theSource.FilterText();
        CLogger::Write("来源 " + theSource.m_strLabel + "：" + theSource.m_strLasPath
            + (strFilter.empty() ? std::string() : ("（过滤 " + strFilter + "）"))
            + "，LAS " + std::to_string(theHead.m_u1VersionMajor) + "." + std::to_string(theHead.m_u1VersionMinor)
            + " 点格式 " + std::to_string(theHead.m_u1PointFormat)
            + "，文件点数 " + std::to_string(theHead.m_u8PointCount));
        m_vecHeaders.push_back(theHead);
        m_vecIndexes.push_back(std::unique_ptr<CLasTimeIndex>(new CLasTimeIndex()));
        m_u8TotalPoints += theHead.m_u8PointCount;
    }
    return LV_OK;
}

i4 CPipeline::OpenAnalysis(const PROGRESSFN& fnProgress)
{
    // 缓存目录不存在则建（时间索引缓存与评估缓存都写在里面）
    std::error_code theError;
    std::filesystem::create_directories(pathcodec::ToPath(m_theConfig.m_strCacheDir), theError);
    if (theError)
    {
        CLogger::Write("无法创建缓存目录：" + m_theConfig.m_strCacheDir);
        return LV_ERR_IO;
    }

    // 先判断评估结果缓存，再决定是否扫描
    std::shared_ptr<STAnalysisResult> pResult(new STAnalysisResult());
    STAnalysisResult theCheck;
    FillCheck(theCheck);
    const std::string strAnalysisPath = CWorkspaceConfig::AnalysisPath(m_theConfig);
    const bool bCacheOk = (LV_OK == CAnalysisCache::Load(strAnalysisPath, theCheck, *pResult));
    i4 i4Ret = LV_OK;
    if (bCacheOk)
    {
        // 有效：载入评估结果，逐份校验时间索引缓存
        CLogger::Write("评估结果缓存有效：" + strAnalysisPath);
        i4Ret = LoadIndexes(fnProgress);
    }
    else
    {
        // 无效：扫描全部 LAS（建时间索引 + 单元统计），评估，写评估缓存
        i4Ret = ScanAll(fnProgress);
        if (LV_OK == i4Ret)
        {
            i4Ret = CheckRange();
        }
        if (LV_OK == i4Ret)
        {
            i4Ret = EvaluateAll(fnProgress, *pResult);
        }
        if (LV_OK == i4Ret)
        {
            i4Ret = CAnalysisCache::Save(strAnalysisPath, *pResult);
            CLogger::Write((LV_OK == i4Ret) ? "已写评估结果缓存：" + strAnalysisPath
                : "评估结果缓存写入失败：" + strAnalysisPath);
        }
    }
    if (LV_OK != i4Ret)
    {
        return i4Ret;
    }

    // 两条路径都在这里生成地物列表（全部成功后再切换状态，避免取消/失败留下半开状态）
    pResult->m_vecSources = m_theConfig.m_vecSources;
    if (!fnProgress(97, "生成地物列表"))
    {
        return LV_ERR_CANCELLED;
    }
    STBuildParams theBuildParams;
    theBuildParams.m_f8GapM = m_theConfig.m_f8GapM;
    theBuildParams.m_f8FacadeMinAreaM2 = m_theConfig.m_f8FacadeMinAreaM2;
    theBuildParams.m_pTrajectory = &m_theTrajectory;
    CLayeringAnalyzer theAnalyzer;
    std::vector<STFeature> vecFeatures;
    i4Ret = theAnalyzer.BuildFeatures(*pResult, theBuildParams, vecFeatures);
    if (LV_OK == i4Ret)
    {
        m_pResult = pResult;
        m_vecFeatures.swap(vecFeatures);
        LogSummary();
        fnProgress(100, "完成");
    }
    return i4Ret;
}

i4 CPipeline::ScanAll(const PROGRESSFN& fnProgress)
{
    // 入口检查：至少一份 LAS
    m_mapRows.clear();
    m_u8OutOfRange = 0;
    if (m_vecIndexes.empty())
    {
        return LV_ERR_CONFIG;
    }
    const std::chrono::steady_clock::time_point tpStart = std::chrono::steady_clock::now();

    // 线程数 = min(LAS 份数, 硬件线程数)；主线程也算一个
    const i4 i4Hardware = static_cast<i4>(std::thread::hardware_concurrency());
    const i4 i4ThreadCount = (std::max<i4>)(1,
        (std::min<i4>)(static_cast<i4>(m_vecIndexes.size()), (i4Hardware > 0) ? i4Hardware : 1));
    STScanState theState;
    theState.m_pfnProgress = &fnProgress;
    std::vector<CCellAccumulator::RowMap> vecRows(static_cast<size_t>(i4ThreadCount));
    std::vector<std::thread> vecThreads;
    try
    {
        for (i4 i = 1; i < i4ThreadCount; ++i)
        {
            vecThreads.emplace_back(&CPipeline::ScanWorker, this, std::ref(theState),
                std::ref(vecRows[static_cast<size_t>(i)]));
        }
    }
    catch (...)
    {
        theState.m_bCancel.store(true);
        for (std::thread& theThread : vecThreads)
        {
            if (theThread.joinable())
            {
                theThread.join();
            }
        }
        return LV_ERR_IO;
    }
    ScanWorker(theState, vecRows[0]);
    for (std::thread& theThread : vecThreads)
    {
        theThread.join();
    }
    if (!fnProgress(75, "汇总统计表"))
    {
        return LV_ERR_CANCELLED;
    }

    // 某份失败：返回该份的错误码；否则看是否被取消
    const i4 i4FailSource = theState.m_i4FailSource.load();
    if (i4FailSource >= 0)
    {
        return theState.m_i4FailCode.load();
    }
    if (theState.m_bCancel.load())
    {
        return LV_ERR_CANCELLED;
    }

    // 汇总各线程的统计表（移动节点，不复制），并以实际匹配点数更新总点数（供 CheckRange 与结果头使用）
    for (CCellAccumulator::RowMap& mapRows : vecRows)
    {
        for (CCellAccumulator::RowMap::iterator it = mapRows.begin(); it != mapRows.end();)
        {
            m_mapRows.insert(mapRows.extract(it++));
        }
    }
    m_u8TotalPoints = theState.m_u8MatchedPoints.load();
    m_u8OutOfRange = theState.m_u8OutOfRange.load();
    const f8 f8Seconds = std::chrono::duration<f8>(std::chrono::steady_clock::now() - tpStart).count();
    CLogger::Write("扫描完成：" + std::to_string(m_mapRows.size()) + " 个（单元，来源）统计行，耗时 "
        + STTextOp::Number(f8Seconds, 1) + " s");
    return LV_OK;
}

void CPipeline::ScanWorker(STScanState& theState, CCellAccumulator::RowMap& mapRows)
{
    for (;;)
    {
        // 领取下一份待扫描的 LAS
        const i4 i4Source = theState.m_i4Next.fetch_add(1);
        if (i4Source >= static_cast<i4>(m_vecIndexes.size()))
        {
            break;
        }
        const i4 i4Ret = ScanOne(i4Source, mapRows, theState);
        if (LV_OK != i4Ret)
        {
            // 记下首个失败，并让其余线程在下一块停下
            theState.m_bCancel.store(true);
            i4 i4Expected = -1;
            if (theState.m_i4FailSource.compare_exchange_strong(i4Expected, i4Source))
            {
                theState.m_i4FailCode.store(i4Ret);
            }
            break;
        }
    }
}

i4 CPipeline::ScanOne(i4 i4Source, CCellAccumulator::RowMap& mapRows, STScanState& theState)
{
    const std::chrono::steady_clock::time_point tpStart = std::chrono::steady_clock::now();
    CCellAccumulator theAccumulator;
    const u8 u8Seed = u8ScanSeedBase + static_cast<u8>(i4Source) * u8ScanSeedStep;
    i4 i4Ret = theAccumulator.Setup(m_theConfig.m_f8CellM, m_vec3iBase, static_cast<u1>(i4Source), u8Seed,
        m_theConfig.m_i4SamplesPerCell);
    if (LV_OK != i4Ret)
    {
        return i4Ret;
    }

    // 同一次扫描：建时间索引（写缓存）并做单元统计；多来源共用同一 LAS 文件时仅首个来源落盘索引缓存
    const STSourceConfig& theSourceCfg = m_theConfig.m_vecSources[static_cast<size_t>(i4Source)];
    STLasHeader theHead = m_vecHeaders[static_cast<size_t>(i4Source)];
    const u8 u8Declared = theHead.m_u8PointCount;
    bool bFirstSameLas = true;
    for (i4 j = 0; j < i4Source; ++j)
    {
        if (m_theConfig.m_vecSources[static_cast<size_t>(j)].m_strLasPath == theSourceCfg.m_strLasPath)
        {
            bFirstSameLas = false;
            break;
        }
    }
    const std::string strCache = bFirstSameLas
        ? CWorkspaceConfig::TimeIndexPath(m_theConfig, theSourceCfg.m_strLasPath)
        : std::string();
    const u8 u8Blocks = (theHead.m_u8PointCount + i4LasBlockRecords - 1) / i4LasBlockRecords;
    const u8 u8BlockPoints = (u8Blocks > 0) ? theHead.m_u8PointCount / u8Blocks : 0;
    u8 u8MatchedPoints = 0;
    CLasTimeIndex::PointFn fnPoint = [&theAccumulator, &theSourceCfg, &u8MatchedPoints](const STLasPoint& thePoint)
    {
        if (theSourceCfg.MatchPoint(thePoint))
        {
            ++u8MatchedPoints;
            theAccumulator.Add(thePoint);
        }
    };
    CLasTimeIndex::ProgressFn fnBlock = [this, &theState, u8BlockPoints](i4)
    {
        theState.m_u8Done.fetch_add(u8BlockPoints);
        ReportScan(theState);
        return !theState.m_bCancel.load();
    };
    i4Ret = m_vecIndexes[static_cast<size_t>(i4Source)]->Scan(theHead, strCache, fnPoint, fnBlock);
    if (LV_OK != i4Ret)
    {
        std::string strText;
        CLvError::Text(i4Ret, strText);
        CLogger::Write("扫描失败（来源 " + std::to_string(i4Source) + "）：" + strText);
        return i4Ret;
    }
    m_vecHeaders[static_cast<size_t>(i4Source)] = theHead;
    if (theHead.m_u8PointCount < u8Declared)
    {
        CLogger::Write("警告：文件比文件头声明的短，点数由 " + std::to_string(u8Declared) + " 截断为 "
            + std::to_string(theHead.m_u8PointCount));
    }

    // 统计表并入本线程的表（移动节点，不复制）
    CCellAccumulator::RowMap& mapSource = theAccumulator.Rows();
    const size_t u4Rows = mapSource.size();
    for (CCellAccumulator::RowMap::iterator it = mapSource.begin(); it != mapSource.end();)
    {
        mapRows.insert(mapSource.extract(it++));
    }
    theState.m_u8MatchedPoints.fetch_add(u8MatchedPoints);
    theState.m_u8OutOfRange.fetch_add(theAccumulator.OutOfRangeCount());
    const f8 f8Seconds = std::chrono::duration<f8>(std::chrono::steady_clock::now() - tpStart).count();
    CLogger::Write("来源 " + std::to_string(i4Source) + "（" + theSourceCfg.m_strLabel + "）：匹配 "
        + std::to_string(u8MatchedPoints) + " / " + std::to_string(theHead.m_u8PointCount)
        + " 点，统计表 " + std::to_string(u4Rows) + " 行，不计入 " + std::to_string(theAccumulator.OutOfRangeCount())
        + " 点，耗时 " + STTextOp::Number(f8Seconds, 1) + " s");
    return LV_OK;
}

void CPipeline::ReportScan(STScanState& theState)
{
    // 进度 = 已扫描点数 / 总点数，映射到 5%~75%；每涨 1% 至多报告一次
    if ((0 == m_u8TotalPoints) || (NULL == theState.m_pfnProgress))
    {
        return;
    }
    const i4 i4Percent = static_cast<i4>(theState.m_u8Done.load() * 100 / m_u8TotalPoints);
    i4 i4Last = theState.m_i4LastPercent.load();
    while (i4Percent > i4Last)
    {
        if (theState.m_i4LastPercent.compare_exchange_weak(i4Last, i4Percent))
        {
            std::lock_guard<std::mutex> theGuard(theState.m_theReportMutex);
            if (!(*theState.m_pfnProgress)(5 + i4Percent * 70 / 100, "扫描 LAS"))
            {
                theState.m_bCancel.store(true);
            }
            break;
        }
    }
}

i4 CPipeline::CheckRange() const
{
    // 越界点占比过半：判为 POS 与 LAS 不是同一测区
    if ((m_u8TotalPoints > 0) && (m_u8OutOfRange > m_u8TotalPoints / 2))
    {
        CLogger::Write("不计入统计的点 " + std::to_string(m_u8OutOfRange) + " / " + std::to_string(m_u8TotalPoints)
            + "：POS 与 LAS 可能不是同一测区");
        return LV_ERR_CELL_RANGE;
    }
    if (m_u8OutOfRange > 0)
    {
        CLogger::Write("警告：" + std::to_string(m_u8OutOfRange) + " 个点因坐标异常或整数号越界未计入统计");
    }
    return LV_OK;
}

i4 CPipeline::LoadIndexes(const PROGRESSFN& fnProgress)
{
    // 逐份校验时间索引缓存；无效的 LAS 补扫一遍（只建索引，不做统计）
    u8 u8Done = 0;
    for (i4 i = 0; i < static_cast<i4>(m_vecIndexes.size()); ++i)
    {
        const std::string strCache = CWorkspaceConfig::TimeIndexPath(m_theConfig,
            m_theConfig.m_vecSources[static_cast<size_t>(i)].m_strLasPath);
        i4 i4Ret = m_vecIndexes[static_cast<size_t>(i)]->LoadCache(m_theConfig.m_vecSources[static_cast<size_t>(i)].m_strLasPath,
            strCache);
        if (LV_ERR_CACHE == i4Ret)
        {
            CLogger::Write("时间索引缓存无效，补扫：" + m_theConfig.m_vecSources[static_cast<size_t>(i)].m_strLasPath);
            STLasHeader theHead = m_vecHeaders[static_cast<size_t>(i)];
            i4Ret = m_vecIndexes[static_cast<size_t>(i)]->Scan(theHead, strCache, CLasTimeIndex::PointFn(),
                CLasTimeIndex::ProgressFn());
            m_vecHeaders[static_cast<size_t>(i)] = theHead;
        }
        if (LV_OK != i4Ret)
        {
            std::string strText;
            CLvError::Text(i4Ret, strText);
            CLogger::Write("时间索引无法建立：" + m_theConfig.m_vecSources[static_cast<size_t>(i)].m_strLasPath
                + "；" + strText);
            return i4Ret;
        }
        u8Done += m_vecHeaders[static_cast<size_t>(i)].m_u8PointCount;
        const i4 i4Pct = (m_u8TotalPoints > 0) ? (5 + static_cast<i4>(u8Done * 70 / m_u8TotalPoints)) : 75;
        if (!fnProgress(i4Pct, "校验时间索引缓存"))
        {
            return LV_ERR_CANCELLED;
        }
    }
    return LV_OK;
}

i4 CPipeline::EvaluateAll(const PROGRESSFN& fnProgress, STAnalysisResult& theResult)
{
    FillCheck(theResult);

    STEvaluateParams theParams;
    theParams.m_f8CellM = m_theConfig.m_f8CellM;
    theParams.m_f8RansacTolM = m_theConfig.m_f8RansacTolM;
    theParams.m_vec3iBase = m_vec3iBase;
    const i4 i4Hardware = static_cast<i4>(std::thread::hardware_concurrency());
    theParams.m_i4ThreadCount = (i4Hardware > 0) ? i4Hardware : 1;
    theParams.m_pTrajectory = &m_theTrajectory;
    theParams.m_fnProgress = [&fnProgress](i4 i4Percent)
    {
        return fnProgress(80 + i4Percent * 17 / 100, "评估分层");
    };
    const std::chrono::steady_clock::time_point tpStart = std::chrono::steady_clock::now();
    CLayeringAnalyzer theAnalyzer;
    const i4 i4Ret = theAnalyzer.Evaluate(m_mapRows, theParams, theResult);
    m_mapRows.clear();
    if (LV_OK == i4Ret)
    {
        const f8 f8Seconds = std::chrono::duration<f8>(std::chrono::steady_clock::now() - tpStart).count();
        CLogger::Write("评估完成，耗时 " + STTextOp::Number(f8Seconds, 1) + " s");
    }
    return i4Ret;
}

void CPipeline::FillCheck(STAnalysisResult& theCheck) const
{
    // 数据标识：评估参数、单元键基准、GPS 周、各来源与 LAS 校验量、点数
    theCheck = STAnalysisResult();
    theCheck.m_f8CellM = m_theConfig.m_f8CellM;
    theCheck.m_f8RansacTolM = m_theConfig.m_f8RansacTolM;
    theCheck.m_i4SamplesPerCell = m_theConfig.m_i4SamplesPerCell;
    theCheck.m_f8CentralMeridianDeg = m_theConfig.m_f8CentralMeridianDeg;
    theCheck.m_f8FalseEastingM = m_theConfig.m_f8FalseEastingM;
    theCheck.m_vec3iBase = m_vec3iBase;
    theCheck.m_i4GpsWeek = m_theTrajectory.Week();
    theCheck.m_strPosPath = m_theConfig.m_strPosPath;
    theCheck.m_u8PosSize = m_theTrajectory.FileSize();
    theCheck.m_i8PosTime = m_theTrajectory.ModifyTime();
    theCheck.m_vecSources = m_theConfig.m_vecSources;
    theCheck.m_u8PointCount = m_u8TotalPoints;
    for (i4 i = 0; i < static_cast<i4>(m_vecHeaders.size()); ++i)
    {
        theCheck.m_vecLasIdentity.push_back(m_vecHeaders[static_cast<size_t>(i)].m_strFileIdentity);
        theCheck.m_vecLasSize.push_back(m_vecHeaders[static_cast<size_t>(i)].m_u8FileSize);
        theCheck.m_vecLasTime.push_back(m_vecHeaders[static_cast<size_t>(i)].m_i8ModifyTime);
    }
}

i4 CPipeline::QueryFeature(const STFeature& theFeature, STFeatureQuery& theQuery) const
{
    // 入口检查：工作区已打开
    theQuery = STFeatureQuery();
    if (!IsOpened())
    {
        return LV_ERR_NO_DATA;
    }

    const size_t u4SourceCount = m_vecIndexes.size();
    theQuery.m_i4Id = theFeature.m_i4Id;
    theQuery.m_vecCounts.assign(u4SourceCount, 0);
    theQuery.m_vecInlierCounts.assign(u4SourceCount, 0);
    const f8 f8Nan = std::numeric_limits<f8>::quiet_NaN();
    theQuery.m_vecExactBandPos.assign(u4SourceCount, f8Nan);
    theQuery.m_vecExactThick.assign(u4SourceCount, f8Nan);

    std::vector<std::vector<f8>> vecFacadeDists(u4SourceCount);
    std::vector<std::unordered_map<i4, std::vector<f8>>> vecRoadDists(u4SourceCount);
    {
        std::lock_guard<std::mutex> theGuard(m_theQueryMutex);
        for (const STFeatureSource& theSource : theFeature.m_vecSources)
        {
            if (theSource.m_u1Source >= u4SourceCount)
            {
                continue;
            }
            const size_t u4Src = static_cast<size_t>(theSource.m_u1Source);
            const i4 i4Ret = QueryFeatureSource(theFeature, theSource.m_u1Source, theQuery,
                vecFacadeDists[u4Src], vecRoadDists[u4Src]);
            if (LV_OK != i4Ret)
            {
                return i4Ret;
            }
        }
    }

    // 基于全分辨率内点计算精确点带位置、厚度与层间错位（不受 32 点抽样方差影响）
    static const i4 i4MinExactInliers = 6;
    if (ClassFacade == theFeature.m_emClass)
    {
        std::vector<i4> vecValidSrc;
        for (size_t u4Src = 0; u4Src < u4SourceCount; ++u4Src)
        {
            std::vector<f8>& vecDist = vecFacadeDists[u4Src];
            if (static_cast<i4>(vecDist.size()) < i4MinExactInliers)
            {
                continue;
            }
            std::sort(vecDist.begin(), vecDist.end());
            theQuery.m_vecExactBandPos[u4Src] = CLayeringAnalyzer::Quantile(vecDist, 0.5);
            theQuery.m_vecExactThick[u4Src] = (std::max<f8>)(0.0,
                CLayeringAnalyzer::Quantile(vecDist, 0.9) - CLayeringAnalyzer::Quantile(vecDist, 0.1));
            vecValidSrc.push_back(static_cast<i4>(u4Src));
        }
        for (size_t i = 0; i < vecValidSrc.size(); ++i)
        {
            for (size_t j = i + 1; j < vecValidSrc.size(); ++j)
            {
                const i4 i4A = vecValidSrc[i];
                const i4 i4B = vecValidSrc[j];
                const f8 f8Diff = theQuery.m_vecExactBandPos[static_cast<size_t>(i4B)]
                    - theQuery.m_vecExactBandPos[static_cast<size_t>(i4A)];
                if ((theQuery.m_theExactGap.m_i4SourceA < 0)
                    || (std::fabs(f8Diff) > theQuery.m_theExactGap.m_f8Gap))
                {
                    theQuery.m_theExactGap.m_f8Gap = std::fabs(f8Diff);
                    theQuery.m_theExactGap.m_f8Signed = f8Diff;
                    theQuery.m_theExactGap.m_i4SourceA = i4A;
                    theQuery.m_theExactGap.m_i4SourceB = i4B;
                }
            }
        }
    }
    else if (ClassRoad == theFeature.m_emClass)
    {
        std::vector<std::vector<f8>> vecSrcCellBand(u4SourceCount);
        std::vector<std::vector<f8>> vecSrcCellThick(u4SourceCount);
        for (const i4 i4CellIndex : theFeature.m_vecCells)
        {
            std::vector<std::pair<i4, f8>> vecCellBands;
            for (size_t u4Src = 0; u4Src < u4SourceCount; ++u4Src)
            {
                std::unordered_map<i4, std::vector<f8>>::iterator itDist = vecRoadDists[u4Src].find(i4CellIndex);
                if ((vecRoadDists[u4Src].end() == itDist)
                    || (static_cast<i4>(itDist->second.size()) < i4MinExactInliers))
                {
                    continue;
                }
                std::vector<f8>& vecDist = itDist->second;
                std::sort(vecDist.begin(), vecDist.end());
                const f8 f8Band = CLayeringAnalyzer::Quantile(vecDist, 0.5);
                const f8 f8Thick = (std::max<f8>)(0.0,
                    CLayeringAnalyzer::Quantile(vecDist, 0.9) - CLayeringAnalyzer::Quantile(vecDist, 0.1));
                vecSrcCellBand[u4Src].push_back(f8Band);
                vecSrcCellThick[u4Src].push_back(f8Thick);
                vecCellBands.push_back(std::make_pair(static_cast<i4>(u4Src), f8Band));
            }
            for (size_t i = 0; i < vecCellBands.size(); ++i)
            {
                for (size_t j = i + 1; j < vecCellBands.size(); ++j)
                {
                    const f8 f8Diff = vecCellBands[j].second - vecCellBands[i].second;
                    if ((theQuery.m_theExactGap.m_i4SourceA < 0)
                        || (std::fabs(f8Diff) > theQuery.m_theExactGap.m_f8Gap))
                    {
                        theQuery.m_theExactGap.m_f8Gap = std::fabs(f8Diff);
                        theQuery.m_theExactGap.m_f8Signed = f8Diff;
                        theQuery.m_theExactGap.m_i4SourceA = vecCellBands[i].first;
                        theQuery.m_theExactGap.m_i4SourceB = vecCellBands[j].first;
                    }
                }
            }
        }
        for (size_t u4Src = 0; u4Src < u4SourceCount; ++u4Src)
        {
            if (!vecSrcCellBand[u4Src].empty())
            {
                std::sort(vecSrcCellBand[u4Src].begin(), vecSrcCellBand[u4Src].end());
                std::sort(vecSrcCellThick[u4Src].begin(), vecSrcCellThick[u4Src].end());
                theQuery.m_vecExactBandPos[u4Src] = CLayeringAnalyzer::Quantile(vecSrcCellBand[u4Src], 0.5);
                theQuery.m_vecExactThick[u4Src] = CLayeringAnalyzer::Quantile(vecSrcCellThick[u4Src], 0.5);
            }
        }
    }
    theQuery.m_bHasExact = (theQuery.m_theExactGap.m_i4SourceA >= 0);
    return LV_OK;
}

i4 CPipeline::QueryFeatureSource(const STFeature& theFeature, u1 u1Source, STFeatureQuery& theQuery,
                                 std::vector<f8>& vecFacadeDist,
                                 std::unordered_map<i4, std::vector<f8>>& mapRoadDist) const
{
    // 该来源在各成员单元上的采集时刻范围，合并成若干时间段
    std::vector<STInterval> vecIntervals;
    CollectIntervals(theFeature, u1Source, vecIntervals);
    if (vecIntervals.empty())
    {
        return LV_OK;
    }

    // 目标单元表：包含所有成员单元，以及该来源在成员单元上做跨边界合并评估时借用的相邻单元
    std::unordered_map<CELLKEY, STTargetCell> mapTargets;
    mapTargets.reserve(theFeature.m_vecCells.size() * 2);
    for (const i4 i4CellIndex : theFeature.m_vecCells)
    {
        if ((i4CellIndex < 0) || (i4CellIndex >= static_cast<i4>(m_pResult->m_vecCells.size())))
        {
            continue;
        }
        const STCellResult& theCell = m_pResult->m_vecCells[static_cast<size_t>(i4CellIndex)];
        STTargetCell theTarget;
        theTarget.m_i4OwnerCellIndex = i4CellIndex;
        for (i4 j = theCell.m_i4FitBegin; j < theCell.m_i4FitBegin + theCell.m_i4FitCount; ++j)
        {
            const STSourceFit& theFit = m_pResult->m_vecFits[static_cast<size_t>(j)];
            if (theFit.m_u1Source == u1Source)
            {
                theTarget.m_bHasPlane = true;
                theTarget.m_vec3dNormal = theFit.m_vec3dNormal;
                theTarget.m_f8D = theFit.m_f8D;
                break;
            }
        }
        mapTargets[theCell.m_u64Key] = theTarget;
    }
    for (const i4 i4CellIndex : theFeature.m_vecCells)
    {
        if ((i4CellIndex < 0) || (i4CellIndex >= static_cast<i4>(m_pResult->m_vecCells.size())))
        {
            continue;
        }
        const STCellResult& theCell = m_pResult->m_vecCells[static_cast<size_t>(i4CellIndex)];
        for (i4 j = theCell.m_i4FitBegin; j < theCell.m_i4FitBegin + theCell.m_i4FitCount; ++j)
        {
            const STSourceFit& theFit = m_pResult->m_vecFits[static_cast<size_t>(j)];
            if ((theFit.m_u1Source != u1Source) || (0 == theFit.m_u1Merged))
            {
                continue;
            }
            const i4 i4Side = (1 == theFit.m_u1Merged) ? -1 : 1;
            const CELLKEY i8Neighbor = CLayeringAnalyzer::NeighborKey(theCell.m_u64Key,
                static_cast<i4>(theFit.m_u1MergedAxis), i4Side);
            if (i8Neighbor == theCell.m_u64Key)
            {
                break;
            }
            std::unordered_map<CELLKEY, STTargetCell>::iterator itExisting = mapTargets.find(i8Neighbor);
            if ((mapTargets.end() == itExisting) || !itExisting->second.m_bHasPlane)
            {
                STTargetCell theNeighborTarget;
                theNeighborTarget.m_bHasPlane = true;
                theNeighborTarget.m_vec3dNormal = theFit.m_vec3dNormal;
                theNeighborTarget.m_f8D = theFit.m_f8D;
                theNeighborTarget.m_i4OwnerCellIndex = i4CellIndex;
                mapTargets[i8Neighbor] = theNeighborTarget;
            }
            break;
        }
    }

    // 逐段时间窗取点
    STFeatureCollector theCollector;
    theCollector.m_pResult = m_pResult.get();
    theCollector.m_pFeature = &theFeature;
    theCollector.m_pTargets = &mapTargets;
    theCollector.m_vec3iBase = m_vec3iBase;
    theCollector.m_f8CellM = m_pResult->m_f8CellM;
    theCollector.m_f8TolM = m_pResult->m_f8RansacTolM;
    theCollector.m_u1Source = u1Source;
    theCollector.m_pQuery = &theQuery;
    theCollector.m_pvecFacadeDist = &vecFacadeDist;
    theCollector.m_pmapRoadCellDist = &mapRoadDist;
    const STSourceConfig& theSourceCfg = m_pResult->m_vecSources[static_cast<size_t>(u1Source)];
    CLasTimeIndex::PointFn fnPoint = [&theCollector, &theSourceCfg](const STLasPoint& thePoint)
    {
        if (theSourceCfg.MatchPoint(thePoint))
        {
            theCollector.Add(thePoint);
        }
    };
    for (const STInterval& theInterval : vecIntervals)
    {
        const i4 i4Ret = m_vecIndexes[static_cast<size_t>(u1Source)]->QueryWindow(
            theInterval.m_f8Begin, theInterval.m_f8End, fnPoint);
        if (LV_OK != i4Ret)
        {
            return i4Ret;
        }
    }
    return LV_OK;
}

void CPipeline::CollectIntervals(const STFeature& theFeature, u1 u1Source, std::vector<STInterval>& vecIntervals) const
{
    // 各成员单元上该来源的采集时刻范围（两端各放宽 0.5 s）
    vecIntervals.clear();
    for (const i4 i4CellIndex : theFeature.m_vecCells)
    {
        const STCellResult& theCell = m_pResult->m_vecCells[static_cast<size_t>(i4CellIndex)];
        for (i4 j = theCell.m_i4FitBegin; j < theCell.m_i4FitBegin + theCell.m_i4FitCount; ++j)
        {
            const STSourceFit& theFit = m_pResult->m_vecFits[static_cast<size_t>(j)];
            if (theFit.m_u1Source == u1Source)
            {
                STInterval theInterval;
                theInterval.m_f8Begin = theFit.m_f8TMin - f8TimePadS;
                theInterval.m_f8End = theFit.m_f8TMax + f8TimePadS;
                vecIntervals.push_back(theInterval);
            }
        }
    }

    // 按起点排序；间隔不超过 2 s 的相邻时间段合并
    std::sort(vecIntervals.begin(), vecIntervals.end(),
        [](const STInterval& theA, const STInterval& theB) { return theA.m_f8Begin < theB.m_f8Begin; });
    std::vector<STInterval> vecMerged;
    for (const STInterval& theInterval : vecIntervals)
    {
        if (!vecMerged.empty() && (theInterval.m_f8Begin <= vecMerged.back().m_f8End + f8IntervalGapS))
        {
            vecMerged.back().m_f8End = (std::max<f8>)(vecMerged.back().m_f8End, theInterval.m_f8End);
        }
        else
        {
            vecMerged.push_back(theInterval);
        }
    }
    vecIntervals.swap(vecMerged);
}

void CPipeline::STFeatureCollector::Add(const STLasPoint& thePoint)
{
    // 落在目标单元（成员单元或合并借用的相邻单元）内才保留
    const vec3d vec3dPoint(thePoint.m_f8X, thePoint.m_f8Y, thePoint.m_f8Z);
    i4 i4I = 0;
    i4 i4J = 0;
    i4 i4K = 0;
    if (!STCellKeyOp::IndexOf(vec3dPoint, m_vec3iBase, m_f8CellM, i4I, i4J, i4K))
    {
        return;
    }
    const CELLKEY i8Key = STCellKeyOp::Make(i4I, i4J, i4K);
    std::unordered_map<CELLKEY, STTargetCell>::const_iterator itTarget = m_pTargets->find(i8Key);
    if (m_pTargets->end() == itTarget)
    {
        return;
    }

    // 内点：到该来源在目标单元对应的拟合平面距离不超过内点距离
    const STTargetCell& theTarget = itTarget->second;
    u1 u1Inlier = 0;
    if (theTarget.m_bHasPlane)
    {
        const f8 f8Distance = theTarget.m_vec3dNormal.dot(vec3dPoint) + theTarget.m_f8D;
        u1Inlier = (std::fabs(f8Distance) <= m_f8TolM) ? 1 : 0;
    }
    m_pQuery->m_vecPoints.push_back(vec3dPoint);
    m_pQuery->m_vecSources.push_back(m_u1Source);
    m_pQuery->m_vecInliers.push_back(u1Inlier);
    ++m_pQuery->m_vecCounts[static_cast<size_t>(m_u1Source)];
    if (0 != u1Inlier)
    {
        ++m_pQuery->m_vecInlierCounts[static_cast<size_t>(m_u1Source)];
        if ((NULL != m_pFeature) && (ClassFacade == m_pFeature->m_emClass) && (NULL != m_pvecFacadeDist))
        {
            m_pvecFacadeDist->push_back(m_pFeature->m_vec3dNormal.dot(vec3dPoint - m_pFeature->m_vec3dCenter));
        }
        else if ((NULL != m_pFeature) && (ClassRoad == m_pFeature->m_emClass) && (NULL != m_pmapRoadCellDist)
            && (theTarget.m_i4OwnerCellIndex >= 0)
            && (theTarget.m_i4OwnerCellIndex < static_cast<i4>(m_pResult->m_vecCells.size())))
        {
            const STCellResult& theOwner = m_pResult->m_vecCells[static_cast<size_t>(theTarget.m_i4OwnerCellIndex)];
            (*m_pmapRoadCellDist)[theTarget.m_i4OwnerCellIndex].push_back(
                theOwner.m_vec3dNormal.dot(vec3dPoint - theOwner.m_vec3dCenter));
        }
    }
}

i4 CPipeline::ExportCsv(const std::string& strPath, const std::vector<STFeature>& vecFeatures,
                        const STAnalysisResult& theResult, const CPosTrajectory& theTrajectory, f8 f8GapM)
{
    // 入口检查：路径非空
    if (strPath.empty())
    {
        return LV_ERR_CONFIG;
    }
    std::ofstream outFile(pathcodec::ToPath(strPath), std::ios::binary | std::ios::trunc);
    if (!outFile.is_open())
    {
        return LV_ERR_IO;
    }

    // UTF-8 带 BOM；GPS 周写在表头的上一行注释里
    const u1 arrBom[3] = {0xEF, 0xBB, 0xBF};
    outFile.write(reinterpret_cast<const char*>(arrBom), sizeof(arrBom));
    WriteCsvLine(outFile, "# GPS 周 " + std::to_string(theResult.m_i4GpsWeek));

    // 表头：17 个固定列 + 每来源 13 列
    std::vector<std::string> vecFields;
    const char* arrFixed[17] = {"编号", "类别", "层间错位cm", "带符号错位cm", "最大单元错位cm", "最大厚度cm",
        "贴边个数", "来源对", "分组", "面积m2", "单元数", "E", "N", "H", "法向X", "法向Y", "法向Z"};
    for (i4 i = 0; i < 17; ++i)
    {
        vecFields.push_back(arrFixed[i]);
    }
    const char* arrPerSource[13] = {"标签", "样本数", "内点数", "点带位置cm", "厚度cm", "采集时刻最小值", "采集时刻中位数",
        "采集时刻最大值", "北京时间", "轨迹点序号", "传感器E", "传感器N", "传感器H"};
    for (const STSourceConfig& theSource : theResult.m_vecSources)
    {
        for (i4 i = 0; i < 13; ++i)
        {
            vecFields.push_back(theSource.m_strLabel + " " + arrPerSource[i]);
        }
    }
    WriteCsvLine(outFile, JoinCsv(vecFields));
    for (const STFeature& theFeature : vecFeatures)
    {
        WriteFeatureCsv(outFile, theFeature, theResult, theTrajectory);
    }
    if (f8GapM >= 0.0)
    {
        STDiagnosticSummary theSummary;
        CLayeringAnalyzer::BuildDiagnostics(theResult, f8GapM, theSummary);
        WriteDiagnosticsCsv(outFile, theSummary, theResult);
    }
    outFile.flush();
    return outFile ? LV_OK : LV_ERR_IO;
}

void CPipeline::WriteFeatureCsv(std::ofstream& outFile, const STFeature& theFeature,
                                const STAnalysisResult& theResult, const CPosTrajectory& theTrajectory)
{
    // 17 个固定列
    std::vector<std::string> vecFields;
    vecFields.push_back(std::to_string(theFeature.m_i4Id));
    vecFields.push_back((ClassRoad == theFeature.m_emClass) ? "路面" : "建筑立面");
    vecFields.push_back(STTextOp::Number(theFeature.m_theGap.m_f8Gap * 100.0, 2));
    const i4 i4SourceA = theFeature.m_theGap.m_i4SourceA;
    const i4 i4SourceB = theFeature.m_theGap.m_i4SourceB;
    const i4 i4SourceCount = static_cast<i4>(theResult.m_vecSources.size());
    const bool bHasPair = (i4SourceA >= 0) && (i4SourceA < i4SourceCount)
        && (i4SourceB >= 0) && (i4SourceB < i4SourceCount);
    vecFields.push_back(bHasPair ? SignedNumber(theFeature.m_theGap.m_f8Signed * 100.0, 2) : std::string());
    vecFields.push_back(STTextOp::Number(theFeature.m_f8MaxCellGap * 100.0, 2));
    vecFields.push_back(STTextOp::Number(theFeature.m_f8MaxThick * 100.0, 2));
    vecFields.push_back(std::to_string(theFeature.m_i4NearFaceCount));
    if (bHasPair)
    {
        vecFields.push_back(theResult.m_vecSources[static_cast<size_t>(i4SourceA)].m_strLabel + " / "
            + theResult.m_vecSources[static_cast<size_t>(i4SourceB)].m_strLabel);
        vecFields.push_back(CLayeringAnalyzer::PairGroupText(CLayeringAnalyzer::PairGroup(theResult.m_vecSources[static_cast<size_t>(i4SourceA)],
            theResult.m_vecSources[static_cast<size_t>(i4SourceB)])));
    }
    else
    {
        vecFields.push_back(std::string());
        vecFields.push_back(std::string());
    }
    vecFields.push_back(STTextOp::Number(theFeature.m_f8Area, 2));
    vecFields.push_back(std::to_string(theFeature.m_i4CellCount));
    vecFields.push_back(STTextOp::Number(theFeature.m_vec3dCenter.x(), 3));
    vecFields.push_back(STTextOp::Number(theFeature.m_vec3dCenter.y(), 3));
    vecFields.push_back(STTextOp::Number(theFeature.m_vec3dCenter.z(), 3));
    vecFields.push_back(STTextOp::Number(theFeature.m_vec3dNormal.x(), 4));
    vecFields.push_back(STTextOp::Number(theFeature.m_vec3dNormal.y(), 4));
    vecFields.push_back(STTextOp::Number(theFeature.m_vec3dNormal.z(), 4));

    // 各来源 13 列：顺序按工作区配置，该地物没有的来源留空
    for (i4 i = 0; i < static_cast<i4>(theResult.m_vecSources.size()); ++i)
    {
        const STFeatureSource* pSource = NULL;
        for (const STFeatureSource& theSource : theFeature.m_vecSources)
        {
            if (static_cast<i4>(theSource.m_u1Source) == i)
            {
                pSource = &theSource;
            }
        }
        if (NULL != pSource)
        {
            AppendSourceFields(vecFields, *pSource, theResult.m_i4GpsWeek, theTrajectory);
        }
        else
        {
            for (i4 j = 0; j < 13; ++j)
            {
                vecFields.push_back(std::string());
            }
        }
    }
    WriteCsvLine(outFile, JoinCsv(vecFields));
}

void CPipeline::AppendSourceFields(std::vector<std::string>& vecFields, const STFeatureSource& theSource,
                                   i4 i4GpsWeek, const CPosTrajectory& theTrajectory)
{
    // 一个来源的 13 列；北京时间取中位采集时刻
    std::string strBeijing;
    theTrajectory.ToBeijing(i4GpsWeek, theSource.m_f8TMed, strBeijing);
    vecFields.push_back(theSource.m_strLabel);
    vecFields.push_back(std::to_string(theSource.m_i4SampleCount));
    vecFields.push_back(std::to_string(theSource.m_i4InlierCount));
    vecFields.push_back(STTextOp::Number(theSource.m_f8BandPos * 100.0, 2));
    vecFields.push_back(STTextOp::Number(theSource.m_f8Thick * 100.0, 2));
    vecFields.push_back(STTextOp::Number(theSource.m_f8TMin, 3));
    vecFields.push_back(STTextOp::Number(theSource.m_f8TMed, 3));
    vecFields.push_back(STTextOp::Number(theSource.m_f8TMax, 3));
    vecFields.push_back(strBeijing);
    if (theSource.m_i4EpochIndex >= 0)
    {
        vecFields.push_back(std::to_string(theSource.m_i4EpochIndex));
        vecFields.push_back(STTextOp::Number(theSource.m_vec3dSensor.x(), 3));
        vecFields.push_back(STTextOp::Number(theSource.m_vec3dSensor.y(), 3));
        vecFields.push_back(STTextOp::Number(theSource.m_vec3dSensor.z(), 3));
    }
    else
    {
        vecFields.push_back(std::string());
        vecFields.push_back(std::string());
        vecFields.push_back(std::string());
        vecFields.push_back(std::string());
    }
}

void CPipeline::WriteCsvLine(std::ofstream& outFile, const std::string& strLine)
{
    outFile.write(strLine.data(), static_cast<std::streamsize>(strLine.size()));
    outFile.write("\r\n", 2);
}

std::string CPipeline::JoinCsv(const std::vector<std::string>& vecFields)
{
    std::string strLine;
    for (i4 i = 0; i < static_cast<i4>(vecFields.size()); ++i)
    {
        if (i > 0)
        {
            strLine += ',';
        }
        const std::string& strField = vecFields[static_cast<size_t>(i)];
        if (std::string::npos == strField.find_first_of(",\"\r\n"))
        {
            strLine += strField;
            continue;
        }

        // 含逗号、双引号或换行：用双引号括起，内部的双引号写两遍
        strLine += '"';
        for (const char chField : strField)
        {
            if ('"' == chField)
            {
                strLine += '"';
            }
            strLine += chField;
        }
        strLine += '"';
    }
    return strLine;
}

void CPipeline::LogSummary() const
{
    // 单元级与地物级的计数
    i4 i4Evaluable = 0;
    i4 i4Road = 0;
    i4 i4Facade = 0;
    for (const STCellResult& theCell : m_pResult->m_vecCells)
    {
        if (theCell.m_theGap.m_i4SourceA >= 0)
        {
            ++i4Evaluable;
        }
        if (ClassRoad == theCell.m_emClass)
        {
            ++i4Road;
        }
        else if (ClassFacade == theCell.m_emClass)
        {
            ++i4Facade;
        }
    }
    i4 i4RoadFeature = 0;
    for (const STFeature& theFeature : m_vecFeatures)
    {
        if (ClassRoad == theFeature.m_emClass)
        {
            ++i4RoadFeature;
        }
    }
    CLogger::Write("单元结果 " + std::to_string(m_pResult->m_vecCells.size()) + " 个，其中可计算层间错位的 "
        + std::to_string(i4Evaluable) + " 个；路面单元 " + std::to_string(i4Road) + " 个，立面单元 "
        + std::to_string(i4Facade) + " 个，立面片 " + std::to_string(m_pResult->m_vecPatches.size()) + " 个");
    CLogger::Write("层间错位阈值 " + STTextOp::Number(m_theConfig.m_f8GapM * 100.0, 1) + " cm、立面最小面积 "
        + STTextOp::Number(m_theConfig.m_f8FacadeMinAreaM2, 1) + " m2 下，地物 " + std::to_string(m_vecFeatures.size())
        + " 个（路面 " + std::to_string(i4RoadFeature) + "，建筑立面 "
        + std::to_string(m_vecFeatures.size() - static_cast<size_t>(i4RoadFeature)) + "）");
    STDiagnosticSummary theSummary;
    CLayeringAnalyzer::BuildDiagnostics(*m_pResult, m_theConfig.m_f8GapM, theSummary);
    std::vector<std::string> vecLines;
    FormatDiagnostics(theSummary, *m_pResult, vecLines);
    for (const std::string& strLine : vecLines)
    {
        CLogger::Write(strLine);
    }
}

std::string CPipeline::SignedNumber(f8 f8Value, i4 i4Digits)
{
    i4Digits = (i4Digits < 0) ? 0 : ((i4Digits > 6) ? 6 : i4Digits);
    if (!std::isfinite(f8Value))
    {
        return STTextOp::Number(0.0, i4Digits);
    }
    const f8 f8Half = 0.5 * std::pow(10.0, -i4Digits);
    if (std::fabs(f8Value) < f8Half)
    {
        return STTextOp::Number(0.0, i4Digits);
    }
    if (f8Value > 0.0)
    {
        return "+" + STTextOp::Number(f8Value, i4Digits);
    }
    return STTextOp::Number(f8Value, i4Digits);
}

void CPipeline::FormatDiagnostics(const STDiagnosticSummary& theSummary, const STAnalysisResult& theResult,
                                  std::vector<std::string>& vecLines)
{
    vecLines.clear();
    if (theSummary.m_vecGroups.empty() && theSummary.m_vecPairs.empty() && theSummary.m_vecSources.empty())
    {
        return;
    }
    vecLines.push_back("标定诊断汇总（层间错位阈值 " + STTextOp::Number(theSummary.m_f8GapM * 100.0, 1) + " cm）：");
    if (!theSummary.m_vecGroups.empty())
    {
        vecLines.push_back("[按分组] 分组 类别 样本数 超阈值(占比) P50错位cm P90错位cm 最大错位cm");
        for (const STGroupDiag& theItem : theSummary.m_vecGroups)
        {
            const f8 f8Pct = (theItem.m_i4PairCellCount > 0)
                ? (100.0 * static_cast<f8>(theItem.m_i4OverThresholdCount) / static_cast<f8>(theItem.m_i4PairCellCount))
                : 0.0;
            vecLines.push_back("  " + CLayeringAnalyzer::PairGroupText(theItem.m_emGroup) + " "
                + ((ClassRoad == theItem.m_emClass) ? "路面" : "建筑立面") + " "
                + std::to_string(theItem.m_i4PairCellCount) + " "
                + std::to_string(theItem.m_i4OverThresholdCount) + "(" + STTextOp::Number(f8Pct, 1) + "%) "
                + STTextOp::Number(theItem.m_f8P50Gap * 100.0, 2) + " "
                + STTextOp::Number(theItem.m_f8P90Gap * 100.0, 2) + " "
                + STTextOp::Number(theItem.m_f8MaxGap * 100.0, 2));
        }
    }
    if (!theSummary.m_vecPairs.empty())
    {
        vecLines.push_back("[按来源对] 来源对 分组 类别 单元数 超阈值(占比) P50错位cm P90错位cm 最大错位cm 符号中位cm");
        const i4 i4SourceCount = static_cast<i4>(theResult.m_vecSources.size());
        for (const STPairDiag& theItem : theSummary.m_vecPairs)
        {
            if ((theItem.m_i4SourceA < 0) || (theItem.m_i4SourceA >= i4SourceCount)
                || (theItem.m_i4SourceB < 0) || (theItem.m_i4SourceB >= i4SourceCount))
            {
                continue;
            }
            const std::string strPair = theResult.m_vecSources[static_cast<size_t>(theItem.m_i4SourceA)].m_strLabel
                + "/" + theResult.m_vecSources[static_cast<size_t>(theItem.m_i4SourceB)].m_strLabel;
            const f8 f8Pct = (theItem.m_i4CellCount > 0)
                ? (100.0 * static_cast<f8>(theItem.m_i4OverThresholdCount) / static_cast<f8>(theItem.m_i4CellCount))
                : 0.0;
            vecLines.push_back("  " + strPair + " "
                + CLayeringAnalyzer::PairGroupText(theItem.m_emGroup) + " "
                + ((ClassRoad == theItem.m_emClass) ? "路面" : "建筑立面") + " "
                + std::to_string(theItem.m_i4CellCount) + " "
                + std::to_string(theItem.m_i4OverThresholdCount) + "(" + STTextOp::Number(f8Pct, 1) + "%) "
                + STTextOp::Number(theItem.m_f8P50Gap * 100.0, 2) + " "
                + STTextOp::Number(theItem.m_f8P90Gap * 100.0, 2) + " "
                + STTextOp::Number(theItem.m_f8MaxGap * 100.0, 2) + " "
                + SignedNumber(theItem.m_f8SignedMedian * 100.0, 2));
        }
    }
    if (!theSummary.m_vecSources.empty())
    {
        vecLines.push_back("[按单来源厚度] 来源 类别 单元数 P50厚度cm P90厚度cm 最大厚度cm");
        const i4 i4SourceCount = static_cast<i4>(theResult.m_vecSources.size());
        for (const STSourceDiag& theItem : theSummary.m_vecSources)
        {
            if (static_cast<i4>(theItem.m_u1Source) >= i4SourceCount)
            {
                continue;
            }
            const std::string& strLabel = theResult.m_vecSources[static_cast<size_t>(theItem.m_u1Source)].m_strLabel;
            vecLines.push_back("  " + strLabel + " "
                + ((ClassRoad == theItem.m_emClass) ? "路面" : "建筑立面") + " "
                + std::to_string(theItem.m_i4CellCount) + " "
                + STTextOp::Number(theItem.m_f8P50Thick * 100.0, 2) + " "
                + STTextOp::Number(theItem.m_f8P90Thick * 100.0, 2) + " "
                + STTextOp::Number(theItem.m_f8MaxThick * 100.0, 2));
        }
    }
}

void CPipeline::WriteDiagnosticsCsv(std::ofstream& outFile, const STDiagnosticSummary& theSummary,
                                    const STAnalysisResult& theResult)
{
    if (theSummary.m_vecGroups.empty() && theSummary.m_vecPairs.empty() && theSummary.m_vecSources.empty())
    {
        return;
    }
    auto fnWriteCommentFields = [&outFile](const std::vector<std::string>& vecCols)
    {
        WriteCsvLine(outFile, "# " + JoinCsv(vecCols));
    };
    fnWriteCommentFields({"标定诊断汇总", "层间错位阈值cm=" + STTextOp::Number(theSummary.m_f8GapM * 100.0, 1)});
    if (!theSummary.m_vecGroups.empty())
    {
        fnWriteCommentFields({"[按分组]", "分组", "类别", "样本数", "超阈值个数", "超阈值占比%", "P50错位cm", "P90错位cm", "最大错位cm"});
        for (const STGroupDiag& theItem : theSummary.m_vecGroups)
        {
            const f8 f8Pct = (theItem.m_i4PairCellCount > 0)
                ? (100.0 * static_cast<f8>(theItem.m_i4OverThresholdCount) / static_cast<f8>(theItem.m_i4PairCellCount))
                : 0.0;
            fnWriteCommentFields({
                "[按分组]",
                CLayeringAnalyzer::PairGroupText(theItem.m_emGroup),
                (ClassRoad == theItem.m_emClass) ? "路面" : "建筑立面",
                std::to_string(theItem.m_i4PairCellCount),
                std::to_string(theItem.m_i4OverThresholdCount),
                STTextOp::Number(f8Pct, 1),
                STTextOp::Number(theItem.m_f8P50Gap * 100.0, 2),
                STTextOp::Number(theItem.m_f8P90Gap * 100.0, 2),
                STTextOp::Number(theItem.m_f8MaxGap * 100.0, 2),
            });
        }
    }
    if (!theSummary.m_vecPairs.empty())
    {
        fnWriteCommentFields({"[按来源对]", "来源对", "分组", "类别", "单元数", "超阈值个数", "超阈值占比%", "P50错位cm", "P90错位cm", "最大错位cm", "符号中位cm"});
        const i4 i4SourceCount = static_cast<i4>(theResult.m_vecSources.size());
        for (const STPairDiag& theItem : theSummary.m_vecPairs)
        {
            if ((theItem.m_i4SourceA < 0) || (theItem.m_i4SourceA >= i4SourceCount)
                || (theItem.m_i4SourceB < 0) || (theItem.m_i4SourceB >= i4SourceCount))
            {
                continue;
            }
            const f8 f8Pct = (theItem.m_i4CellCount > 0)
                ? (100.0 * static_cast<f8>(theItem.m_i4OverThresholdCount) / static_cast<f8>(theItem.m_i4CellCount))
                : 0.0;
            fnWriteCommentFields({
                "[按来源对]",
                theResult.m_vecSources[static_cast<size_t>(theItem.m_i4SourceA)].m_strLabel + " / "
                    + theResult.m_vecSources[static_cast<size_t>(theItem.m_i4SourceB)].m_strLabel,
                CLayeringAnalyzer::PairGroupText(theItem.m_emGroup),
                (ClassRoad == theItem.m_emClass) ? "路面" : "建筑立面",
                std::to_string(theItem.m_i4CellCount),
                std::to_string(theItem.m_i4OverThresholdCount),
                STTextOp::Number(f8Pct, 1),
                STTextOp::Number(theItem.m_f8P50Gap * 100.0, 2),
                STTextOp::Number(theItem.m_f8P90Gap * 100.0, 2),
                STTextOp::Number(theItem.m_f8MaxGap * 100.0, 2),
                SignedNumber(theItem.m_f8SignedMedian * 100.0, 2),
            });
        }
    }
    if (!theSummary.m_vecSources.empty())
    {
        fnWriteCommentFields({"[按单来源厚度]", "来源", "类别", "单元数", "P50厚度cm", "P90厚度cm", "最大厚度cm"});
        const i4 i4SourceCount = static_cast<i4>(theResult.m_vecSources.size());
        for (const STSourceDiag& theItem : theSummary.m_vecSources)
        {
            if (static_cast<i4>(theItem.m_u1Source) >= i4SourceCount)
            {
                continue;
            }
            fnWriteCommentFields({
                "[按单来源厚度]",
                theResult.m_vecSources[static_cast<size_t>(theItem.m_u1Source)].m_strLabel,
                (ClassRoad == theItem.m_emClass) ? "路面" : "建筑立面",
                std::to_string(theItem.m_i4CellCount),
                STTextOp::Number(theItem.m_f8P50Thick * 100.0, 2),
                STTextOp::Number(theItem.m_f8P90Thick * 100.0, 2),
                STTextOp::Number(theItem.m_f8MaxThick * 100.0, 2),
            });
        }
    }
}
