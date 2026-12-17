/*
* Copyright (c) 2026, 武汉际上导航科技有限公司
* All rights reserved.
*
* 文件名称：AnalysisCache.cpp
* 文件标识：见 AnalysisCache.h
* 摘    要：评估结果缓存的读写。
*
* 当前版本：1.0
* 作    者：wusha
* 完成日期：2026年11月27日
*/

#include "AnalysisCache.h"
#include <cmath>
#include <cstring>
#include <filesystem>
#include <utility>
#include "LayeringError.h"
#include "LayeringAnalyzer.h"
#include "PathCodec.h"

i4 CAnalysisCache::Save(const std::string& strPath, const STAnalysisResult& theResult)
{
    // 先写临时文件，全部写完再改名
    const std::filesystem::path pathCache = pathcodec::ToPath(strPath);
    std::filesystem::path pathTemp = pathCache;
    pathTemp += ".tmp";
    bool bOk = false;
    {
        CBinaryWriter theWriter(pathTemp);
        bOk = theWriter.IsOk() && WriteHeader(theWriter, theResult) && WriteCells(theWriter, theResult)
            && WritePatches(theWriter, theResult) && theWriter.Flush();
    }
    if (!bOk)
    {
        std::error_code theError;
        std::filesystem::remove(pathTemp, theError);
        return LV_ERR_IO;
    }
    return (0 == CAtomicFile::RenameTemp(pathTemp, pathCache)) ? LV_OK : LV_ERR_IO;
}

i4 CAnalysisCache::Load(const std::string& strPath, const STAnalysisResult& theCheck, STAnalysisResult& theResult)
{
    // 入口检查：缓存文件存在、文件标识正确
    theResult = STAnalysisResult();
    const std::filesystem::path pathCache = pathcodec::ToPath(strPath);
    std::error_code theError;
    if (!std::filesystem::is_regular_file(pathCache, theError))
    {
        return LV_ERR_CACHE;
    }
    CBinaryReader theReader(pathCache);
    if (!theReader.IsOk())
    {
        return LV_ERR_CACHE;
    }
    u1 arrFileMagic[8] = {};
    theReader.ReadBytes(arrFileMagic, sizeof(arrFileMagic));
    if (!theReader.IsOk() || (0 != std::memcmp(arrFileMagic, arrMagic, sizeof(arrMagic))))
    {
        return LV_ERR_CACHE;
    }

    // 数据标识与当前一致才可用（来源的完整信息取自当前配置）
    STAnalysisResult theLoaded;
    if (!ReadHeader(theReader, theLoaded) || !SameHeader(theLoaded, theCheck) || !ReadCells(theReader, theLoaded)
        || !ReadPatches(theReader, theLoaded))
    {
        return LV_ERR_CACHE;
    }
    theLoaded.m_vecSources = theCheck.m_vecSources;
    theLoaded.m_strPosPath = theCheck.m_strPosPath;
    theLoaded.m_u8PosSize = theCheck.m_u8PosSize;
    theLoaded.m_i8PosTime = theCheck.m_i8PosTime;
    theLoaded.m_vecLasSize = theCheck.m_vecLasSize;
    theLoaded.m_vecLasTime = theCheck.m_vecLasTime;
    theResult = std::move(theLoaded);
    return LV_OK;
}

bool CAnalysisCache::WriteHeader(CBinaryWriter& theWriter, const STAnalysisResult& theResult)
{
    // 评估参数、投影参数、单元键基准、GPS 周、点数
    theWriter.WriteBytes(arrMagic, sizeof(arrMagic));
    theWriter.WriteF8(theResult.m_f8CellM);
    theWriter.WriteF8(theResult.m_f8RansacTolM);
    theWriter.WriteI4(theResult.m_i4SamplesPerCell);
    theWriter.WriteF8(theResult.m_f8CentralMeridianDeg);
    theWriter.WriteF8(theResult.m_f8FalseEastingM);
    theWriter.WriteI4(theResult.m_vec3iBase.x());
    theWriter.WriteI4(theResult.m_vec3iBase.y());
    theWriter.WriteI4(theResult.m_vec3iBase.z());
    theWriter.WriteI4(theResult.m_i4GpsWeek);
    theWriter.WriteStr(theResult.m_strPosPath);
    theWriter.WriteU8(theResult.m_u8PosSize);
    theWriter.WriteI8(theResult.m_i8PosTime);
    theWriter.WriteU8(theResult.m_u8PointCount);

    if (theResult.m_vecLasIdentity.size() != theResult.m_vecSources.size())
    {
        return false;
    }
    theWriter.WriteU4(static_cast<u4>(theResult.m_vecSources.size()));
    for (i4 i = 0; i < static_cast<i4>(theResult.m_vecSources.size()); ++i)
    {
        const STSourceConfig& theSource = theResult.m_vecSources[static_cast<size_t>(i)];
        theWriter.WriteStr(theSource.m_strLabel);
        theWriter.WriteStr(theSource.m_strLasPath);
        theWriter.WriteStr(theResult.m_vecLasIdentity[static_cast<size_t>(i)]);
        theWriter.WriteU1(theSource.m_u1FilterField);
        theWriter.WriteI4(theSource.m_i4FilterValue);
        theWriter.WriteU8(theResult.m_vecLasSize[static_cast<size_t>(i)]);
        theWriter.WriteI8(theResult.m_vecLasTime[static_cast<size_t>(i)]);
    }
    return theWriter.IsOk();
}

bool CAnalysisCache::ReadHeader(CBinaryReader& theReader, STAnalysisResult& theResult)
{
    theResult = STAnalysisResult();

    // 字段顺序与 WriteHeader 一致（文件标识已由调用方读过）
    theResult.m_f8CellM = theReader.ReadF8();
    theResult.m_f8RansacTolM = theReader.ReadF8();
    theResult.m_i4SamplesPerCell = theReader.ReadI4();
    theResult.m_f8CentralMeridianDeg = theReader.ReadF8();
    theResult.m_f8FalseEastingM = theReader.ReadF8();
    theResult.m_vec3iBase.x() = theReader.ReadI4();
    theResult.m_vec3iBase.y() = theReader.ReadI4();
    theResult.m_vec3iBase.z() = theReader.ReadI4();
    theResult.m_i4GpsWeek = theReader.ReadI4();
    theReader.ReadStr(theResult.m_strPosPath);
    theResult.m_u8PosSize = theReader.ReadU8();
    theResult.m_i8PosTime = theReader.ReadI8();
    theResult.m_u8PointCount = theReader.ReadU8();
    const u4 u4SourceCount = theReader.ReadU4();
    if (!theReader.IsOk() || (0 == u4SourceCount) || (u4SourceCount > static_cast<u4>(i4MaxSources)))
    {
        return false;
    }
    for (u4 i = 0; i < u4SourceCount; ++i)
    {
        STSourceConfig theSource;
        theReader.ReadStr(theSource.m_strLabel);
        theReader.ReadStr(theSource.m_strLasPath);
        std::string identity;
        if (!theReader.ReadStr(identity) || identity.empty())
        {
            return false;
        }
        theResult.m_vecLasIdentity.push_back(identity);
        theSource.m_u1FilterField = theReader.ReadU1();
        theSource.m_i4FilterValue = theReader.ReadI4();
        if ((theSource.m_u1FilterField > SourceFilterUserData) || (theSource.m_i4FilterValue < 0))
        {
            return false;
        }
        theResult.m_vecSources.push_back(theSource);
        theResult.m_vecLasSize.push_back(theReader.ReadU8());
        theResult.m_vecLasTime.push_back(theReader.ReadI8());
    }
    return theReader.IsOk();
}

bool CAnalysisCache::SameHeader(const STAnalysisResult& theA, const STAnalysisResult& theB)
{
    // 评估参数与投影参数按容差比较；抽样数、基准、GPS 周、来源个数逐项相等
    if ((std::fabs(theA.m_f8CellM - theB.m_f8CellM) > f8Epsilon)
        || (std::fabs(theA.m_f8RansacTolM - theB.m_f8RansacTolM) > f8Epsilon)
        || (theA.m_i4SamplesPerCell != theB.m_i4SamplesPerCell)
        || (std::fabs(theA.m_f8CentralMeridianDeg - theB.m_f8CentralMeridianDeg) > f8Epsilon)
        || (std::fabs(theA.m_f8FalseEastingM - theB.m_f8FalseEastingM) > f8Epsilon))
    {
        return false;
    }
    if ((theA.m_vec3iBase.array() != theB.m_vec3iBase.array()).any())
    {
        return false;
    }
    if (theA.m_vecLasIdentity != theB.m_vecLasIdentity || (theA.m_i4GpsWeek != theB.m_i4GpsWeek)
        || (theA.m_strPosPath != theB.m_strPosPath)
        || (theA.m_u8PosSize != theB.m_u8PosSize)
        || (theA.m_i8PosTime != theB.m_i8PosTime)
        || (theA.m_vecSources.size() != theB.m_vecSources.size())
        || (theA.m_vecLasSize.size() != theB.m_vecLasSize.size())
        || (theA.m_vecLasTime.size() != theB.m_vecLasTime.size()))
    {
        return false;
    }

    // 各来源：标签、规范化 LAS 路径、字段过滤配置、LAS 的大小与修改时间
    for (i4 i = 0; i < static_cast<i4>(theA.m_vecSources.size()); ++i)
    {
        const size_t u4Index = static_cast<size_t>(i);
        if ((theA.m_vecSources[u4Index].m_strLabel != theB.m_vecSources[u4Index].m_strLabel)
            || (theA.m_vecSources[u4Index].m_strLasPath != theB.m_vecSources[u4Index].m_strLasPath)
            || (theA.m_vecSources[u4Index].m_u1FilterField != theB.m_vecSources[u4Index].m_u1FilterField)
            || (theA.m_vecSources[u4Index].m_i4FilterValue != theB.m_vecSources[u4Index].m_i4FilterValue)
            || (theA.m_vecLasSize[u4Index] != theB.m_vecLasSize[u4Index])
            || (theA.m_vecLasTime[u4Index] != theB.m_vecLasTime[u4Index]))
        {
            return false;
        }
    }
    return true;
}

bool CAnalysisCache::WriteCells(CBinaryWriter& theWriter, const STAnalysisResult& theResult)
{
    theWriter.WriteU4(static_cast<u4>(theResult.m_vecCells.size()));
    for (const STCellResult& theCell : theResult.m_vecCells)
    {
        theWriter.WriteI8(theCell.m_u64Key);
        theWriter.WriteF8(theCell.m_vec3dCenter.x());
        theWriter.WriteF8(theCell.m_vec3dCenter.y());
        theWriter.WriteF8(theCell.m_vec3dCenter.z());
        theWriter.WriteF8(theCell.m_vec3dNormal.x());
        theWriter.WriteF8(theCell.m_vec3dNormal.y());
        theWriter.WriteF8(theCell.m_vec3dNormal.z());
        theWriter.WriteI4(static_cast<i4>(theCell.m_emClass));
        theWriter.WriteI4(theCell.m_i4DominantSource);
        theWriter.WriteF8(theCell.m_f8GroundZ);
        theWriter.WriteF8(theCell.m_theGap.m_f8Gap);
        theWriter.WriteF8(theCell.m_theGap.m_f8Signed);
        theWriter.WriteI4(theCell.m_theGap.m_i4SourceA);
        theWriter.WriteI4(theCell.m_theGap.m_i4SourceB);
        theWriter.WriteU4(static_cast<u4>(theCell.m_i4FitCount));
        WriteFits(theWriter, theResult.m_vecFits, theCell.m_i4FitBegin, theCell.m_i4FitCount);
    }
    return theWriter.IsOk();
}

bool CAnalysisCache::WritePatches(CBinaryWriter& theWriter, const STAnalysisResult& theResult)
{
    theWriter.WriteU4(static_cast<u4>(theResult.m_vecPatches.size()));
    for (const STFacadePatch& thePatch : theResult.m_vecPatches)
    {
        theWriter.WriteU4(static_cast<u4>(thePatch.m_vecCells.size()));
        for (const i4 i4CellIndex : thePatch.m_vecCells)
        {
            theWriter.WriteI8(theResult.m_vecCells[static_cast<size_t>(i4CellIndex)].m_u64Key);
        }
        theWriter.WriteF8(thePatch.m_vec3dCenter.x());
        theWriter.WriteF8(thePatch.m_vec3dCenter.y());
        theWriter.WriteF8(thePatch.m_vec3dCenter.z());
        theWriter.WriteF8(thePatch.m_vec3dNormal.x());
        theWriter.WriteF8(thePatch.m_vec3dNormal.y());
        theWriter.WriteF8(thePatch.m_vec3dNormal.z());
        theWriter.WriteF8(thePatch.m_f8Area);
        theWriter.WriteF8(thePatch.m_theGap.m_f8Gap);
        theWriter.WriteF8(thePatch.m_theGap.m_f8Signed);
        theWriter.WriteI4(thePatch.m_theGap.m_i4SourceA);
        theWriter.WriteI4(thePatch.m_theGap.m_i4SourceB);
        theWriter.WriteF8(thePatch.m_f8MaxCellGap);
        const CELLKEY i8MaxKey = ((thePatch.m_i4MaxGapCellIndex >= 0)
            && (thePatch.m_i4MaxGapCellIndex < static_cast<i4>(theResult.m_vecCells.size())))
            ? theResult.m_vecCells[static_cast<size_t>(thePatch.m_i4MaxGapCellIndex)].m_u64Key
            : static_cast<CELLKEY>(-1);
        theWriter.WriteI8(i8MaxKey);
        theWriter.WriteU1(thePatch.m_u1NearFace);
        theWriter.WriteU4(static_cast<u4>(thePatch.m_i4FitCount));
        WriteFits(theWriter, theResult.m_vecFits, thePatch.m_i4FitBegin, thePatch.m_i4FitCount);
    }
    return theWriter.IsOk();
}

bool CAnalysisCache::ReadCells(CBinaryReader& theReader, STAnalysisResult& theResult)
{
    const u4 u4CellCount = theReader.ReadU4();
    if (!theReader.IsOk() || (0 == u4CellCount) || (u4CellCount > u4MaxCount))
    {
        return false;
    }
    theResult.m_vecCells.reserve(u4CellCount);
    for (u4 i = 0; i < u4CellCount; ++i)
    {
        STCellResult theCell;
        theCell.m_u64Key = theReader.ReadI8();
        theCell.m_vec3dCenter.x() = theReader.ReadF8();
        theCell.m_vec3dCenter.y() = theReader.ReadF8();
        theCell.m_vec3dCenter.z() = theReader.ReadF8();
        theCell.m_vec3dNormal.x() = theReader.ReadF8();
        theCell.m_vec3dNormal.y() = theReader.ReadF8();
        theCell.m_vec3dNormal.z() = theReader.ReadF8();
        theCell.m_emClass = static_cast<ENUM_CELL_CLASS>(theReader.ReadI4());
        theCell.m_i4DominantSource = theReader.ReadI4();
        theCell.m_f8GroundZ = theReader.ReadF8();
        theCell.m_theGap.m_f8Gap = theReader.ReadF8();
        theCell.m_theGap.m_f8Signed = theReader.ReadF8();
        theCell.m_theGap.m_i4SourceA = theReader.ReadI4();
        theCell.m_theGap.m_i4SourceB = theReader.ReadI4();
        theCell.m_i4FitBegin = static_cast<i4>(theResult.m_vecFits.size());
        theCell.m_i4FitCount = static_cast<i4>(theReader.ReadU4());
        if (!theReader.IsOk() || (theCell.m_i4FitCount < 0)
            || !ReadFits(theReader, theCell.m_i4FitCount, theResult.m_vecFits))
        {
            return false;
        }
        theResult.m_vecCells.push_back(theCell);
    }
    return true;
}

bool CAnalysisCache::ReadPatches(CBinaryReader& theReader, STAnalysisResult& theResult)
{
    const u4 u4PatchCount = theReader.ReadU4();
    if (!theReader.IsOk() || (u4PatchCount > u4MaxCount))
    {
        return false;
    }
    for (u4 i = 0; i < u4PatchCount; ++i)
    {
        // 成员单元键换算成单元序号（单元结果须已读入）
        STFacadePatch thePatch;
        const u4 u4MemberCount = theReader.ReadU4();
        if (!theReader.IsOk() || (0 == u4MemberCount) || (u4MemberCount > u4MaxCount))
        {
            return false;
        }
        for (u4 j = 0; j < u4MemberCount; ++j)
        {
            const i4 i4CellIndex = CLayeringAnalyzer::FindCell(theResult.m_vecCells, theReader.ReadI8());
            if (i4CellIndex < 0)
            {
                return false;
            }
            thePatch.m_vecCells.push_back(i4CellIndex);
        }
        if (!ReadPatchBody(theReader, theResult, thePatch))
        {
            return false;
        }
        theResult.m_vecPatches.push_back(std::move(thePatch));
    }
    return theReader.IsOk();
}

bool CAnalysisCache::ReadPatchBody(CBinaryReader& theReader, STAnalysisResult& theResult, STFacadePatch& thePatch)
{
    // 成员单元已读入；这里读片平面、面积、层间错位与片级拟合结果（顺序与 WritePatches 一致）
    thePatch.m_vec3dCenter.x() = theReader.ReadF8();
    thePatch.m_vec3dCenter.y() = theReader.ReadF8();
    thePatch.m_vec3dCenter.z() = theReader.ReadF8();
    thePatch.m_vec3dNormal.x() = theReader.ReadF8();
    thePatch.m_vec3dNormal.y() = theReader.ReadF8();
    thePatch.m_vec3dNormal.z() = theReader.ReadF8();
    thePatch.m_f8Area = theReader.ReadF8();
    thePatch.m_theGap.m_f8Gap = theReader.ReadF8();
    thePatch.m_theGap.m_f8Signed = theReader.ReadF8();
    thePatch.m_theGap.m_i4SourceA = theReader.ReadI4();
    thePatch.m_theGap.m_i4SourceB = theReader.ReadI4();
    thePatch.m_f8MaxCellGap = theReader.ReadF8();
    const CELLKEY i8MaxKey = theReader.ReadI8();
    thePatch.m_i4MaxGapCellIndex = (i8MaxKey >= 0) ? CLayeringAnalyzer::FindCell(theResult.m_vecCells, i8MaxKey) : -1;
    thePatch.m_u1NearFace = theReader.ReadU1();
    thePatch.m_i4FitBegin = static_cast<i4>(theResult.m_vecFits.size());
    thePatch.m_i4FitCount = static_cast<i4>(theReader.ReadU4());
    return theReader.IsOk() && (thePatch.m_i4FitCount >= 0)
        && ReadFits(theReader, thePatch.m_i4FitCount, theResult.m_vecFits);
}

void CAnalysisCache::WriteFits(CBinaryWriter& theWriter, const std::vector<STSourceFit>& vecFits, i4 i4Begin,
                               i4 i4Count)
{
    for (i4 i = i4Begin; i < i4Begin + i4Count; ++i)
    {
        const STSourceFit& theFit = vecFits[static_cast<size_t>(i)];
        theWriter.WriteU1(theFit.m_u1Source);
        theWriter.WriteI4(theFit.m_i4SampleCount);
        theWriter.WriteI4(theFit.m_i4InlierCount);
        theWriter.WriteF8(theFit.m_vec3dNormal.x());
        theWriter.WriteF8(theFit.m_vec3dNormal.y());
        theWriter.WriteF8(theFit.m_vec3dNormal.z());
        theWriter.WriteF8(theFit.m_f8D);
        theWriter.WriteF8(theFit.m_f8BandPos);
        theWriter.WriteF8(theFit.m_f8P10);
        theWriter.WriteF8(theFit.m_f8P90);
        theWriter.WriteF8(theFit.m_f8TMin);
        theWriter.WriteF8(theFit.m_f8TMed);
        theWriter.WriteF8(theFit.m_f8TMax);
        theWriter.WriteF8(theFit.m_vec3dCentroid.x());
        theWriter.WriteF8(theFit.m_vec3dCentroid.y());
        theWriter.WriteF8(theFit.m_vec3dCentroid.z());
        theWriter.WriteU1(theFit.m_u1NearFace);
        theWriter.WriteU1(theFit.m_u1Merged);
        theWriter.WriteU1(theFit.m_u1MergedAxis);
    }
}

bool CAnalysisCache::ReadFits(CBinaryReader& theReader, i4 i4Count, std::vector<STSourceFit>& vecFits)
{
    if (i4Count > static_cast<i4>(i4MaxSources))
    {
        return false;
    }
    for (i4 i = 0; i < i4Count; ++i)
    {
        STSourceFit theFit;
        theFit.m_u1Source = theReader.ReadU1();
        theFit.m_i4SampleCount = theReader.ReadI4();
        theFit.m_i4InlierCount = theReader.ReadI4();
        theFit.m_vec3dNormal.x() = theReader.ReadF8();
        theFit.m_vec3dNormal.y() = theReader.ReadF8();
        theFit.m_vec3dNormal.z() = theReader.ReadF8();
        theFit.m_f8D = theReader.ReadF8();
        theFit.m_f8BandPos = theReader.ReadF8();
        theFit.m_f8P10 = theReader.ReadF8();
        theFit.m_f8P90 = theReader.ReadF8();
        theFit.m_f8TMin = theReader.ReadF8();
        theFit.m_f8TMed = theReader.ReadF8();
        theFit.m_f8TMax = theReader.ReadF8();
        theFit.m_vec3dCentroid.x() = theReader.ReadF8();
        theFit.m_vec3dCentroid.y() = theReader.ReadF8();
        theFit.m_vec3dCentroid.z() = theReader.ReadF8();
        theFit.m_u1NearFace = theReader.ReadU1();
        theFit.m_u1Merged = theReader.ReadU1();
        theFit.m_u1MergedAxis = theReader.ReadU1();
        if (theFit.m_u1MergedAxis > 2)
        {
            return false;
        }
        vecFits.push_back(theFit);
    }
    return theReader.IsOk();
}
