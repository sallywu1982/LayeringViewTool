/*
* Copyright (c) 2026, 武汉际上导航科技有限公司
* All rights reserved.
*
* 文件名称：SelfTest.cpp
* 文件标识：见 SelfTest.h
* 摘    要：自检的实现。
*
* 当前版本：1.0
* 作    者：wusha
* 完成日期：2026年11月27日
*/

#include "SelfTest.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <random>
#include "BinaryIo.h"
#include "AnalysisCache.h"
#include "LayeringError.h"
#include "Logger.h"
#include "PathCodec.h"
#include "Pipeline.h"

i4 CSelfTest::Run(const std::string& strWorkDir)
{
    // 目录不存在则建
    std::error_code theError;
    const std::filesystem::path pathDir = pathcodec::ToPath(strWorkDir);
    std::filesystem::create_directories(pathDir, theError);
    CLogger::Write("自检目录：" + strWorkDir);

    i4 i4Failures = 0;
    i4Failures += (TestRansacNormal() < 0) ? 1 : 0;
    i4Failures += (TestRansacLayers() < 0) ? 1 : 0;
    i4Failures += (TestLasHeaders(strWorkDir) < 0) ? 1 : 0;
    i4Failures += (TestUnsupported(strWorkDir) < 0) ? 1 : 0;
    CLasTimeIndex theIndex;
    std::vector<STLasPoint> vecPoints;
    i4Failures += (TestWindowQuery(strWorkDir, theIndex, vecPoints) < 0) ? 1 : 0;
    i4Failures += (TestIndexCache(strWorkDir, theIndex) < 0) ? 1 : 0;
    CPosTrajectory theTrajectory;
    i4Failures += (TestFindEpoch(strWorkDir, theTrajectory) < 0) ? 1 : 0;
    i4Failures += (TestWeekRollover(strWorkDir) < 0) ? 1 : 0;
    i4Failures += (TestEvaluate(theTrajectory) < 0) ? 1 : 0;
    i4Failures += (TestBeijing() < 0) ? 1 : 0;
    i4Failures += (TestBoundaryMergeAndExactQuery(strWorkDir, theTrajectory) < 0) ? 1 : 0;
    i4Failures += (TestZeroGapAndSingleSource(theTrajectory) < 0) ? 1 : 0;
    i4Failures += (TestAnalysisCacheInvalidation(strWorkDir) < 0) ? 1 : 0;
    i4Failures += (TestDiagnosticsAndUnifiedPatch(theTrajectory) < 0) ? 1 : 0;
    i4Failures += (TestProjectionAndSingleLasSplit(strWorkDir) < 0) ? 1 : 0;
    if (i4Failures > 0)
    {
        CLogger::Write("自检未通过：失败 " + std::to_string(i4Failures) + " 项");
    }
    else
    {
        CLogger::Write("自检全部通过");
    }
    return i4Failures;
}

i4 CSelfTest::TestRansacNormal()
{
    // 平面 z = 0 上的 800 个点：480 个真内点，320 个离面 0.2～1 m 的外点，打乱顺序
    std::mt19937_64 theRng(20261126);
    std::uniform_real_distribution<f8> theUnit(0.0, 1.0);
    std::vector<vec3d> vecPoints;
    for (i4 i = 0; i < 800; ++i)
    {
        f8 f8Z = 0.0;
        if (i >= 480)
        {
            f8Z = 0.2 + 0.8 * theUnit(theRng);
        }
        vecPoints.push_back(vec3d(theUnit(theRng) - 0.5, theUnit(theRng) - 0.5, f8Z));
    }
    std::shuffle(vecPoints.begin(), vecPoints.end(), theRng);
    STRansacResult theResult;
    if (LV_OK != CRansacPlane::FitPlane(vecPoints, 0.02, CRansacPlane::i4DefaultIterations, 12345, theResult))
    {
        Report("ST-1", -1, "RANSAC 没有得到平面");
        return -1;
    }

    // 法向与真值 (0,0,1) 的夹角 < 0.1°；内点全为真内点
    const f8 f8AngleDeg = std::acos((std::min<f8>)(1.0, theResult.m_vec3dNormal.z())) * 180.0 / 3.141592653589793;
    bool bAllTrue = true;
    for (i4 i = 0; i < 800; ++i)
    {
        if ((0 != theResult.m_vecU1Inlier[static_cast<size_t>(i)]) && (std::fabs(vecPoints[static_cast<size_t>(i)].z()) > 1.0e-6))
        {
            bAllTrue = false;
        }
    }
    const std::string strDetail = "法向夹角 " + STTextOp::Number(f8AngleDeg, 6) + "°，内点 "
        + std::to_string(theResult.m_i4InlierCount) + " 个（应为 480）";
    if ((f8AngleDeg >= 0.1) || !bAllTrue || (480 != theResult.m_i4InlierCount))
    {
        Report("ST-1", -1, strDetail + "，内点含假点或个数不对");
        return -1;
    }
    Report("ST-1", 0, strDetail + "，全为真内点");
    return 0;
}

i4 CSelfTest::TestRansacLayers()
{
    // 两层各 16 个点、相距 10 cm，加噪声 1 cm；只对 z = 0.1 的那一层做 RANSAC
    std::mt19937_64 theRng(20261127);
    std::uniform_real_distribution<f8> theUnit(0.0, 1.0);
    std::normal_distribution<f8> theNoise(0.0, 0.01);
    std::vector<vec3d> vecLayer;
    for (i4 i = 0; i < 16; ++i)
    {
        vecLayer.push_back(vec3d(theUnit(theRng) - 0.5, theUnit(theRng) - 0.5, 0.1 + theNoise(theRng)));
    }
    STRansacResult theResult;
    if (LV_OK != CRansacPlane::FitPlane(vecLayer, 0.05, CRansacPlane::i4DefaultIterations, 7, theResult))
    {
        Report("ST-2", -1, "RANSAC 没有得到平面");
        return -1;
    }
    const std::string strDetail = "单层 16 个点的内点 " + std::to_string(theResult.m_i4InlierCount) + " 个";
    if (theResult.m_i4InlierCount < 14)
    {
        Report("ST-2", -1, strDetail + "，少于 14");
        return -1;
    }
    Report("ST-2", 0, strDetail + "（应 ≥ 14）");
    return 0;
}

i4 CSelfTest::MinRecordLength(u1 u1Format)
{
    const i4 arrLength[11] = {20, 28, 26, 34, 57, 63, 30, 36, 38, 59, 67};
    return (u1Format < 11) ? arrLength[u1Format] : 0;
}

void CSelfTest::PutU2(std::vector<u1>& vecBuffer, size_t u4Offset, u2 u2Value)
{
    std::memcpy(&vecBuffer[u4Offset], &u2Value, 2);
}

void CSelfTest::PutU4(std::vector<u1>& vecBuffer, size_t u4Offset, u4 u4Value)
{
    std::memcpy(&vecBuffer[u4Offset], &u4Value, 4);
}

void CSelfTest::PutU8(std::vector<u1>& vecBuffer, size_t u4Offset, u8 u8Value)
{
    std::memcpy(&vecBuffer[u4Offset], &u8Value, 8);
}

void CSelfTest::PutF8(std::vector<u1>& vecBuffer, size_t u4Offset, f8 f8Value)
{
    std::memcpy(&vecBuffer[u4Offset], &f8Value, 8);
}

i4 CSelfTest::WriteLas(const std::string& strPath, u1 u1Minor, u1 u1Format, const std::vector<STLasPoint>& vecPoints,
                       u2 u2GlobalEncoding, bool bLegacyCount, bool bLaszipVlr)
{
    // 入口检查：点格式合法
    const i4 i4RecordLength = MinRecordLength(u1Format);
    if (i4RecordLength <= 0)
    {
        return -1;
    }

    // 文件头长度：1.2、1.3 为 227，1.4 为 375，其余按 1.5 的 393 写（1.6 只用于检验“不支持”）
    const u2 u2HeaderSize = (u1Minor <= 3) ? 227 : ((4 == u1Minor) ? 375 : 393);
    const u4 u4Offset = static_cast<u4>(u2HeaderSize) + (bLaszipVlr ? 54 : 0);
    std::vector<u1> vecFile(static_cast<size_t>(u4Offset) + vecPoints.size() * static_cast<size_t>(i4RecordLength), 0);
    std::memcpy(&vecFile[0], "LASF", 4);
    vecFile[24] = 1;
    vecFile[25] = u1Minor;
    PutU2(vecFile, 6, u2GlobalEncoding);
    PutU2(vecFile, 94, u2HeaderSize);
    PutU4(vecFile, 96, u4Offset);
    PutU4(vecFile, 100, bLaszipVlr ? 1 : 0);
    vecFile[104] = u1Format;
    PutU2(vecFile, 105, static_cast<u2>(i4RecordLength));

    // 点数：旧版（或指定兼容模式）写 32 位旧字段；1.4、1.5 写 64 位字段（偏移 247）
    const u8 u8Count = vecPoints.size();
    PutU4(vecFile, 107, (bLegacyCount || (u1Minor <= 3)) ? static_cast<u4>(u8Count) : 0);
    if (u1Minor >= 4)
    {
        PutU8(vecFile, 247, bLegacyCount ? 0 : u8Count);
        PutU8(vecFile, 255, u8Count);
    }
    const f8 f8OffsetX = vecPoints.empty() ? 0.0 : std::floor(vecPoints.front().m_f8X);
    const f8 f8OffsetY = vecPoints.empty() ? 0.0 : std::floor(vecPoints.front().m_f8Y);
    const f8 f8OffsetZ = vecPoints.empty() ? 0.0 : std::floor(vecPoints.front().m_f8Z);
    PutF8(vecFile, 131, 0.001);
    PutF8(vecFile, 139, 0.001);
    PutF8(vecFile, 147, 0.001);
    PutF8(vecFile, 155, f8OffsetX);
    PutF8(vecFile, 163, f8OffsetY);
    PutF8(vecFile, 171, f8OffsetZ);

    // laszip 的变长记录：用户 ID 在记录头内偏移 2 处
    if (bLaszipVlr)
    {
        std::memcpy(&vecFile[static_cast<size_t>(u2HeaderSize) + 2], "laszip encoded", 14);
    }

    // 点记录：X、Y、Z 为 32 位整数（比例 0.001，减去文件头偏移），GPS 时间在偏移 20（点格式 ≤ 5）或 22
    const size_t u4TimeOffset = (u1Format <= 5) ? 20 : 22;
    for (i4 i = 0; i < static_cast<i4>(vecPoints.size()); ++i)
    {
        const STLasPoint& thePoint = vecPoints[static_cast<size_t>(i)];
        u1* pRecord = &vecFile[static_cast<size_t>(u4Offset) + static_cast<size_t>(i) * static_cast<size_t>(i4RecordLength)];
        const i4 i4X = static_cast<i4>(std::lround((thePoint.m_f8X - f8OffsetX) / 0.001));
        const i4 i4Y = static_cast<i4>(std::lround((thePoint.m_f8Y - f8OffsetY) / 0.001));
        const i4 i4Z = static_cast<i4>(std::lround((thePoint.m_f8Z - f8OffsetZ) / 0.001));
        std::memcpy(pRecord, &i4X, 4);
        std::memcpy(pRecord + 4, &i4Y, 4);
        std::memcpy(pRecord + 8, &i4Z, 4);
        pRecord[17] = thePoint.m_u1UserData;
        const size_t u4PsidOffset = (u1Format <= 5) ? 18 : 20;
        std::memcpy(pRecord + u4PsidOffset, &thePoint.m_u2PointSourceId, 2);
        // 点格式 0、2 没有 GPS 时间字段，不写
        if ((0 != u1Format) && (2 != u1Format))
        {
            std::memcpy(pRecord + u4TimeOffset, &thePoint.m_f8GpsTime, 8);
        }
    }
    CBinaryWriter theWriter(pathcodec::ToPath(strPath));
    if (!theWriter.IsOk())
    {
        return LV_ERR_IO;
    }
    theWriter.WriteBytes(vecFile.data(), vecFile.size());
    return theWriter.Flush() ? LV_OK : LV_ERR_IO;
}

i4 CSelfTest::WritePos(const std::string& strPath, const std::vector<STEpoch>& vecEpochs, i4 i4WeekMode)
{
    std::string strText;
    for (i4 i = 0; i < static_cast<i4>(vecEpochs.size()); ++i)
    {
        // 后一半换周（ST-8）
        const i4 i4Week = ((1 == i4WeekMode) && (i >= static_cast<i4>(vecEpochs.size()) / 2)) ? 2446 : 2445;
        const STEpoch& theEpoch = vecEpochs[static_cast<size_t>(i)];
        char arrLine[160] = {};
        std::snprintf(arrLine, sizeof(arrLine), "%d %.3f %.4f %.4f %.4f 0 0 0 0 0 0\n", i4Week,
            theEpoch.m_f8GpsSecond, theEpoch.m_f8E, theEpoch.m_f8N, theEpoch.m_f8H);
        strText += arrLine;
    }
    CBinaryWriter theWriter(pathcodec::ToPath(strPath));
    if (!theWriter.IsOk())
    {
        return LV_ERR_IO;
    }
    theWriter.WriteBytes(strText.data(), strText.size());
    return theWriter.Flush() ? LV_OK : LV_ERR_IO;
}

void CSelfTest::MakePos(std::vector<STEpoch>& vecEpochs)
{
    // 200 Hz、60 s，周内秒从 100 起；第 20 秒与第 40 秒只有 199 个历元
    vecEpochs.clear();
    i4 i4Index = 0;
    for (i4 i = 0; i < 60; ++i)
    {
        const i4 i4PerSecond = ((20 == i) || (40 == i)) ? 199 : 200;
        for (i4 j = 0; j < i4PerSecond; ++j)
        {
            STEpoch theEpoch;
            theEpoch.m_f8GpsSecond = 100.0 + static_cast<f8>(i) + 0.005 * static_cast<f8>(j);
            theEpoch.m_f8E = -2255900.0 + 0.3 * static_cast<f8>(i4Index);
            theEpoch.m_f8N = 5019600.0 + 0.1 * static_cast<f8>(i4Index);
            theEpoch.m_f8H = 3217000.0;
            vecEpochs.push_back(theEpoch);
            ++i4Index;
        }
    }
}

void CSelfTest::Report(const char* pName, i4 i4Code, const std::string& strDetail)
{
    CLogger::Write(std::string((i4Code < 0) ? "[失败] " : "[通过] ") + pName + "：" + strDetail);
}

i4 CSelfTest::TestLasHeaders(const std::string& strWorkDir)
{
    // 各版本与点格式的组合；1.4 的点格式 3 另写一份用 64 位点数字段的文件
    const u1 arrMinor[21] = {2, 2, 2, 2, 3, 3, 3, 3, 4, 4, 4, 4, 4, 4, 4, 4, 5, 5, 5, 5, 5};
    const u1 arrFormat[21] = {1, 3, 4, 5, 1, 3, 4, 5, 1, 3, 6, 7, 8, 9, 10, 3, 6, 7, 8, 9, 10};
    const bool arrLegacy[21] = {true, true, true, true, true, true, true, true, true, true, true, true, true, true,
        true, false, false, false, false, false, false};
    i4 i4Bad = 0;
    for (i4 i = 0; i < 21; ++i)
    {
        std::vector<STLasPoint> vecPoints;
        for (i4 j = 0; j < 300; ++j)
        {
            STLasPoint thePoint;
            RampPoint(j, thePoint);
            vecPoints.push_back(thePoint);
        }
        char arrName[64] = {};
        std::snprintf(arrName, sizeof(arrName), "st3_v1_%d_fmt%d%s.las", arrMinor[i], arrFormat[i],
            arrLegacy[i] ? "_legacy" : "");
        const std::string strPath = (std::filesystem::path(pathcodec::ToPath(strWorkDir)) / arrName).u8string();
        if ((LV_OK != WriteLas(strPath, arrMinor[i], arrFormat[i], vecPoints, 0, arrLegacy[i], false))
            || (LV_OK != CheckOneLas(strPath, arrMinor[i], arrFormat[i])))
        {
            CLogger::Write(std::string("  不符：") + arrName);
            ++i4Bad;
        }
    }
    if (i4Bad > 0)
    {
        Report("ST-3", -1, std::to_string(i4Bad) + " / 21 个文件的文件头或读回的点不对");
        return -1;
    }
    Report("ST-3", 0, "1.2、1.3 点格式 1/3/4/5，1.4 点格式 1/3/6/7/8/9/10，1.5 点格式 6～10 共 21 个文件全部正确");
    return 0;
}

i4 CSelfTest::TestUnsupported(const std::string& strWorkDir)
{
    std::vector<STLasPoint> vecPoints;
    for (i4 i = 0; i < 5; ++i)
    {
        STLasPoint thePoint;
        RampPoint(i, thePoint);
        vecPoints.push_back(thePoint);
    }

    // 逐项：写文件、解析，核对返回的错误码
    i4 i4Bad = 0;
    auto fnCheck = [&i4Bad, &strWorkDir, &vecPoints](const char* pName, u1 u1Minor, u1 u1Format, u2 u2Encoding,
                                                     bool bVlr, bool bLazExt, i4 i4Expected) -> void
    {
        std::string strPath = (std::filesystem::path(pathcodec::ToPath(strWorkDir)) / pName).u8string()
            + (bLazExt ? ".laz" : ".las");
        if (LV_OK != WriteLas(strPath, u1Minor, u1Format, vecPoints, u2Encoding, true, bVlr))
        {
            ++i4Bad;
            return;
        }
        STLasHeader theHead;
        const i4 i4Ret = CLasTimeIndex::ParseHeader(strPath, theHead);
        if (i4Ret != i4Expected)
        {
            CLogger::Write(std::string("  ") + pName + "：期望错误码 " + std::to_string(i4Expected) + "，实际 "
                + std::to_string(i4Ret));
            ++i4Bad;
        }
    };
    fnCheck("st4_fmt0", 2, 0, 0, false, false, LV_ERR_NO_GPS_TIME);
    fnCheck("st4_fmt2", 2, 2, 0, false, false, LV_ERR_NO_GPS_TIME);
    fnCheck("st4_v10", 0, 1, 0, false, false, LV_ERR_VERSION);
    fnCheck("st4_v16", 6, 6, 0, false, false, LV_ERR_VERSION);
    fnCheck("st4_weektime", 2, 3, 0x0001, false, false, LV_ERR_TIME_TYPE);
    fnCheck("st4_timeoffset", 5, 6, 0x0040, false, false, LV_ERR_TIME_OFFSET);
    fnCheck("st4_laz_ext", 2, 3, 0, false, true, LV_ERR_LAZ);
    fnCheck("st4_laz_vlr", 2, 3, 0, true, false, LV_ERR_LAZ);

    // 不是 LAS 的文件
    const std::string strTextPath = (std::filesystem::path(pathcodec::ToPath(strWorkDir)) / "st4_notlas.las").u8string();
    CBinaryWriter theWriter(pathcodec::ToPath(strTextPath));
    theWriter.WriteBytes("this is not a las file", 22);
    STLasHeader theHead;
    if (LV_ERR_NOT_LAS != CLasTimeIndex::ParseHeader(strTextPath, theHead))
    {
        CLogger::Write("  st4_notlas：应返回“不是 LAS 文件”");
        ++i4Bad;
    }
    if (i4Bad > 0)
    {
        Report("ST-4", -1, std::to_string(i4Bad) + " 项的错误码不对");
        return -1;
    }
    Report("ST-4", 0, "点格式 0/2、版本 1.0/1.6、非 GPS 周内秒、时间偏移、LAZ、非 LAS 文件共 9 项均返回对应错误码");
    return 0;
}

i4 CSelfTest::TestWindowQuery(const std::string& strWorkDir, CLasTimeIndex& theIndex, std::vector<STLasPoint>& vecPoints)
{
    // 生成并写出乱序文件，扫描一次（同时写出时间索引缓存，供 ST-6 用）
    MakeDisorderedPoints(vecPoints);
    const std::filesystem::path pathDir = pathcodec::ToPath(strWorkDir);
    const std::string strPath = (pathDir / "st5_disorder.las").u8string();
    const std::string strCache = (pathDir / "st6_index.lti").u8string();
    i4 i4Ret = WriteLas(strPath, 2, 3, vecPoints, 0, true, false);
    STLasHeader theHead;
    if ((LV_OK == i4Ret) && (LV_OK == CLasTimeIndex::ParseHeader(strPath, theHead)))
    {
        i4Ret = theIndex.Scan(theHead, strCache, CLasTimeIndex::PointFn(), CLasTimeIndex::ProgressFn());
    }
    else
    {
        i4Ret = LV_ERR_IO;
    }
    if (LV_OK != i4Ret)
    {
        Report("ST-5", -1, "扫描失败，错误码 " + std::to_string(i4Ret));
        return -1;
    }

    // 时间窗：段内、段边界附近、首尾、单个时刻、跨多段
    const f8 arrBegin[7] = {50.000, 74.990, 0.000, 149.990, 112.500, 10.0, 37.499};
    const f8 arrEnd[7] = {50.010, 75.010, 0.005, 150.0, 112.500, 140.0, 37.511};
    i4 i4Bad = 0;
    for (i4 i = 0; i < 7; ++i)
    {
        if (0 != CompareWithBruteForce(theIndex, vecPoints, arrBegin[i], arrEnd[i]))
        {
            CLogger::Write("  时间窗 [" + STTextOp::Number(arrBegin[i], 3) + ", " + STTextOp::Number(arrEnd[i], 3) + "] 不一致");
            ++i4Bad;
        }
    }
    if (i4Bad > 0)
    {
        Report("ST-5", -1, std::to_string(i4Bad) + " / 7 个时间窗的查询结果与逐条扫描不一致");
        return -1;
    }
    Report("ST-5", 0, "15 万个点、4 段从新到旧、段内每 100 个点倒序；7 个时间窗的查询结果与逐条扫描完全一致，"
        + std::to_string(theIndex.Blocks().size()) + " 个记录块");
    return 0;
}

i4 CSelfTest::TestIndexCache(const std::string& strWorkDir, const CLasTimeIndex& theIndex)
{
    const std::filesystem::path pathDir = pathcodec::ToPath(strWorkDir);
    const std::filesystem::path pathLas = pathDir / "st5_disorder.las";
    const std::string strCache = (pathDir / "st6_index.lti").u8string();

    // 重新载入：各块的首记录序号、记录数、最小/最大时间逐块一致
    CLasTimeIndex theLoaded;
    if (LV_OK != theLoaded.LoadCache(pathLas.u8string(), strCache))
    {
        Report("ST-6", -1, "缓存无法载入");
        return -1;
    }
    bool bSame = theLoaded.Blocks().size() == theIndex.Blocks().size();
    for (i4 i = 0; bSame && (i < static_cast<i4>(theIndex.Blocks().size())); ++i)
    {
        const STLasBlock& theBlockA = theIndex.Blocks()[static_cast<size_t>(i)];
        const STLasBlock& theBlockB = theLoaded.Blocks()[static_cast<size_t>(i)];
        bSame = (theBlockA.m_u8FirstRecord == theBlockB.m_u8FirstRecord) && (theBlockA.m_u4RecordCount == theBlockB.m_u4RecordCount)
            && (theBlockA.m_f8MinTime == theBlockB.m_f8MinTime) && (theBlockA.m_f8MaxTime == theBlockB.m_f8MaxTime);
    }

    const auto originalTime = std::filesystem::last_write_time(pathLas);
    {
        std::fstream data(pathLas, std::ios::in | std::ios::out | std::ios::binary);
        data.seekp(static_cast<std::streamoff>(theIndex.Header().m_u4OffsetToPointData));
        data.put('X');
        if (!data) return -1;
    }
    std::filesystem::last_write_time(pathLas, originalTime);
    const bool staleIdentity = LV_ERR_CACHE == theLoaded.LoadCache(pathLas.u8string(), strCache);

    // 改动 LAS 的修改时间（大小不变）：缓存判为无效
    std::error_code theError;
    std::filesystem::last_write_time(pathLas, std::filesystem::file_time_type::clock::now() + std::chrono::hours(1), theError);
    const bool bStaleTime = (LV_ERR_CACHE == theLoaded.LoadCache(pathLas.u8string(), strCache));

    // 追加一个字节（大小改变）：缓存判为无效
    {
        std::ofstream outFile(pathLas, std::ios::binary | std::ios::app);
        outFile.write("x", 1);
    }
    const bool bStaleSize = (LV_ERR_CACHE == theLoaded.LoadCache(pathLas.u8string(), strCache));
    if (!bSame || !staleIdentity || !bStaleTime || !bStaleSize)
    {
        Report("ST-6", -1, "逐块一致：" + std::string(bSame ? "是" : "否") + "；改动时间后无效："
            + std::string(bStaleTime ? "是" : "否") + "；改动大小后无效：" + std::string(bStaleSize ? "是" : "否"));
        return -1;
    }
    Report("ST-6", 0, "重新载入后 " + std::to_string(theLoaded.Blocks().size()) + " 个记录块逐块一致；改动 LAS 后缓存判为无效");
    return 0;
}

i4 CSelfTest::TestFindEpoch(const std::string& strWorkDir, CPosTrajectory& theTrajectory)
{
    std::vector<STEpoch> vecEpochs;
    MakePos(vecEpochs);
    const std::string strPath = (std::filesystem::path(pathcodec::ToPath(strWorkDir)) / "st7_pos.txt").u8string();
    i4 i4Ret = WritePos(strPath, vecEpochs, 0);
    if (LV_OK == i4Ret)
    {
        i4Ret = theTrajectory.Load(strPath);
    }
    if (LV_OK != i4Ret)
    {
        Report("ST-7", -1, "合成 POS 无法载入，错误码 " + std::to_string(i4Ret));
        return -1;
    }
    const std::vector<STEpoch>& vecLoaded = theTrajectory.Epochs();
    const i4 i4Count = static_cast<i4>(vecLoaded.size());
    i4 i4Bad = 0;

    // 每个历元时刻返回它自己
    for (i4 i = 0; i < i4Count; ++i)
    {
        i4 i4Index = -1;
        if ((0 != theTrajectory.FindEpoch(vecLoaded[static_cast<size_t>(i)].m_f8GpsSecond, i4Index)) || (i4Index != i))
        {
            ++i4Bad;
        }
    }

    // 两个历元之间：偏向哪边返回哪边
    for (i4 i = 0; i + 1 < i4Count; ++i)
    {
        const f8 f8Middle = 0.5 * (vecLoaded[static_cast<size_t>(i)].m_f8GpsSecond + vecLoaded[static_cast<size_t>(i) + 1].m_f8GpsSecond);
        i4 i4Next = -1;
        i4 i4Prev = -1;
        theTrajectory.FindEpoch(f8Middle + 1.0e-6, i4Next);
        theTrajectory.FindEpoch(f8Middle - 1.0e-6, i4Prev);
        if ((i4Next != i + 1) || (i4Prev != i))
        {
            ++i4Bad;
        }
    }

    // 超出范围：早于首历元返回 1，晚于末历元返回 2
    i4 i4First = -2;
    i4 i4Last = -2;
    if ((1 != theTrajectory.FindEpoch(99.0, i4First)) || (0 != i4First)
        || (2 != theTrajectory.FindEpoch(200.0, i4Last)) || (i4Last != i4Count - 1))
    {
        ++i4Bad;
    }
    if (i4Bad > 0)
    {
        Report("ST-7", -1, std::to_string(i4Bad) + " 处不符");
        return -1;
    }
    Report("ST-7", 0, std::to_string(i4Count) + " 个历元（其中两秒各 199 个）：每个历元时刻返回它自己，中间时刻返回较近者，超出范围返回 1、2");
    return 0;
}

i4 CSelfTest::TestWeekRollover(const std::string& strWorkDir)
{
    // 前 200 个历元为周 2445 的周内秒 604790 起，后 200 个为周 2446 的周内秒 0 起
    std::vector<STEpoch> vecEpochs;
    for (i4 i = 0; i < 400; ++i)
    {
        STEpoch theEpoch;
        theEpoch.m_f8GpsSecond = (i < 200) ? 604790.0 + 0.005 * static_cast<f8>(i) : 0.005 * static_cast<f8>(i - 200);
        theEpoch.m_f8E = -2255900.0 + static_cast<f8>(i);
        theEpoch.m_f8N = 5019600.0;
        theEpoch.m_f8H = 3217000.0;
        vecEpochs.push_back(theEpoch);
    }
    const std::string strPath = (std::filesystem::path(pathcodec::ToPath(strWorkDir)) / "st8_pos.txt").u8string();
    i4 i4Ret = WritePos(strPath, vecEpochs, 1);
    CPosTrajectory theTrajectory;
    if (LV_OK == i4Ret)
    {
        i4Ret = theTrajectory.Load(strPath);
    }
    if (LV_ERR_POS != i4Ret)
    {
        Report("ST-8", -1, "跨周的 POS 应返回 LV_ERR_POS，实际返回 " + std::to_string(i4Ret));
        return -1;
    }
    Report("ST-8", 0, "周 2445 与周 2446 混在一个 POS 文件里，校验返回 LV_ERR_POS");
    return 0;
}

i4 CSelfTest::TestEvaluate(const CPosTrajectory& theTrajectory)
{
    // 两个来源的点各扫成一个统计表，再合并评估
    std::vector<STLasPoint> vecSourceA;
    std::vector<STLasPoint> vecSourceB;
    MakeScenePoints(vecSourceA, vecSourceB);
    CCellAccumulator::RowMap mapRows;
    Accumulate(vecSourceA, 0, mapRows);
    Accumulate(vecSourceB, 1, mapRows);
    STEvaluateParams theParams;
    theParams.m_pTrajectory = &theTrajectory;
    STAnalysisResult theResult;
    CLayeringAnalyzer theAnalyzer;
    i4 i4Ret = theAnalyzer.Evaluate(mapRows, theParams, theResult);
    if (LV_OK != i4Ret)
    {
        Report("ST-9", -1, "评估失败，错误码 " + std::to_string(i4Ret));
        return -1;
    }

    // 立面：聚合成一片，面积约 18 m2，片层间错位 4 ± 0.5 cm
    bool bFacadeOk = (1 == theResult.m_vecPatches.size());
    if (bFacadeOk)
    {
        const STFacadePatch& thePatch = theResult.m_vecPatches[0];
        bFacadeOk = (std::fabs(thePatch.m_f8Area - 18.0) <= 1.0) && (std::fabs(thePatch.m_theGap.m_f8Gap - 0.04) <= 0.005);
    }

    // 地物：阈值 3 cm 下有立面片 1 个、路面簇 1 个；路面簇 100 个单元，成员单元错位的中位数 5 ± 0.5 cm
    //（地物错位取成员单元的最大值，受噪声尾部影响，不作判据）
    STBuildParams theBuild;
    theBuild.m_f8GapM = 0.03;
    theBuild.m_f8FacadeMinAreaM2 = 10.0;
    theBuild.m_pTrajectory = &theTrajectory;
    std::vector<STFeature> vecFeatures;
    i4Ret = theAnalyzer.BuildFeatures(theResult, theBuild, vecFeatures);
    bool bRoadOk = (LV_OK == i4Ret) && (2 == vecFeatures.size());
    f8 f8RoadMedian = 0.0;
    if (bRoadOk)
    {
        const STFeature& theRoad = (ClassRoad == vecFeatures[0].m_emClass) ? vecFeatures[0] : vecFeatures[1];
        std::vector<f8> vecGap;
        for (const i4 i4CellIndex : theRoad.m_vecCells)
        {
            vecGap.push_back(theResult.m_vecCells[static_cast<size_t>(i4CellIndex)].m_theGap.m_f8Gap);
        }
        std::sort(vecGap.begin(), vecGap.end());
        f8RoadMedian = vecGap.empty() ? 0.0 : vecGap[vecGap.size() / 2];
        bRoadOk = (100 == theRoad.m_i4CellCount) && (std::fabs(f8RoadMedian - 0.05) <= 0.005);
    }
    if (!bFacadeOk || !bRoadOk)
    {
        std::string strDetail = "立面片 " + std::to_string(theResult.m_vecPatches.size()) + " 个";
        if (!theResult.m_vecPatches.empty())
        {
            strDetail += "（面积 " + STTextOp::Number(theResult.m_vecPatches[0].m_f8Area, 2) + " m2，片错位 "
                + STTextOp::Number(theResult.m_vecPatches[0].m_theGap.m_f8Gap * 100.0, 2) + " cm）";
        }
        strDetail += "；地物 " + std::to_string(vecFeatures.size()) + " 个";
        for (const STFeature& theFeature : vecFeatures)
        {
            strDetail += std::string("〔") + ((ClassRoad == theFeature.m_emClass) ? "路面" : "立面") + "，单元 "
                + std::to_string(theFeature.m_i4CellCount) + " 个，错位 " + STTextOp::Number(theFeature.m_theGap.m_f8Gap * 100.0, 2)
                + " cm，面积 " + STTextOp::Number(theFeature.m_f8Area, 2) + "〕";
        }
        i4 i4RoadCells = 0;
        for (const STCellResult& theCell : theResult.m_vecCells)
        {
            if (ClassRoad == theCell.m_emClass)
            {
                ++i4RoadCells;
            }
        }
        strDetail += "；路面单元 " + std::to_string(i4RoadCells) + " 个，单元结果 " + std::to_string(theResult.m_vecCells.size())
            + " 个，路面成员单元错位中位数 " + STTextOp::Number(f8RoadMedian * 100.0, 2) + " cm";
        Report("ST-9", -1, strDetail + "，与预期不符");
        return -1;
    }
    Report("ST-9", 0, "立面聚合成 1 片，面积 " + STTextOp::Number(theResult.m_vecPatches[0].m_f8Area, 2)
        + " m2，片层间错位 " + STTextOp::Number(theResult.m_vecPatches[0].m_theGap.m_f8Gap * 100.0, 2) + " cm；路面簇 100 个单元，成员单元错位中位数 "
        + STTextOp::Number(f8RoadMedian * 100.0, 2) + " cm");
    return 0;
}

i4 CSelfTest::TestBeijing()
{
    CPosTrajectory theTrajectory;
    std::string strText;
    theTrajectory.ToBeijing(2445, 186647.295, strText);
    if ((strText.size() < 19) || ("2026-11-17 11:50:29" != strText.substr(0, 19)))
    {
        Report("ST-10", -1, "换算结果为 " + strText + "，应为 2026-11-17 11:50:29");
        return -1;
    }
    Report("ST-10", 0, "周 2445 周内秒 186647.295 → " + strText);
    return 0;
}

i4 CSelfTest::TestBoundaryMergeAndExactQuery(const std::string& strWorkDir, const CPosTrajectory& theTrajectory)
{
    // 带 12% 坡度的路面斜穿整米高程边界 Z0：每个水平格内两来源在 Z0 上下两侧各落约一半点，
    // 触发跨 Z0 边界合并评估（MergeNeighbor）与负侧去重（DropDuplicateMerged），真值法向错位 4.00 cm
    const vec3d vec3dCenter = theTrajectory.Center();
    const f8 f8E0 = std::floor(vec3dCenter.x());
    const f8 f8N0 = std::floor(vec3dCenter.y());
    const f8 f8Z0 = std::round(vec3dCenter.z());
    const vec3d vec3dTrueNormal = vec3d(-0.12, 0.0, 1.0).normalized();
    std::mt19937_64 theRng(20261208);
    std::uniform_real_distribution<f8> theUnit(0.05, 0.95);
    std::normal_distribution<f8> theNoise(0.0, 0.002);

    std::vector<STLasPoint> vecA;
    std::vector<STLasPoint> vecB;
    for (i4 i = 0; i < 4; ++i)
    {
        for (i4 j = 0; j < 4; ++j)
        {
            for (i4 n = 0; n < 50; ++n)
            {
                const f8 f8U = theUnit(theRng);
                const f8 f8V = theUnit(theRng);
                const vec3d vec3dBase(f8E0 + static_cast<f8>(i) + f8U,
                    f8N0 + static_cast<f8>(j) + f8V,
                    f8Z0 + 0.12 * (f8U - 0.5));
                const vec3d vec3dPtA = vec3dBase + (-0.02 + theNoise(theRng)) * vec3dTrueNormal;
                const vec3d vec3dPtB = vec3dBase + (0.02 + theNoise(theRng)) * vec3dTrueNormal;

                STLasPoint ptA;
                ptA.m_f8X = vec3dPtA.x();
                ptA.m_f8Y = vec3dPtA.y();
                ptA.m_f8Z = vec3dPtA.z();
                ptA.m_f8GpsTime = 105.0 + 0.2 * theUnit(theRng);
                vecA.push_back(ptA);

                STLasPoint ptB;
                ptB.m_f8X = vec3dPtB.x();
                ptB.m_f8Y = vec3dPtB.y();
                ptB.m_f8Z = vec3dPtB.z();
                ptB.m_f8GpsTime = 115.0 + 0.2 * theUnit(theRng);
                vecB.push_back(ptB);
            }
        }
    }

    const std::filesystem::path pathDir = pathcodec::ToPath(strWorkDir);
    const std::string strLasA = (pathDir / "st11_a.las").u8string();
    const std::string strLasB = (pathDir / "st11_b.las").u8string();
    const std::string strIni = (pathDir / "st11.ini").u8string();
    std::error_code theEc;
    std::filesystem::remove_all(pathDir / "st11_cache", theEc);
    if ((LV_OK != WriteLas(strLasA, 2, 3, vecA, 0, true, false))
        || (LV_OK != WriteLas(strLasB, 2, 3, vecB, 0, true, false)))
    {
        Report("ST-11", -1, "无法写入测试 LAS");
        return -1;
    }
    {
        const std::string strIniContent =
            "[Workspace]\n"
            "PosPath = st7_pos.txt\n"
            "CacheDir = st11_cache\n"
            "GapCm = 2.0\n"
            "RansacTolCm = 5.0\n"
            "CellM = 1\n"
            "SamplesPerCell = 64\n"
            "[Sources]\n"
            "L1-go = st11_a.las\n"
            "L1-back = st11_b.las\n";
        CBinaryWriter theIniWriter(pathcodec::ToPath(strIni));
        theIniWriter.WriteBytes(strIniContent.data(), strIniContent.size());
        if (!theIniWriter.Flush())
        {
            Report("ST-11", -1, "无法写入测试 ini");
            return -1;
        }
    }

    CPipeline thePipeline;
    if (LV_OK != thePipeline.Open(strIni, [](i4, const std::string&) { return true; }))
    {
        Report("ST-11", -1, "流水线打开失败");
        return -1;
    }
    std::vector<STFeature> vecFeatures;
    if ((LV_OK != thePipeline.Rebuild(0.02, 10.0, vecFeatures)) || (1 != vecFeatures.size()))
    {
        Report("ST-11", -1, "预期 1 个路面簇，实际 " + std::to_string(vecFeatures.size()) + " 个");
        return -1;
    }
    const STFeature& theRoad = vecFeatures[0];
    STFeatureQuery theQuery;
    if (LV_OK != thePipeline.QueryFeature(theRoad, theQuery))
    {
        Report("ST-11", -1, "QueryFeature 失败");
        return -1;
    }
    const i4 i4TotalInliers = (theQuery.m_vecInlierCounts.size() >= 2)
        ? (theQuery.m_vecInlierCounts[0] + theQuery.m_vecInlierCounts[1]) : 0;
    const bool bOk = (16 == theRoad.m_i4CellCount)
        && (std::fabs(theRoad.m_theGap.m_f8Gap - 0.04) <= 0.006)
        && theQuery.m_bHasExact
        && (i4TotalInliers >= 1500)
        && (std::fabs(theQuery.m_theExactGap.m_f8Gap - 0.04) <= 0.002);
    const std::string strDetail = "跨整米高程边界合并去重后单元 " + std::to_string(theRoad.m_i4CellCount)
        + " 个（应为 16），抽样错位 " + STTextOp::Number(theRoad.m_theGap.m_f8Gap * 100.0, 2)
        + " cm，回查内点 " + std::to_string(i4TotalInliers)
        + "/1600，全分辨率精算错位 " + STTextOp::Number(theQuery.m_theExactGap.m_f8Gap * 100.0, 2) + " cm";
    if (!bOk)
    {
        Report("ST-11", -1, strDetail);
        return -1;
    }
    Report("ST-11", 0, strDetail);
    return 0;
}

i4 CSelfTest::TestZeroGapAndSingleSource(const CPosTrajectory& theTrajectory)
{
    std::vector<STLasPoint> vecRoad;
    for (i4 i = 0; i < 3; ++i)
    {
        for (i4 j = 0; j < 3; ++j)
        {
            for (i4 n = 0; n < 20; ++n)
            {
                STLasPoint pt;
                pt.m_f8X = 100.1 + static_cast<f8>(i) + 0.04 * static_cast<f8>(n % 20);
                pt.m_f8Y = 100.1 + static_cast<f8>(j) + 0.03 * static_cast<f8>((n * 3) % 20);
                pt.m_f8Z = 0.5;
                pt.m_f8GpsTime = 102.0 + 0.01 * static_cast<f8>(n);
                vecRoad.push_back(pt);
            }
        }
    }

    STEvaluateParams theEval;
    theEval.m_f8CellM = 1.0;
    theEval.m_f8RansacTolM = 0.05;
    theEval.m_i4ThreadCount = 2;
    theEval.m_pTrajectory = &theTrajectory;

    STBuildParams theBuild;
    theBuild.m_f8GapM = 0.0;
    theBuild.m_f8FacadeMinAreaM2 = 1.0;
    theBuild.m_pTrajectory = &theTrajectory;

    // 1. 双源完全重合：f8Gap == 0，但来源对 (0, 1) 必须有效并在 0 阈值下正常成簇
    CCellAccumulator::RowMap mapTwo;
    Accumulate(vecRoad, 0, mapTwo);
    Accumulate(vecRoad, 1, mapTwo);
    STAnalysisResult resTwo;
    resTwo.m_vecSources.resize(2);
    resTwo.m_vecSources[0].m_strLabel = "L1-go";
    resTwo.m_vecSources[1].m_strLabel = "L1-back";
    CLayeringAnalyzer theAnalyzer;
    std::vector<STFeature> vecFeatTwo;
    if ((LV_OK != theAnalyzer.Evaluate(mapTwo, theEval, resTwo))
        || (LV_OK != theAnalyzer.BuildFeatures(resTwo, theBuild, vecFeatTwo))
        || (1 != vecFeatTwo.size())
        || (0 != vecFeatTwo[0].m_theGap.m_i4SourceA)
        || (1 != vecFeatTwo[0].m_theGap.m_i4SourceB)
        || (std::fabs(vecFeatTwo[0].m_theGap.m_f8Gap) > 1.0e-9))
    {
        Report("ST-12", -1, "双源零错位在 0 阈值下的来源对或地物数异常");
        return -1;
    }

    // 2. 单来源：无可比对来源对，0 阈值下也不得生成 -1/-1 伪地物
    CCellAccumulator::RowMap mapOne;
    Accumulate(vecRoad, 0, mapOne);
    STAnalysisResult resOne;
    resOne.m_vecSources.resize(1);
    resOne.m_vecSources[0].m_strLabel = "L1-go";
    std::vector<STFeature> vecFeatOne;
    if ((LV_OK != theAnalyzer.Evaluate(mapOne, theEval, resOne))
        || (LV_OK != theAnalyzer.BuildFeatures(resOne, theBuild, vecFeatOne))
        || !vecFeatOne.empty())
    {
        Report("ST-12", -1, "单来源在 0 阈值下不应产出地物");
        return -1;
    }
    Report("ST-12", 0, "双源精确 0 cm 错位来源对有效（1 个簇），单来源在 0 阈值下无伪地物（0 个簇）");
    return 0;
}

i4 CSelfTest::TestAnalysisCacheInvalidation(const std::string& strWorkDir)
{
    const std::string strCache = (pathcodec::ToPath(strWorkDir) / "st13_analysis.bin").u8string();
    STAnalysisResult theSaved;
    theSaved.m_f8CellM = 1.0;
    theSaved.m_f8RansacTolM = 0.05;
    theSaved.m_i4SamplesPerCell = 32;
    theSaved.m_f8CentralMeridianDeg = 114.0;
    theSaved.m_f8FalseEastingM = 500000.0;
    theSaved.m_vec3iBase = vec3i(10, 20, 0);
    theSaved.m_i4GpsWeek = 2445;
    theSaved.m_strPosPath = "D:/ws/pos.txt";
    theSaved.m_u8PosSize = 4096;
    theSaved.m_i8PosTime = 123456789;
    STSourceConfig srcA;
    srcA.m_strLabel = "L1-go";
    srcA.m_strLasPath = "D:/ws/a.las";
    STSourceConfig srcB;
    srcB.m_strLabel = "L1-back";
    srcB.m_strLasPath = "D:/ws/b.las";
    theSaved.m_vecSources = {srcA, srcB};
    theSaved.m_vecLasSize = {1000, 1000};
    theSaved.m_vecLasTime = {999, 999};
    theSaved.m_vecLasIdentity = {"source-a", "source-b"};
    STCellResult theCell;
    theCell.m_u64Key = STCellKeyOp::Make(0, 0, 0);
    theCell.m_emClass = ClassRoad;
    theSaved.m_vecCells.push_back(theCell);

    if (LV_OK != CAnalysisCache::Save(strCache, theSaved))
    {
        Report("ST-13", -1, "缓存保存失败");
        return -1;
    }
    STAnalysisResult theLoaded;
    if (LV_OK != CAnalysisCache::Load(strCache, theSaved, theLoaded))
    {
        Report("ST-13", -1, "一致参数下缓存应命中");
        return -1;
    }

    STAnalysisResult chkSamples = theSaved;
    chkSamples.m_i4SamplesPerCell = 64;
    STAnalysisResult chkMeridian = theSaved;
    chkMeridian.m_f8CentralMeridianDeg = 117.0;
    STAnalysisResult chkFalseEast = theSaved;
    chkFalseEast.m_f8FalseEastingM = 300000.0;
    STAnalysisResult chkLasPath = theSaved;
    chkLasPath.m_vecSources[1].m_strLasPath = "D:/ws/c_same_size.las";
    STAnalysisResult chkIdentity = theSaved;
    chkIdentity.m_vecLasIdentity[1] = "source-b-rewritten";
    STAnalysisResult chkFilter = theSaved;
    chkFilter.m_vecSources[0].m_u1FilterField = SourceFilterPointSourceId;
    chkFilter.m_vecSources[0].m_i4FilterValue = 1;

    const bool bAllRejected = (LV_ERR_CACHE == CAnalysisCache::Load(strCache, chkSamples, theLoaded))
        && (LV_ERR_CACHE == CAnalysisCache::Load(strCache, chkMeridian, theLoaded))
        && (LV_ERR_CACHE == CAnalysisCache::Load(strCache, chkFalseEast, theLoaded))
        && (LV_ERR_CACHE == CAnalysisCache::Load(strCache, chkLasPath, theLoaded))
        && (LV_ERR_CACHE == CAnalysisCache::Load(strCache, chkIdentity, theLoaded))
        && (LV_ERR_CACHE == CAnalysisCache::Load(strCache, chkFilter, theLoaded));
    if (!bAllRejected)
    {
        Report("ST-13", -1, "部分配置变更未触发评估缓存失效");
        return -1;
    }
    Report("ST-13", 0, "SamplesPerCell、CentralMeridian、FalseEasting、LAS 路径、文件变更标识与字段过滤变更共 6 项均正确触发缓存失效");
    return 0;
}

i4 CSelfTest::TestDiagnosticsAndUnifiedPatch(const CPosTrajectory& theTrajectory)
{
    // 4 来源：L1-go/L1-back 与 L2-go/L2-back
    //   路面：L2 相对 L1 整体抬高 +6 cm（同雷达去/回无错位，仅雷达间系统偏移 +6 cm）
    //   立面（6×3 格）：L1-back 相对 L1-go 沿 -x 偏 6 cm，其中 2 格仅单来源覆盖（检验统一片平面重算不受缺源格稀释）
    std::mt19937_64 theRng(20261209);
    std::uniform_real_distribution<f8> theUnit(0.05, 0.95);
    std::normal_distribution<f8> theNoise(0.0, 0.004);
    CCellAccumulator::RowMap mapRows;

    const char* arrLabels[4] = {"L1-go", "L1-back", "L2-go", "L2-back"};
    for (i4 s = 0; s < 4; ++s)
    {
        std::vector<STLasPoint> vecPts;
        const f8 f8RoadShift = (s >= 2) ? 0.06 : 0.0;
        const f8 f8WallShift = (1 == s) ? -0.06 : 0.0;
        for (i4 i = 0; i < 6; ++i)
        {
            for (i4 j = 0; j < 6; ++j)
            {
                for (i4 n = 0; n < 36; ++n)
                {
                    STLasPoint pt;
                    pt.m_f8X = 100.0 + static_cast<f8>(i) + theUnit(theRng);
                    pt.m_f8Y = 100.0 + static_cast<f8>(j) + theUnit(theRng);
                    pt.m_f8Z = 0.5 + f8RoadShift + theNoise(theRng);
                    pt.m_f8GpsTime = 110.0 + static_cast<f8>(s) + 0.1 * theUnit(theRng);
                    vecPts.push_back(pt);
                }
            }
        }
        if (s < 2)
        {
            for (i4 j = 0; j < 6; ++j)
            {
                for (i4 k = 0; k < 3; ++k)
                {
                    if ((1 == s) && (j < 2) && (0 == k))
                    {
                        continue; // 故意缺失 2 个立面单元的来源 B
                    }
                    for (i4 n = 0; n < 36; ++n)
                    {
                        STLasPoint pt;
                        pt.m_f8X = 105.5 + f8WallShift + theNoise(theRng);
                        pt.m_f8Y = 100.0 + static_cast<f8>(j) + theUnit(theRng);
                        pt.m_f8Z = 1.0 + static_cast<f8>(k) + theUnit(theRng);
                        pt.m_f8GpsTime = 110.0 + static_cast<f8>(s) + 0.1 * theUnit(theRng);
                        vecPts.push_back(pt);
                    }
                }
            }
        }
        Accumulate(vecPts, s, mapRows);
    }

    STAnalysisResult theResult;
    for (i4 s = 0; s < 4; ++s)
    {
        STSourceConfig cfg;
        cfg.m_strLabel = arrLabels[s];
        cfg.m_i4LidarNo = (s < 2) ? 1 : 2;
        cfg.m_strDirection = (0 == (s % 2)) ? "go" : "back";
        theResult.m_vecSources.push_back(cfg);
    }
    STEvaluateParams theEval;
    theEval.m_f8CellM = 1.0;
    theEval.m_f8RansacTolM = 0.05;
    theEval.m_i4ThreadCount = 2;
    theEval.m_pTrajectory = &theTrajectory;

    CLayeringAnalyzer theAnalyzer;
    if ((LV_OK != theAnalyzer.Evaluate(mapRows, theEval, theResult)) || (1 != theResult.m_vecPatches.size()))
    {
        Report("ST-14", -1, "4 来源诊断场景评估失败");
        return -1;
    }

    STDiagnosticSummary theDiag;
    CLayeringAnalyzer::BuildDiagnostics(theResult, 0.03, theDiag);
    f8 f8SameLidarRoad = -1.0;
    f8 f8SameDirRoad = -1.0;
    for (const STGroupDiag& g : theDiag.m_vecGroups)
    {
        if (ClassRoad == g.m_emClass)
        {
            if (GroupSameLidar == g.m_emGroup)
            {
                f8SameLidarRoad = g.m_f8P50Gap;
            }
            else if (GroupSameDir == g.m_emGroup)
            {
                f8SameDirRoad = g.m_f8P50Gap;
            }
        }
    }
    const STFacadePatch& thePatch = theResult.m_vecPatches[0];
    const bool bOk = (f8SameLidarRoad >= 0.0) && (f8SameLidarRoad < 0.006)
        && (std::fabs(f8SameDirRoad - 0.06) <= 0.005)
        && (std::fabs(thePatch.m_theGap.m_f8Gap - 0.06) <= 0.005)
        && (thePatch.m_i4MaxGapCellIndex >= 0);
    const std::string strDetail = "路面同雷达去/回 P50=" + STTextOp::Number(f8SameLidarRoad * 100.0, 2)
        + " cm、雷达间同向 P50=" + STTextOp::Number(f8SameDirRoad * 100.0, 2)
        + " cm；立面片统一重算错位=" + STTextOp::Number(thePatch.m_theGap.m_f8Gap * 100.0, 2) + " cm";
    if (!bOk)
    {
        Report("ST-14", -1, strDetail);
        return -1;
    }
    Report("ST-14", 0, strDetail);
    return 0;
}

i4 CSelfTest::TestProjectionAndSingleLasSplit(const std::string& strWorkDir)
{
    const std::filesystem::path pathDir = pathcodec::ToPath(strWorkDir);
    const std::string strPos = (pathDir / "st7_pos.txt").u8string();

    // 1. 投影参数配置化：117°/300000m 与默认 114°/500000m 投影东坐标应相差数百公里
    CPosTrajectory trajDefault;
    CPosTrajectory trajCustom;
    if ((LV_OK != trajDefault.Load(strPos, 114.0, 500000.0))
        || (LV_OK != trajCustom.Load(strPos, 117.0, 300000.0)))
    {
        Report("ST-15", -1, "自定投影参数载入 POS 失败");
        return -1;
    }
    const f8 f8DeltaE = std::fabs(trajDefault.Center().x() - trajCustom.Center().x());
    if (f8DeltaE < 100000.0)
    {
        Report("ST-15", -1, "自定中央经线与东向加常数未生效，ΔE=" + STTextOp::Number(f8DeltaE, 1));
        return -1;
    }

    // 2. 0 点 LAS 的 Scan / LoadCache / QueryWindow 一致性
    const std::string strEmptyLas = (pathDir / "st15_empty.las").u8string();
    const std::string strEmptyLti = (pathDir / "st15_empty.lti").u8string();
    STLasHeader headEmpty;
    CLasTimeIndex idxScan;
    CLasTimeIndex idxLoad;
    i4 i4EmptyQueried = 0;
    if ((LV_OK != WriteLas(strEmptyLas, 2, 3, std::vector<STLasPoint>(), 0, true, false))
        || (LV_OK != CLasTimeIndex::ParseHeader(strEmptyLas, headEmpty))
        || (LV_OK != idxScan.Scan(headEmpty, strEmptyLti, CLasTimeIndex::PointFn(), CLasTimeIndex::ProgressFn()))
        || (LV_OK != idxLoad.LoadCache(strEmptyLas, strEmptyLti))
        || !idxLoad.IsLoaded()
        || (LV_OK != idxLoad.QueryWindow(0.0, 1000.0, [&i4EmptyQueried](const STLasPoint&) { ++i4EmptyQueried; }))
        || (0 != i4EmptyQueried))
    {
        Report("ST-15", -1, "0 点 LAS 索引闭环不一致");
        return -1;
    }

    // 3. 单份合并 LAS 按 ?PointSourceID= 与 ?UserData= 拆分为两个来源（坐标基于 117°/300000m 投影）
    const vec3d vec3dCenter = trajCustom.Center();
    const f8 f8E0 = std::floor(vec3dCenter.x());
    const f8 f8N0 = std::floor(vec3dCenter.y());
    const f8 f8Z0 = std::floor(vec3dCenter.z()) + 0.5;
    std::mt19937_64 theRng(20261210);
    std::uniform_real_distribution<f8> theUnit(0.05, 0.95);
    std::normal_distribution<f8> theNoise(0.0, 0.003);

    std::vector<STLasPoint> vecMerged;
    for (i4 i = 0; i < 4; ++i)
    {
        for (i4 j = 0; j < 4; ++j)
        {
            for (i4 n = 0; n < 40; ++n)
            {
                STLasPoint pt1;
                pt1.m_f8X = f8E0 + static_cast<f8>(i) + theUnit(theRng);
                pt1.m_f8Y = f8N0 + static_cast<f8>(j) + theUnit(theRng);
                pt1.m_f8Z = f8Z0 + theNoise(theRng);
                pt1.m_f8GpsTime = 120.0 + 0.1 * theUnit(theRng);
                pt1.m_u2PointSourceId = 101;
                pt1.m_u1UserData = 1;
                vecMerged.push_back(pt1);

                STLasPoint pt2 = pt1;
                pt2.m_f8Z = f8Z0 + 0.07 + theNoise(theRng);
                pt2.m_f8GpsTime = 125.0 + 0.1 * theUnit(theRng);
                pt2.m_u2PointSourceId = 202;
                pt2.m_u1UserData = 2;
                vecMerged.push_back(pt2);

                // 无关点源（PointSourceID=999, UserData=9），应被两个来源同时过滤排除
                STLasPoint ptNoise = pt1;
                ptNoise.m_f8Z = f8Z0 + 0.30;
                ptNoise.m_u2PointSourceId = 999;
                ptNoise.m_u1UserData = 9;
                vecMerged.push_back(ptNoise);
            }
        }
    }

    const std::string strMergedLas = (pathDir / "st15_merged.las").u8string();
    const std::string strIni = (pathDir / "st15.ini").u8string();
    std::error_code theEc;
    std::filesystem::remove_all(pathDir / "st15_cache", theEc);
    if (LV_OK != WriteLas(strMergedLas, 2, 3, vecMerged, 0, true, false))
    {
        Report("ST-15", -1, "无法写入合并 LAS");
        return -1;
    }
    {
        const std::string strIniContent =
            "[Workspace]\n"
            "PosPath = st7_pos.txt\n"
            "CacheDir = st15_cache\n"
            "GapCm = 3.0\n"
            "CentralMeridian = 117.0\n"
            "FalseEasting = 300000.0\n"
            "[Sources]\n"
            "L1-go = st15_merged.las?PointSourceID=101\n"
            "L1-back = st15_merged.las?UserData=2\n";
        CBinaryWriter theIniWriter(pathcodec::ToPath(strIni));
        theIniWriter.WriteBytes(strIniContent.data(), strIniContent.size());
        if (!theIniWriter.Flush())
        {
            Report("ST-15", -1, "无法写入 st15.ini");
            return -1;
        }
    }

    CPipeline pipeFirst;
    CPipeline pipeCached;
    std::vector<STFeature> vecFeat;
    if ((LV_OK != pipeFirst.Open(strIni, [](i4, const std::string&) { return true; }))
        || (LV_OK != pipeCached.Open(strIni, [](i4, const std::string&) { return true; }))
        || (LV_OK != pipeCached.Rebuild(0.03, 10.0, vecFeat))
        || (1 != vecFeat.size())
        || (std::fabs(vecFeat[0].m_theGap.m_f8Gap - 0.07) > 0.005))
    {
        Report("ST-15", -1, "自定投影 + 单 LAS 按字段拆分评估结果异常");
        return -1;
    }
    i4 i4ActiveEpoch = -1;
    if (!pipeCached.FindNearestActiveEpoch(0, i4ActiveEpoch) || (i4ActiveEpoch <= 0))
    {
        Report("ST-15", -1, "FindNearestActiveEpoch 未能跳至采集时段历元");
        return -1;
    }
    Report("ST-15", 0, "自定投影（117°/300000m，ΔE=" + STTextOp::Number(f8DeltaE / 1000.0, 1)
        + " km）、0 点 LAS 索引与单 LAS 按 PointSourceID/UserData 拆分（检出 "
        + STTextOp::Number(vecFeat[0].m_theGap.m_f8Gap * 100.0, 2) + " cm）全部通过");
    return 0;
}

void CSelfTest::RampPoint(i4 i4Index, STLasPoint& thePoint)
{
    // 坐标与时间都随序号线性变化的点（ST-3 用）
    thePoint = STLasPoint();
    thePoint.m_f8X = 1000.0 + 0.007 * static_cast<f8>(i4Index);
    thePoint.m_f8Y = 2000.0 + 0.011 * static_cast<f8>(i4Index);
    thePoint.m_f8Z = 30.0 + 0.003 * static_cast<f8>(i4Index);
    thePoint.m_f8GpsTime = 100.0 + 0.01 * static_cast<f8>(i4Index);
    thePoint.m_u8RecordIndex = static_cast<u8>(i4Index);
}

i4 CSelfTest::CheckOneLas(const std::string& strPath, u1 u1Minor, u1 u1Format)
{
    // 文件头：点数、记录长度、GPS 时间偏移、版本
    STLasHeader theHead;
    i4 i4Ret = CLasTimeIndex::ParseHeader(strPath, theHead);
    if (LV_OK != i4Ret)
    {
        return i4Ret;
    }
    if ((300 != theHead.m_u8PointCount) || (MinRecordLength(u1Format) != static_cast<i4>(theHead.m_u2RecordLength))
        || (((u1Format <= 5) ? 20 : 22) != theHead.m_i4GpsTimeOffset) || (u1Minor != theHead.m_u1VersionMinor))
    {
        return LV_ERR_HEADER;
    }

    // 扫描后全量查询：300 个点都取回，坐标与时间正确
    CLasTimeIndex theIndex;
    i4Ret = theIndex.Scan(theHead, "", CLasTimeIndex::PointFn(), CLasTimeIndex::ProgressFn());
    if (LV_OK != i4Ret)
    {
        return i4Ret;
    }
    std::vector<STLasPoint> vecGot(300);
    std::vector<u1> vecSeen(300, 0);
    CLasTimeIndex::PointFn fnPoint = [&vecGot, &vecSeen](const STLasPoint& thePoint)
    {
        if (thePoint.m_u8RecordIndex < 300)
        {
            vecGot[static_cast<size_t>(thePoint.m_u8RecordIndex)] = thePoint;
            vecSeen[static_cast<size_t>(thePoint.m_u8RecordIndex)] = 1;
        }
    };
    i4Ret = theIndex.QueryWindow(-1.0e9, 1.0e9, fnPoint);
    if (LV_OK != i4Ret)
    {
        return i4Ret;
    }
    for (i4 i = 0; i < 300; ++i)
    {
        STLasPoint theWant;
        RampPoint(i, theWant);
        const STLasPoint& theGot = vecGot[static_cast<size_t>(i)];
        if ((0 == vecSeen[static_cast<size_t>(i)]) || (std::fabs(theGot.m_f8X - theWant.m_f8X) > 1.0e-6)
            || (std::fabs(theGot.m_f8Y - theWant.m_f8Y) > 1.0e-6) || (std::fabs(theGot.m_f8Z - theWant.m_f8Z) > 1.0e-6)
            || (std::fabs(theGot.m_f8GpsTime - theWant.m_f8GpsTime) > 1.0e-9))
        {
            return LV_ERR_CORRUPT;
        }
    }
    return LV_OK;
}

void CSelfTest::MakeDisorderedPoints(std::vector<STLasPoint>& vecPoints)
{
    // 15 万个点：逻辑序号 n 的时间为 n × 1 ms；4 段从新到旧排列，段内每 100 个点倒序
    const i4 i4Count = 150000;
    const i4 i4Segment = i4Count / 4;
    vecPoints.clear();
    vecPoints.reserve(static_cast<size_t>(i4Count));
    for (i4 i = 3; i >= 0; --i)
    {
        for (i4 j = 0; j < i4Segment / 100; ++j)
        {
            for (i4 k = 99; k >= 0; --k)
            {
                const i4 i4Logical = i * i4Segment + j * 100 + k;
                STLasPoint thePoint;
                thePoint.m_f8X = 0.01 * static_cast<f8>(i4Logical);
                thePoint.m_f8Y = 0.001 * static_cast<f8>(i4Logical);
                thePoint.m_f8Z = 0.5;
                thePoint.m_f8GpsTime = 0.001 * static_cast<f8>(i4Logical);
                thePoint.m_u8RecordIndex = vecPoints.size();
                vecPoints.push_back(thePoint);
            }
        }
    }
}

i4 CSelfTest::CompareWithBruteForce(const CLasTimeIndex& theIndex, const std::vector<STLasPoint>& vecPoints,
                                    f8 f8Begin, f8 f8End)
{
    // 查询结果
    std::vector<STLasPoint> vecGot;
    CLasTimeIndex::PointFn fnPoint = [&vecGot](const STLasPoint& thePoint)
    {
        vecGot.push_back(thePoint);
    };
    if (LV_OK != theIndex.QueryWindow(f8Begin, f8End, fnPoint))
    {
        return -2;
    }

    // 逐条扫描的结果（文件内的点带记录序号）
    std::vector<STLasPoint> vecWant;
    for (const STLasPoint& thePoint : vecPoints)
    {
        if ((thePoint.m_f8GpsTime >= f8Begin) && (thePoint.m_f8GpsTime <= f8End))
        {
            vecWant.push_back(thePoint);
        }
    }
    if (vecGot.size() != vecWant.size())
    {
        return -1;
    }
    std::sort(vecGot.begin(), vecGot.end(),
        [](const STLasPoint& thePointA, const STLasPoint& thePointB)
        { return thePointA.m_u8RecordIndex < thePointB.m_u8RecordIndex; });
    std::sort(vecWant.begin(), vecWant.end(),
        [](const STLasPoint& thePointA, const STLasPoint& thePointB)
        { return thePointA.m_u8RecordIndex < thePointB.m_u8RecordIndex; });
    for (i4 i = 0; i < static_cast<i4>(vecGot.size()); ++i)
    {
        const STLasPoint& theGot = vecGot[static_cast<size_t>(i)];
        const STLasPoint& theWant = vecWant[static_cast<size_t>(i)];
        if ((theGot.m_u8RecordIndex != theWant.m_u8RecordIndex) || (std::fabs(theGot.m_f8X - theWant.m_f8X) > 1.0e-6)
            || (std::fabs(theGot.m_f8Y - theWant.m_f8Y) > 1.0e-6) || (std::fabs(theGot.m_f8Z - theWant.m_f8Z) > 1.0e-6)
            || (std::fabs(theGot.m_f8GpsTime - theWant.m_f8GpsTime) > 1.0e-9))
        {
            return -1;
        }
    }
    return 0;
}

void CSelfTest::MakeScenePoints(std::vector<STLasPoint>& vecSourceA, std::vector<STLasPoint>& vecSourceB)
{
    // 路面：x、y 各 10 个单元，来源 A 在高程 0.5 m，来源 B 抬高 5 cm
    // 立面：x = 105.5 m（单元中心），y 方向 6 个单元，高程 1～4 m 共 3 层；来源 B 沿 -x 偏 4 cm
    // 每个单元每个来源 40 个点，噪声 1 cm
    std::mt19937_64 theRng(20261128);
    std::uniform_real_distribution<f8> theUnit(0.0, 1.0);
    std::normal_distribution<f8> theNoise(0.0, 0.01);
    vecSourceA.clear();
    vecSourceB.clear();
    for (i4 i4Source = 0; i4Source < 2; ++i4Source)
    {
        const bool bIsB = (1 == i4Source);
        std::vector<STLasPoint>& vecPoints = bIsB ? vecSourceB : vecSourceA;
        const f8 f8TimeBase = bIsB ? 100.6 : 100.5;
        for (i4 i = 0; i < 10; ++i)
        {
            for (i4 j = 0; j < 10; ++j)
            {
                for (i4 n = 0; n < 40; ++n)
                {
                    STLasPoint thePoint;
                    thePoint.m_f8X = 100.0 + static_cast<f8>(i) + theUnit(theRng);
                    thePoint.m_f8Y = 100.0 + static_cast<f8>(j) + theUnit(theRng);
                    thePoint.m_f8Z = 0.5 + theNoise(theRng) + (bIsB ? 0.05 : 0.0);
                    thePoint.m_f8GpsTime = f8TimeBase + 0.4 * theUnit(theRng);
                    vecPoints.push_back(thePoint);
                }
            }
        }
        for (i4 j = 0; j < 6; ++j)
        {
            for (i4 k = 0; k < 3; ++k)
            {
                for (i4 n = 0; n < 40; ++n)
                {
                    STLasPoint thePoint;
                    thePoint.m_f8X = 105.5 + theNoise(theRng) - (bIsB ? 0.04 : 0.0);
                    thePoint.m_f8Y = 100.0 + static_cast<f8>(j) + theUnit(theRng);
                    thePoint.m_f8Z = 1.0 + static_cast<f8>(k) + theUnit(theRng);
                    thePoint.m_f8GpsTime = f8TimeBase + 0.4 * theUnit(theRng);
                    vecPoints.push_back(thePoint);
                }
            }
        }
    }
}

void CSelfTest::Accumulate(const std::vector<STLasPoint>& vecPoints, i4 i4Source, CCellAccumulator::RowMap& mapRows)
{
    // 单元边长 1 m、基准为零
    CCellAccumulator theAccumulator;
    theAccumulator.Setup(1.0, vec3i::Zero(), static_cast<u1>(i4Source), 20261126 + static_cast<u8>(i4Source) * 7919);
    for (const STLasPoint& thePoint : vecPoints)
    {
        theAccumulator.Add(thePoint);
    }
    CCellAccumulator::RowMap& mapSource = theAccumulator.Rows();
    for (CCellAccumulator::RowMap::iterator it = mapSource.begin(); it != mapSource.end();)
    {
        mapRows.insert(mapSource.extract(it++));
    }
}
