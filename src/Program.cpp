/*
* Copyright (c) 2026, 武汉际上导航科技有限公司
* All rights reserved.
*
* 文件名称：Program.cpp
* 文件标识：见 Program.h
* 摘    要：程序入口辅助的实现。
*
* 当前版本：1.0
* 作    者：wusha
* 完成日期：2026年11月27日
*/

#include "Program.h"
#include <QApplication>
#include <QSurfaceFormat>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>
#include "LayeringAnalyzer.h"
#include "LayeringError.h"
#include "Logger.h"
#include "MainWindow.h"
#include "PathCodec.h"      // 先于 psapi：PathCodec.h 定义 NOMINMAX、WIN32_LEAN_AND_MEAN 并包含 windows.h
#include <Psapi.h>
#include "SelfTest.h"

i4 CProgram::Main(i4 i4Argc, char* arrArgv[])
{
    // 控制台按 UTF-8 输出；日志文件开在 exe 目录下
    SetConsoleOutputCP(CP_UTF8);
    InitLog();
    STOptions theOptions;
    if (Parse(theOptions) < 0)
    {
        PrintUsage();
        return 2;
    }
    if (theOptions.m_bHelp)
    {
        PrintUsage();
        return 0;
    }
    if (theOptions.m_bSelfTest)
    {
        return RunSelfTest(theOptions);
    }
    if (theOptions.m_bBatch)
    {
        return RunBatch(theOptions);
    }
    return RunGui(i4Argc, arrArgv, theOptions);
}

i4 CProgram::Parse(STOptions& theOptions)
{
    // 命令行的宽字符形式：中文路径若经 argv 的 ANSI 转码会乱码
    i4 i4Argc = 0;
    LPWSTR* ppArgv = CommandLineToArgvW(GetCommandLineW(), &i4Argc);
    if (NULL == ppArgv)
    {
        return -1;
    }
    std::vector<std::string> vecArgs;
    for (i4 i = 0; i < i4Argc; ++i)
    {
        vecArgs.push_back(std::filesystem::path(ppArgv[i]).u8string());
    }
    LocalFree(ppArgv);
    theOptions.m_strWorkDir = "selftest_tmp";
    const i4 i4Count = static_cast<i4>(vecArgs.size());
    for (i4 i = 1; i < i4Count; ++i)
    {
        const std::string& strArg = vecArgs[static_cast<size_t>(i)];
        const bool bHasValue = (i + 1 < i4Count);
        const std::string strValue = bHasValue ? vecArgs[static_cast<size_t>(i) + 1] : std::string();
        auto fnRequireValue = [&]() -> bool
        {
            if (!bHasValue || (0 == strValue.compare(0, 2, "--")))
            {
                CLogger::Write("参数缺少取值：" + strArg);
                return false;
            }
            return true;
        };
        auto fnParseNonNegDouble = [&](f8& f8Out) -> bool
        {
            if (!fnRequireValue() || !TryParseNumber(strValue, f8Out) || (f8Out < 0.0))
            {
                CLogger::Write("参数取值非法：" + strArg + " " + strValue);
                return false;
            }
            return true;
        };
        auto fnParseNonNegInt = [&](i4& i4Out) -> bool
        {
            f8 f8Tmp = 0.0;
            if (!fnParseNonNegDouble(f8Tmp) || (f8Tmp > static_cast<f8>(2147483647)))
            {
                return false;
            }
            i4Out = static_cast<i4>(std::lround(f8Tmp));
            return true;
        };
        if ("--help" == strArg)
        {
            theOptions.m_bHelp = true;
        }
        else if ("--selftest" == strArg)
        {
            theOptions.m_bSelfTest = true;
            if (bHasValue && (0 != strValue.compare(0, 2, "--")))
            {
                theOptions.m_strWorkDir = strValue;
                ++i;
            }
        }
        else if ("--batch" == strArg)
        {
            if (!fnRequireValue())
            {
                return -1;
            }
            theOptions.m_bBatch = true;
            theOptions.m_strIniPath = strValue;
            ++i;
        }
        else if ("--csv" == strArg)
        {
            if (!fnRequireValue())
            {
                return -1;
            }
            theOptions.m_strCsvPath = strValue;
            ++i;
        }
        else if ("--probe-csv" == strArg)
        {
            if (!fnRequireValue())
            {
                return -1;
            }
            theOptions.m_strProbeCsvPath = strValue;
            ++i;
        }
        else if ("--probe-at" == strArg)
        {
            if (!fnRequireValue() || !ParseIndexList(strValue, theOptions.m_vecProbeAt))
            {
                CLogger::Write("参数取值非法：" + strArg + " " + strValue);
                return -1;
            }
            ++i;
        }
        else if ("--probe" == strArg)
        {
            if (!fnParseNonNegInt(theOptions.m_i4ProbeCount))
            {
                return -1;
            }
            ++i;
        }
        else if ("--window" == strArg)
        {
            if (!fnParseNonNegInt(theOptions.m_i4WindowN))
            {
                return -1;
            }
            ++i;
        }
        else if ("--feature" == strArg)
        {
            if (!fnParseNonNegInt(theOptions.m_i4FeatureId))
            {
                return -1;
            }
            ++i;
        }
        else if ("--gap" == strArg)
        {
            if (!fnParseNonNegDouble(theOptions.m_f8GapCm))
            {
                return -1;
            }
            ++i;
        }
        else if ("--area" == strArg)
        {
            if (!fnParseNonNegDouble(theOptions.m_f8MinAreaM2))
            {
                return -1;
            }
            ++i;
        }
        else if ("--top" == strArg)
        {
            if (!fnParseNonNegInt(theOptions.m_i4Top))
            {
                return -1;
            }
            ++i;
        }
        else if (0 == strArg.compare(0, 2, "--"))
        {
            CLogger::Write("无法识别的参数：" + strArg);
            return -1;
        }
        else
        {
            theOptions.m_strIniPath = strArg;       // 不带选项名直接给出的是工作区 ini
        }
    }
    return 0;
}

bool CProgram::TryParseNumber(const std::string& strText, f8& f8Value)
{
    if (strText.empty())
    {
        return false;
    }
    char* pEnd = NULL;
    const f8 f8Parsed = std::strtod(strText.c_str(), &pEnd);
    if ((pEnd == strText.c_str()) || ('\0' != *pEnd) || !std::isfinite(f8Parsed))
    {
        return false;
    }
    f8Value = f8Parsed;
    return true;
}

bool CProgram::ParseIndexList(const std::string& strText, std::vector<i4>& vecIndex)
{
    // 逗号分隔的非负整数
    vecIndex.clear();
    if (strText.empty())
    {
        return false;
    }
    const char* pCursor = strText.c_str();
    for (;;)
    {
        char* pEnd = NULL;
        const f8 f8Value = std::strtod(pCursor, &pEnd);
        if ((pEnd == pCursor) || !std::isfinite(f8Value) || (f8Value < 0.0) || (f8Value > static_cast<f8>(2147483647)))
        {
            vecIndex.clear();
            return false;
        }
        vecIndex.push_back(static_cast<i4>(std::lround(f8Value)));
        pCursor = pEnd;
        if (',' == *pCursor)
        {
            ++pCursor;
            if ('\0' == *pCursor)
            {
                vecIndex.clear();
                return false;
            }
            continue;
        }
        if ('\0' != *pCursor)
        {
            vecIndex.clear();
            return false;
        }
        break;
    }
    return !vecIndex.empty();
}

i4 CProgram::InitLog()
{
    // <exe 所在目录>/logs/LayeringViewer_YYYYMMDD_HHMMSS.log（动态扩容，兼容超过 MAX_PATH 的长路径）
    std::wstring wstrExe(MAX_PATH, L'\0');
    DWORD u4Length = 0;
    for (;;)
    {
        u4Length = GetModuleFileNameW(NULL, &wstrExe[0], static_cast<DWORD>(wstrExe.size()));
        if (0 == u4Length)
        {
            return -1;
        }
        if (u4Length < wstrExe.size())
        {
            wstrExe.resize(u4Length);
            break;
        }
        if (wstrExe.size() >= 32768)
        {
            return -1;
        }
        wstrExe.resize(wstrExe.size() * 2, L'\0');
    }
    const std::filesystem::path pathDir = std::filesystem::path(wstrExe).parent_path() / L"logs";
    std::error_code theError;
    std::filesystem::create_directories(pathDir, theError);
    const std::time_t timeNow = std::time(NULL);
    std::tm tmNow = {};
    localtime_s(&tmNow, &timeNow);
    char arrStamp[32] = {};
    std::strftime(arrStamp, sizeof(arrStamp), "%Y%m%d_%H%M%S", &tmNow);
    const std::filesystem::path pathLog = pathDir / (std::string("LayeringViewer_") + arrStamp + ".log");
    return CLogger::Open(pathLog);
}

void CProgram::PrintUsage()
{
    CLogger::Write("分层可视化工具 LayeringViewer");
    CLogger::Write("用法：");
    CLogger::Write("  LayeringViewer [工作区.ini]            打开界面；给出 ini 时启动后直接打开它");
    CLogger::Write("  LayeringViewer --selftest [目录]       运行自检（目录缺省为 exe 目录下的 selftest_tmp）");
    CLogger::Write("  LayeringViewer --batch 工作区.ini [选项]  不开界面：打开工作区并评估，打印地物列表");
    CLogger::Write("批处理选项：");
    CLogger::Write("  --gap 厘米        覆盖层间错位阈值        --area 平方米   覆盖立面最小面积");
    CLogger::Write("  --top 个数        打印前几个地物（缺省 20）");
    CLogger::Write("  --csv 路径        导出地物列表 CSV");
    CLogger::Write("  --window N        覆盖前后各 N 点         --probe 个数    抽查均匀分布的轨迹点");
    CLogger::Write("  --probe-at i,j,k  抽查指定的轨迹点序号    --probe-csv 路径 抽查结果写出");
    CLogger::Write("  --feature 编号    取该地物的全分辨率点并打印各来源点数");
}

i4 CProgram::RunSelfTest(const STOptions& theOptions)
{
    return CSelfTest::Run(theOptions.m_strWorkDir);
}

i4 CProgram::RunBatch(const STOptions& theOptions)
{
    // 入口检查：给出了工作区 ini
    if (theOptions.m_strIniPath.empty())
    {
        CLogger::Write("--batch 需要给出工作区 ini 文件");
        return 2;
    }
    CPipeline thePipeline;
    i4 i4LastPercent = -1;
    PROGRESSFN fnProgress = [&i4LastPercent](i4 i4Percent, const std::string& strStage) -> bool
    {
        if ((i4Percent / 5) != (i4LastPercent / 5))
        {
            CLogger::Write("进度 " + std::to_string(i4Percent) + "%  " + strStage);
            i4LastPercent = i4Percent;
        }
        return true;
    };
    const std::chrono::steady_clock::time_point tpStart = std::chrono::steady_clock::now();
    i4 i4Ret = thePipeline.Open(theOptions.m_strIniPath, fnProgress);
    const f8 f8OpenSeconds = std::chrono::duration<f8>(std::chrono::steady_clock::now() - tpStart).count();
    if (LV_OK != i4Ret)
    {
        std::string strText;
        CLvError::Text(i4Ret, strText);
        CLogger::Write("打开工作区失败：" + strText);
        return 1;
    }
    CLogger::Write("打开工作区耗时 " + STTextOp::Number(f8OpenSeconds, 1) + " s，峰值内存 "
        + STTextOp::Number(PeakMemoryMb(), 0) + " MB");

    // 阈值与最小面积：命令行给出时覆盖工作区配置
    const STWorkspaceConfig& theConfig = thePipeline.Config();
    const f8 f8GapM = (theOptions.m_f8GapCm >= 0.0) ? theOptions.m_f8GapCm / 100.0 : theConfig.m_f8GapM;
    const f8 f8MinArea = (theOptions.m_f8MinAreaM2 >= 0.0) ? theOptions.m_f8MinAreaM2 : theConfig.m_f8FacadeMinAreaM2;
    std::vector<STFeature> vecFeatures;
    i4Ret = thePipeline.Rebuild(f8GapM, f8MinArea, vecFeatures);
    if (LV_OK != i4Ret)
    {
        return 1;
    }
    if ((theOptions.m_f8GapCm >= 0.0) && (std::fabs(f8GapM - theConfig.m_f8GapM) > 1.0e-9))
    {
        STDiagnosticSummary theSummary;
        CLayeringAnalyzer::BuildDiagnostics(thePipeline.Result(), f8GapM, theSummary);
        std::vector<std::string> vecLines;
        CPipeline::FormatDiagnostics(theSummary, thePipeline.Result(), vecLines);
        for (const std::string& strLine : vecLines)
        {
            CLogger::Write(strLine);
        }
    }
    PrintFeatures(thePipeline, vecFeatures, theOptions.m_i4Top);
    i4 i4Exit = 0;
    if (!theOptions.m_strCsvPath.empty())
    {
        const i4 i4CsvRet = CPipeline::ExportCsv(theOptions.m_strCsvPath, vecFeatures, thePipeline.Result(),
            thePipeline.Trajectory(), f8GapM);
        CLogger::Write((LV_OK == i4CsvRet) ? "已导出 CSV：" + theOptions.m_strCsvPath
            : "CSV 导出失败：" + theOptions.m_strCsvPath);
        if (LV_OK != i4CsvRet)
        {
            i4Exit = 1;
        }
    }
    if (LV_OK != ProbeWindows(thePipeline, theOptions))
    {
        i4Exit = 1;
    }
    if ((theOptions.m_i4FeatureId >= 0) && (LV_OK != QueryFeature(thePipeline, vecFeatures, theOptions)))
    {
        i4Exit = 1;
    }
    CLogger::Write("批处理结束，峰值内存 " + STTextOp::Number(PeakMemoryMb(), 0) + " MB");
    return i4Exit;
}

void CProgram::PrintFeatures(const CPipeline& thePipeline, const std::vector<STFeature>& vecFeatures, i4 i4Top)
{
    // 地物总数与单元级计数
    const STAnalysisResult& theResult = thePipeline.Result();
    i4 i4Evaluable = 0;
    for (const STCellResult& theCell : theResult.m_vecCells)
    {
        if (theCell.m_theGap.m_i4SourceA >= 0)
        {
            ++i4Evaluable;
        }
    }
    CLogger::Write("来源 " + std::to_string(theResult.m_vecSources.size()) + " 个，单元结果 "
        + std::to_string(theResult.m_vecCells.size()) + " 个（可计算层间错位的 " + std::to_string(i4Evaluable)
        + " 个），立面片 " + std::to_string(theResult.m_vecPatches.size()) + " 个，地物 "
        + std::to_string(vecFeatures.size()) + " 个");

    // 前几个地物：编号、类别、层间错位、带符号错位、最大单元错位、最大厚度、来源对、面积、单元数、位置、采集时刻、轨迹点
    const i4 i4Print = (std::min<i4>)(i4Top, static_cast<i4>(vecFeatures.size()));
    CLogger::Write("编号 类别 层间错位cm 带符号错位cm 最大单元错位cm 最大厚度cm 来源对 面积m2 单元数 E N H 采集时刻(来源A/来源B) 轨迹点(来源A/来源B)");
    for (i4 i = 0; i < i4Print; ++i)
    {
        const STFeature& theFeature = vecFeatures[static_cast<size_t>(i)];
        const i4 i4SourceCount = static_cast<i4>(theResult.m_vecSources.size());
        const bool bHasPair = (theFeature.m_theGap.m_i4SourceA >= 0)
            && (theFeature.m_theGap.m_i4SourceA < i4SourceCount)
            && (theFeature.m_theGap.m_i4SourceB >= 0)
            && (theFeature.m_theGap.m_i4SourceB < i4SourceCount);
        const std::string strPair = bHasPair
            ? (theResult.m_vecSources[static_cast<size_t>(theFeature.m_theGap.m_i4SourceA)].m_strLabel
                + "/" + theResult.m_vecSources[static_cast<size_t>(theFeature.m_theGap.m_i4SourceB)].m_strLabel)
            : "-/-";
        const std::string strSigned = bHasPair
            ? CPipeline::SignedNumber(theFeature.m_theGap.m_f8Signed * 100.0, 2)
            : "-";
        CLogger::Write(std::to_string(theFeature.m_i4Id) + " "
            + ((ClassRoad == theFeature.m_emClass) ? "路面" : "建筑立面") + " "
            + STTextOp::Number(theFeature.m_theGap.m_f8Gap * 100.0, 2) + " "
            + strSigned + " "
            + STTextOp::Number(theFeature.m_f8MaxCellGap * 100.0, 2) + " "
            + STTextOp::Number(theFeature.m_f8MaxThick * 100.0, 2) + " "
            + strPair + " "
            + STTextOp::Number(theFeature.m_f8Area, 1) + " " + std::to_string(theFeature.m_i4CellCount) + " "
            + STTextOp::Number(theFeature.m_vec3dCenter.x(), 1) + " " + STTextOp::Number(theFeature.m_vec3dCenter.y(), 1) + " "
            + STTextOp::Number(theFeature.m_vec3dCenter.z(), 1) + " " + TimeText(theFeature, theFeature.m_theGap.m_i4SourceA)
            + "/" + TimeText(theFeature, theFeature.m_theGap.m_i4SourceB) + " "
            + EpochText(theFeature, theFeature.m_theGap.m_i4SourceA) + "/" + EpochText(theFeature, theFeature.m_theGap.m_i4SourceB));
    }
}

std::string CProgram::TimeText(const STFeature& theFeature, i4 i4Source)
{
    for (const STFeatureSource& theSource : theFeature.m_vecSources)
    {
        if (static_cast<i4>(theSource.m_u1Source) == i4Source)
        {
            return STTextOp::Number(theSource.m_f8TMed, 3);
        }
    }
    return "-";
}

std::string CProgram::EpochText(const STFeature& theFeature, i4 i4Source)
{
    for (const STFeatureSource& theSource : theFeature.m_vecSources)
    {
        if (static_cast<i4>(theSource.m_u1Source) == i4Source)
        {
            return (theSource.m_i4EpochIndex >= 0) ? std::to_string(theSource.m_i4EpochIndex) : "-";
        }
    }
    return "-";
}

i4 CProgram::ProbeWindows(const CPipeline& thePipeline, const STOptions& theOptions)
{
    // 抽查的轨迹点：--probe-at 给出的，加上 evenly 分布的 --probe 个
    std::vector<i4> vecIndex = theOptions.m_vecProbeAt;
    if (theOptions.m_i4ProbeCount > 0)
    {
        const i4 i4Count = thePipeline.Trajectory().Count();
        for (i4 i = 0; i < theOptions.m_i4ProbeCount; ++i)
        {
            const i4 i4Index = (theOptions.m_i4ProbeCount > 1)
                ? static_cast<i4>(static_cast<i8>(i) * static_cast<i8>(i4Count - 1)
                    / static_cast<i8>(theOptions.m_i4ProbeCount - 1))
                : 0;
            vecIndex.push_back((std::max<i4>)(0, (std::min<i4>)(i4Count - 1, i4Index)));
        }
    }
    if (vecIndex.empty())
    {
        return LV_OK;
    }
    const i4 i4N = (theOptions.m_i4WindowN >= 0) ? theOptions.m_i4WindowN : thePipeline.Config().m_i4WindowN;

    // 结果文件（UTF-8 带 BOM）：序号、时间窗起止、窗长、各来源点数
    const STAnalysisResult& theResult = thePipeline.Result();
    std::ofstream outFile;
    if (!theOptions.m_strProbeCsvPath.empty())
    {
        outFile.open(pathcodec::ToPath(theOptions.m_strProbeCsvPath), std::ios::binary | std::ios::trunc);
        if (!outFile.is_open())
        {
            CLogger::Write("无法写出轨迹点抽查 CSV：" + theOptions.m_strProbeCsvPath);
            return LV_ERR_IO;
        }
        const u1 arrBom[3] = {0xEF, 0xBB, 0xBF};
        outFile.write(reinterpret_cast<const char*>(arrBom), 3);
        std::string strHeader = "index,begin,end,ms";
        for (const STSourceConfig& theSource : theResult.m_vecSources)
        {
            strHeader += "," + theSource.m_strLabel;
        }
        outFile.write(strHeader.data(), static_cast<std::streamsize>(strHeader.size()));
        outFile.write("\r\n", 2);
        if (!outFile)
        {
            CLogger::Write("写入轨迹点抽查 CSV 失败：" + theOptions.m_strProbeCsvPath);
            return LV_ERR_IO;
        }
    }

    // 逐个查询并计时
    f8 f8TotalMs = 0.0;
    f8 f8MaxMs = 0.0;
    for (const i4 i4Index : vecIndex)
    {
        STWindowQuery theQuery;
        const std::chrono::steady_clock::time_point tpStart = std::chrono::steady_clock::now();
        const i4 i4Ret = thePipeline.QueryWindow(i4Index, i4N, theQuery);
        const f8 f8Ms = std::chrono::duration<f8, std::milli>(std::chrono::steady_clock::now() - tpStart).count();
        if (LV_OK != i4Ret)
        {
            return i4Ret;
        }
        f8TotalMs += f8Ms;
        f8MaxMs = (std::max<f8>)(f8MaxMs, f8Ms);
        std::string strLine = std::to_string(i4Index) + "," + STTextOp::Number(theQuery.m_f8Begin, 3) + ","
            + STTextOp::Number(theQuery.m_f8End, 3) + "," + STTextOp::Number((theQuery.m_f8End - theQuery.m_f8Begin) * 1000.0, 1);
        for (const i4 i4Count : theQuery.m_vecCounts)
        {
            strLine += "," + std::to_string(i4Count);
        }
        CLogger::Write("轨迹点 " + strLine + "  耗时 " + STTextOp::Number(f8Ms, 1) + " ms");
        if (outFile.is_open())
        {
            outFile.write(strLine.data(), static_cast<std::streamsize>(strLine.size()));
            outFile.write("\r\n", 2);
            if (!outFile)
            {
                CLogger::Write("写入轨迹点抽查 CSV 失败：" + theOptions.m_strProbeCsvPath);
                return LV_ERR_IO;
            }
        }
    }
    CLogger::Write("时间窗查询 " + std::to_string(vecIndex.size()) + " 次，平均 " + STTextOp::Number(f8TotalMs / static_cast<f8>(vecIndex.size()), 1)
        + " ms，最长 " + STTextOp::Number(f8MaxMs, 1) + " ms");
    return LV_OK;
}

i4 CProgram::QueryFeature(const CPipeline& thePipeline, const std::vector<STFeature>& vecFeatures,
                          const STOptions& theOptions)
{
    // 按编号找地物，取它的全分辨率点
    const STFeature* pFeature = NULL;
    for (const STFeature& theFeature : vecFeatures)
    {
        if (theFeature.m_i4Id == theOptions.m_i4FeatureId)
        {
            pFeature = &theFeature;
        }
    }
    if (NULL == pFeature)
    {
        CLogger::Write("没有编号为 " + std::to_string(theOptions.m_i4FeatureId) + " 的地物");
        return LV_ERR_NO_DATA;
    }
    STFeatureQuery theQuery;
    const std::chrono::steady_clock::time_point tpStart = std::chrono::steady_clock::now();
    const i4 i4Ret = thePipeline.QueryFeature(*pFeature, theQuery);
    if (LV_OK != i4Ret)
    {
        return i4Ret;
    }
    i4 i4Inlier = 0;
    for (const u1 u1Inlier : theQuery.m_vecInliers)
    {
        i4Inlier += u1Inlier;
    }
    std::string strText = "地物 " + std::to_string(pFeature->m_i4Id) + "：点 " + std::to_string(theQuery.m_vecPoints.size())
        + " 个，内点 " + std::to_string(i4Inlier) + " 个；各来源 ";
    for (const i4 i4Count : theQuery.m_vecCounts)
    {
        strText += std::to_string(i4Count) + " / ";
    }
    CLogger::Write(strText + "耗时 " + STTextOp::Number(
        std::chrono::duration<f8, std::milli>(std::chrono::steady_clock::now() - tpStart).count(), 1) + " ms");
    if (theQuery.m_bHasExact)
    {
        const STAnalysisResult& theResult = thePipeline.Result();
        const i4 i4SrcCount = static_cast<i4>(theResult.m_vecSources.size());
        const i4 i4A = theQuery.m_theExactGap.m_i4SourceA;
        const i4 i4B = theQuery.m_theExactGap.m_i4SourceB;
        const std::string strPair = ((i4A >= 0) && (i4A < i4SrcCount) && (i4B >= 0) && (i4B < i4SrcCount))
            ? (theResult.m_vecSources[static_cast<size_t>(i4A)].m_strLabel + "/"
                + theResult.m_vecSources[static_cast<size_t>(i4B)].m_strLabel)
            : "-/-";
        std::string strExact = "  全分辨率精算：层间错位 "
            + STTextOp::Number(theQuery.m_theExactGap.m_f8Gap * 100.0, 2) + " cm（带符号 "
            + CPipeline::SignedNumber(theQuery.m_theExactGap.m_f8Signed * 100.0, 2) + " cm，来源对 "
            + strPair + "，抽样评估 " + STTextOp::Number(pFeature->m_theGap.m_f8Gap * 100.0, 2) + " cm）；精算厚度";
        for (i4 i = 0; i < i4SrcCount; ++i)
        {
            const f8 f8Thick = (static_cast<size_t>(i) < theQuery.m_vecExactThick.size())
                ? theQuery.m_vecExactThick[static_cast<size_t>(i)] : std::numeric_limits<f8>::quiet_NaN();
            if (std::isfinite(f8Thick))
            {
                strExact += " " + theResult.m_vecSources[static_cast<size_t>(i)].m_strLabel + "="
                    + STTextOp::Number(f8Thick * 100.0, 2) + "cm";
            }
        }
        CLogger::Write(strExact);
    }
    return LV_OK;
}

i4 CProgram::RunGui(i4 i4Argc, char* arrArgv[], const STOptions& theOptions)
{
    QApplication theApp(i4Argc, arrArgv);

    // 3D 视图需要深度缓冲
    QSurfaceFormat theFormat;
    theFormat.setDepthBufferSize(24);
    QSurfaceFormat::setDefaultFormat(theFormat);
    CMainWindow theWindow;
    theWindow.show();
    if (!theOptions.m_strIniPath.empty())
    {
        theWindow.OpenWorkspace(theOptions.m_strIniPath);
    }
    return static_cast<i4>(theApp.exec());
}

f8 CProgram::PeakMemoryMb()
{
    PROCESS_MEMORY_COUNTERS theCounters = {};
    if (GetProcessMemoryInfo(GetCurrentProcess(), &theCounters, static_cast<DWORD>(sizeof(theCounters))))
    {
        return static_cast<f8>(theCounters.PeakWorkingSetSize) / (1024.0 * 1024.0);
    }
    return 0.0;
}
