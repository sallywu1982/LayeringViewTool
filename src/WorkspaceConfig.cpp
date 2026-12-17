/*
* Copyright (c) 2026, 武汉际上导航科技有限公司
* All rights reserved.
*
* 文件名称：WorkspaceConfig.cpp
* 文件标识：见 WorkspaceConfig.h
* 摘    要：工作区配置（ini）的读取与校验。
*
* 当前版本：1.0
* 作    者：wusha
* 完成日期：2026年11月27日
*/

#include "WorkspaceConfig.h"
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include "LayeringError.h"
#include "Logger.h"
#include "PathCodec.h"

i4 CWorkspaceConfig::Load(const std::string& strIniPath, STWorkspaceConfig& theConfig)
{
    // 入口检查：ini 路径非空
    theConfig = STWorkspaceConfig();
    const std::filesystem::path pathIni = pathcodec::ToPath(strIniPath);
    if (pathIni.empty())
    {
        CLogger::Write("工作区配置：未指定 ini 文件");
        return LV_ERR_CONFIG;
    }

    // 读入文件内容。ini 为 UTF-8（带或不带 BOM）时原样交给 SimpleIni；
    // 不是合法 UTF-8 时按系统 ANSI 代码页转成 UTF-8（记事本按“ANSI”保存的文件）
    std::string strData;
    if ((LV_OK != ReadBytes(strIniPath, strData)) || !NormalizeEncoding(strData))
    {
        CLogger::Write("工作区配置：无法打开 " + strIniPath);
        return LV_ERR_CONFIG;
    }
    CSimpleIniA theIni;
    theIni.SetUnicode();
    theIni.SetMultiKey(true);
    if (theIni.LoadData(strData) < 0)
    {
        CLogger::Write("工作区配置：无法解析 " + strIniPath);
        return LV_ERR_CONFIG;
    }

    // 相对路径按 ini 所在目录解析
    std::error_code theError;
    const std::filesystem::path pathAbs = std::filesystem::absolute(pathIni, theError).lexically_normal();
    CWorkspaceConfig theReader;
    theReader.m_pIni = &theIni;
    theReader.m_pConfig = &theConfig;
    theConfig.m_strIniPath = pathAbs.u8string();
    i4 i4Ret = theReader.ReadWorkspace(pathAbs.parent_path());
    if (LV_OK == i4Ret)
    {
        i4Ret = theReader.ReadParameters();
    }
    if (LV_OK == i4Ret)
    {
        i4Ret = theReader.ReadSources(pathAbs.parent_path());
    }
    return i4Ret;
}

i4 CWorkspaceConfig::ReadBytes(const std::string& strPath, std::string& strBytes)
{
    strBytes.clear();
    std::ifstream inFile(pathcodec::ToPath(strPath), std::ios::binary);
    if (!inFile.is_open())
    {
        return LV_ERR_IO;
    }
    inFile.seekg(0, std::ios::end);
    const std::streamoff nSize = inFile.tellg();
    inFile.seekg(0, std::ios::beg);
    if (nSize < 0)
    {
        return LV_ERR_IO;
    }
    strBytes.resize(static_cast<size_t>(nSize));
    if (nSize > 0)
    {
        inFile.read(&strBytes[0], nSize);
        strBytes.resize(static_cast<size_t>(inFile.gcount()));
    }
    return LV_OK;
}

bool CWorkspaceConfig::NormalizeEncoding(std::string& strText)
{
    // 入口检查：空文件或合法 UTF-8（含带 BOM 的）原样通过
    if (strText.empty())
    {
        return true;
    }
    const i4 i4Length = static_cast<i4>(strText.size());
    if (MultiByteToWideChar(CP_UTF8, MB_ERR_INVALID_CHARS, strText.data(), i4Length, NULL, 0) > 0)
    {
        return true;
    }

    // 含非法 UTF-8 序列：按系统 ANSI 代码页解码，再编码成 UTF-8
    const i4 i4Wide = MultiByteToWideChar(CP_ACP, 0, strText.data(), i4Length, NULL, 0);
    if (i4Wide <= 0)
    {
        return false;
    }
    std::wstring strWide(static_cast<size_t>(i4Wide), L'\0');
    MultiByteToWideChar(CP_ACP, 0, strText.data(), i4Length, &strWide[0], i4Wide);
    const i4 i4Utf8 = WideCharToMultiByte(CP_UTF8, 0, strWide.data(), i4Wide, NULL, 0, NULL, NULL);
    if (i4Utf8 <= 0)
    {
        return false;
    }
    std::string strUtf8(static_cast<size_t>(i4Utf8), '\0');
    WideCharToMultiByte(CP_UTF8, 0, strWide.data(), i4Wide, &strUtf8[0], i4Utf8, NULL, NULL);
    strText.swap(strUtf8);
    return true;
}

std::string CWorkspaceConfig::TimeIndexPath(const STWorkspaceConfig& theConfig, const std::string& strLasPath)
{
    const std::filesystem::path pathLas = pathcodec::ToPath(strLasPath);
    char arrHash[16] = {};
    std::snprintf(arrHash, sizeof(arrHash), "%08x", Hash32(strLasPath));
    const std::string strName = pathLas.filename().u8string() + "-" + arrHash + ".lti";
    return JoinPath(theConfig.m_strCacheDir, strName);
}

std::string CWorkspaceConfig::AnalysisPath(const STWorkspaceConfig& theConfig)
{
    return JoinPath(theConfig.m_strCacheDir, "analysis.bin");
}

i4 CWorkspaceConfig::ReadWorkspace(const std::filesystem::path& pathIniDir)
{
    // POS 文件：必填，且须存在
    const char* pPos = m_pIni->GetValue("Workspace", "PosPath", NULL);
    if ((NULL == pPos) || ('\0' == *pPos))
    {
        CLogger::Write("工作区配置：缺少 [Workspace] PosPath");
        return LV_ERR_CONFIG;
    }
    m_pConfig->m_strPosPath = ResolvePath(pPos, pathIniDir);
    std::error_code theError;
    if (!std::filesystem::is_regular_file(pathcodec::ToPath(m_pConfig->m_strPosPath), theError))
    {
        CLogger::Write("工作区配置：POS 文件不存在：" + m_pConfig->m_strPosPath);
        return LV_ERR_CONFIG;
    }

    // 缓存目录：缺省为 ini 目录下的 cache
    m_pConfig->m_strCacheDir = ResolvePath(m_pIni->GetValue("Workspace", "CacheDir", "cache"), pathIniDir);
    return LV_OK;
}

i4 CWorkspaceConfig::ReadParameters()
{
    // 各参数：缺省值与取值范围集中定义在 STParamLimits（见详细设计 11.2）
    f8 f8Value = 0.0;
    if (ReadNumber("GapCm", STParamLimits::f8GapCmDefault, STParamLimits::f8GapCmMin,
        STParamLimits::f8GapCmMax, f8Value) < 0)
    {
        return LV_ERR_CONFIG;
    }
    m_pConfig->m_f8GapM = f8Value / 100.0;
    if (ReadNumber("RansacTolCm", STParamLimits::f8RansacTolCmDefault, STParamLimits::f8RansacTolCmMin,
        STParamLimits::f8RansacTolCmMax, f8Value) < 0)
    {
        return LV_ERR_CONFIG;
    }
    m_pConfig->m_f8RansacTolM = f8Value / 100.0;
    if (ReadNumber("FacadeMinAreaM2", STParamLimits::f8FacadeMinAreaDefault, STParamLimits::f8FacadeMinAreaMin,
        STParamLimits::f8FacadeMinAreaMax, f8Value) < 0)
    {
        return LV_ERR_CONFIG;
    }
    m_pConfig->m_f8FacadeMinAreaM2 = f8Value;

    // 单元边长：1、2、4、8（地面柱按 4 个单元见方）
    if (ReadNumber("CellM", 1.0, 1.0, 8.0, f8Value) < 0)
    {
        return LV_ERR_CONFIG;
    }
    i4 i4Cell = 0;
    if (std::fabs(f8Value - std::floor(f8Value + 0.5)) <= f8Epsilon)
    {
        i4Cell = static_cast<i4>(std::lround(f8Value));
    }
    switch (i4Cell)
    {
    case 1:
    case 2:
    case 4:
    case 8:
        m_pConfig->m_f8CellM = static_cast<f8>(i4Cell);
        break;
    default:
        CLogger::Write("工作区配置：[Workspace] CellM 只能取 1、2、4、8");
        return LV_ERR_CONFIG;
    }

    // 每（单元，来源）抽样点数：32、64、128（缺省 32；改动须重扫）
    if (ReadNumber("SamplesPerCell", static_cast<f8>(i4SamplesPerRow), 32.0, 128.0, f8Value) < 0)
    {
        return LV_ERR_CONFIG;
    }
    i4 i4Samples = 0;
    if (std::fabs(f8Value - std::floor(f8Value + 0.5)) <= f8Epsilon)
    {
        i4Samples = static_cast<i4>(std::lround(f8Value));
    }
    switch (i4Samples)
    {
    case 32:
    case 64:
    case 128:
        m_pConfig->m_i4SamplesPerCell = i4Samples;
        break;
    default:
        CLogger::Write("工作区配置：[Workspace] SamplesPerCell 只能取 32、64、128");
        return LV_ERR_CONFIG;
    }

    // 轨迹窗口：0~500 的整数
    if (ReadNumber("WindowN", static_cast<f8>(STParamLimits::i4WindowNDefault),
        static_cast<f8>(STParamLimits::i4WindowNMin), static_cast<f8>(STParamLimits::i4WindowNMax), f8Value) < 0)
    {
        return LV_ERR_CONFIG;
    }
    if (std::fabs(f8Value - std::floor(f8Value + 0.5)) > f8Epsilon)
    {
        CLogger::Write("工作区配置：[Workspace] WindowN 须为整数");
        return LV_ERR_CONFIG;
    }
    m_pConfig->m_i4WindowN = static_cast<i4>(std::lround(f8Value));

    // 投影参数：中央经线（度，缺省 114）与东向加常数（m，缺省 500000）
    if (ReadNumber("CentralMeridian", STParamLimits::f8CentralMeridianDefault,
        STParamLimits::f8CentralMeridianMin, STParamLimits::f8CentralMeridianMax, f8Value) < 0)
    {
        return LV_ERR_CONFIG;
    }
    m_pConfig->m_f8CentralMeridianDeg = f8Value;
    if (ReadNumber("FalseEasting", STParamLimits::f8FalseEastingDefault,
        STParamLimits::f8FalseEastingMin, STParamLimits::f8FalseEastingMax, f8Value) < 0)
    {
        return LV_ERR_CONFIG;
    }
    m_pConfig->m_f8FalseEastingM = f8Value;
    return LV_OK;
}

bool CWorkspaceConfig::ParseSourceSpec(const std::string& strRawValue, const std::filesystem::path& pathBaseDir,
                                       STSourceConfig& theSource, std::string& strError)
{
    strError.clear();
    theSource.m_strLasPath.clear();
    theSource.m_u1FilterField = SourceFilterNone;
    theSource.m_i4FilterValue = 0;

    auto fnTrim = [](const std::string& strIn) -> std::string
    {
        size_t u4Begin = 0;
        while ((u4Begin < strIn.size()) && (0 != std::isspace(static_cast<unsigned char>(strIn[u4Begin]))))
        {
            ++u4Begin;
        }
        size_t u4End = strIn.size();
        while ((u4End > u4Begin) && (0 != std::isspace(static_cast<unsigned char>(strIn[u4End - 1]))))
        {
            --u4End;
        }
        return strIn.substr(u4Begin, u4End - u4Begin);
    };

    const std::string strTrimmed = fnTrim(strRawValue);
    if (strTrimmed.empty())
    {
        strError = "LAS 路径为空";
        return false;
    }

    // Windows 合法路径不含 '?' 与 '|'，以此拆分可选的字段过滤后缀
    const size_t u4Sep = strTrimmed.find_first_of("?|");
    const std::string strPathPart = fnTrim((std::string::npos == u4Sep) ? strTrimmed : strTrimmed.substr(0, u4Sep));
    if (strPathPart.empty())
    {
        strError = "LAS 路径为空";
        return false;
    }
    if (pathBaseDir.empty())
    {
        theSource.m_strLasPath = pathcodec::ToPath(strPathPart).lexically_normal().u8string();
    }
    else
    {
        theSource.m_strLasPath = ResolvePath(strPathPart, pathBaseDir);
    }
    if (std::string::npos == u4Sep)
    {
        return true;
    }

    const std::string strFilterPart = fnTrim(strTrimmed.substr(u4Sep + 1));
    const size_t u4Eq = strFilterPart.find('=');
    if ((std::string::npos == u4Eq) || (0 == u4Eq) || (u4Eq + 1 >= strFilterPart.size()))
    {
        strError = "字段过滤格式非法（应为 ?PointSourceID=<整数> 或 ?UserData=<整数>）：" + strFilterPart;
        return false;
    }
    std::string strField = fnTrim(strFilterPart.substr(0, u4Eq));
    const std::string strVal = fnTrim(strFilterPart.substr(u4Eq + 1));
    for (size_t k = 0; k < strField.size(); ++k)
    {
        strField[k] = static_cast<char>(std::tolower(static_cast<unsigned char>(strField[k])));
    }

    i4 i4MaxVal = 0;
    if (("pointsourceid" == strField) || ("psid" == strField))
    {
        theSource.m_u1FilterField = SourceFilterPointSourceId;
        i4MaxVal = 65535;
    }
    else if ("userdata" == strField)
    {
        theSource.m_u1FilterField = SourceFilterUserData;
        i4MaxVal = 255;
    }
    else
    {
        strError = "不支持的 LAS 过滤字段（仅支持 PointSourceID/psid 或 UserData）：" + strField;
        return false;
    }

    if (strVal.empty())
    {
        strError = "过滤字段缺少数值";
        return false;
    }
    i4 i4Parsed = 0;
    for (size_t k = 0; k < strVal.size(); ++k)
    {
        if (0 == std::isdigit(static_cast<unsigned char>(strVal[k])))
        {
            strError = "过滤字段取值须为非负整数：" + strVal;
            return false;
        }
        i4Parsed = i4Parsed * 10 + (strVal[k] - '0');
        if (i4Parsed > i4MaxVal)
        {
            strError = "过滤字段取值超出范围（0~" + std::to_string(i4MaxVal) + "）：" + strVal;
            return false;
        }
    }
    theSource.m_i4FilterValue = i4Parsed;
    return true;
}

i4 CWorkspaceConfig::ReadSources(const std::filesystem::path& pathIniDir)
{
    // [Sources] 节：标签为键、LAS 路径（可带 ?PointSourceID=n / ?UserData=n）为值，按顺序编来源序号
    const CSimpleIniA::TKeyVal* pSection = m_pIni->GetSection("Sources");
    if (NULL == pSection)
    {
        CLogger::Write("工作区配置：缺少 [Sources] 节");
        return LV_ERR_CONFIG;
    }
    for (const CSimpleIniA::TKeyVal::value_type& thePair : *pSection)
    {
        // 入口检查：条数不超过 16
        if (m_pConfig->m_vecSources.size() >= static_cast<size_t>(i4MaxSources))
        {
            CLogger::Write("工作区配置：[Sources] 的条目超过 16 条");
            return LV_ERR_CONFIG;
        }
        STSourceConfig theSource;
        theSource.m_strLabel = thePair.first.pItem;
        const char* pValue = thePair.second;
        std::string strParseErr;
        if (!ParseSourceSpec((NULL != pValue) ? pValue : "", pathIniDir, theSource, strParseErr))
        {
            CLogger::Write("工作区配置：来源 " + theSource.m_strLabel + " 配置非法：" + strParseErr);
            return LV_ERR_CONFIG;
        }
        ParseLabel(theSource.m_strLabel, theSource);

        // LAS 须存在；标签不得重复
        std::error_code theError;
        if (theSource.m_strLasPath.empty()
            || !std::filesystem::is_regular_file(pathcodec::ToPath(theSource.m_strLasPath), theError))
        {
            CLogger::Write("工作区配置：LAS 文件不存在：" + theSource.m_strLasPath);
            return LV_ERR_CONFIG;
        }
        auto fnEqualIgnoreCase = [](const std::string& strA, const std::string& strB) -> bool
        {
            if (strA.size() != strB.size())
            {
                return false;
            }
            for (size_t k = 0; k < strA.size(); ++k)
            {
                if (std::tolower(static_cast<unsigned char>(strA[k]))
                    != std::tolower(static_cast<unsigned char>(strB[k])))
                {
                    return false;
                }
            }
            return true;
        };
        for (const STSourceConfig& theOld : m_pConfig->m_vecSources)
        {
            if (fnEqualIgnoreCase(theOld.m_strLabel, theSource.m_strLabel))
            {
                CLogger::Write("工作区配置：来源标签重复：" + theSource.m_strLabel);
                return LV_ERR_CONFIG;
            }
        }
        m_pConfig->m_vecSources.push_back(theSource);
    }
    if (m_pConfig->m_vecSources.empty())
    {
        CLogger::Write("工作区配置：[Sources] 节没有任何条目");
        return LV_ERR_CONFIG;
    }
    return LV_OK;
}

i4 CWorkspaceConfig::ReadNumber(const char* pKey, f8 f8Default, f8 f8Min, f8 f8Max, f8& f8Value)
{
    f8Value = f8Default;
    const char* pText = m_pIni->GetValue("Workspace", pKey, NULL);
    if (NULL == pText)
    {
        return 0;
    }

    // 整个键值须是一个合法数字（允许首尾空白），且在取值范围内
    char* pEnd = NULL;
    const f8 f8Parsed = std::strtod(pText, &pEnd);
    bool bOk = (pEnd != pText) && std::isfinite(f8Parsed);
    while (bOk && ('\0' != *pEnd))
    {
        if (0 == std::isspace(static_cast<unsigned char>(*pEnd)))
        {
            bOk = false;
        }
        else
        {
            ++pEnd;
        }
    }
    if (!bOk || (f8Parsed < f8Min) || (f8Parsed > f8Max))
    {
        CLogger::Write(std::string("工作区配置：[Workspace] ") + pKey + " 的值非法：" + pText);
        return -1;
    }
    f8Value = f8Parsed;
    return 0;
}

std::string CWorkspaceConfig::ResolvePath(const std::string& strText, const std::filesystem::path& pathIniDir)
{
    if (strText.empty())
    {
        return std::string();
    }
    std::filesystem::path pathValue = pathcodec::ToPath(strText);
    if (!pathValue.is_absolute())
    {
        pathValue = pathIniDir / pathValue;
    }
    return pathValue.lexically_normal().u8string();
}

void CWorkspaceConfig::ParseLabel(const std::string& strLabel, STSourceConfig& theSource)
{
    theSource.m_i4LidarNo = -1;
    theSource.m_strDirection.clear();
    const size_t u4Size = strLabel.size();

    // 形如 L<k>-go、L<k>-back（不区分大小写）
    if ((u4Size < 5) || ('L' != std::toupper(static_cast<unsigned char>(strLabel[0]))))
    {
        return;
    }
    size_t u4Pos = 1;
    i4 i4Number = 0;
    while ((u4Pos < u4Size) && std::isdigit(static_cast<unsigned char>(strLabel[u4Pos])))
    {
        i4Number = i4Number * 10 + (strLabel[u4Pos] - '0');
        if (i4Number > 1000000)
        {
            return;
        }
        ++u4Pos;
    }
    if ((0 == i4Number) || (u4Pos >= u4Size) || ('-' != strLabel[u4Pos]))
    {
        return;
    }
    std::string strDirection = strLabel.substr(u4Pos + 1);
    for (i4 i = 0; i < static_cast<i4>(strDirection.size()); ++i)
    {
        strDirection[static_cast<size_t>(i)] = static_cast<char>(
            std::tolower(static_cast<unsigned char>(strDirection[static_cast<size_t>(i)])));
    }
    if ("go" == strDirection)
    {
        theSource.m_i4LidarNo = i4Number;
        theSource.m_strDirection = "go";
    }
    else if ("back" == strDirection)
    {
        theSource.m_i4LidarNo = i4Number;
        theSource.m_strDirection = "back";
    }
}

u4 CWorkspaceConfig::Hash32(const std::string& strText)
{
    // 32 位 FNV-1a
    u4 u4Hash = 2166136261U;
    for (i4 i = 0; i < static_cast<i4>(strText.size()); ++i)
    {
        u4Hash ^= static_cast<u1>(strText[static_cast<size_t>(i)]);
        u4Hash *= 16777619U;
    }
    return u4Hash;
}

std::string CWorkspaceConfig::JoinPath(const std::string& strDir, const std::string& strName)
{
    return (pathcodec::ToPath(strDir) / pathcodec::ToPath(strName)).lexically_normal().u8string();
}
