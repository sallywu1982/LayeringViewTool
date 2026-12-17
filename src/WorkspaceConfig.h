/*
* Copyright (c) 2026, 武汉际上导航科技有限公司
* All rights reserved.
*
* 文件名称：WorkspaceConfig.h
* 文件标识：见《分层可视化工具详细设计_2026-11-26.md》第 11 章
* 摘    要：工作区配置（ini）：POS 文件、缓存目录、各项参数与各来源的 LAS。
*           相对路径按 ini 所在目录解析；所有路径在内存中一律为 UTF-8 字节的窄字符串，
*           文件读写时经 pathcodec::ToPath 转成宽路径。
*
* 当前版本：1.0
* 作    者：wusha
* 完成日期：2026年11月27日
*/

#ifndef WORKSPACE_CONFIG_H
#define WORKSPACE_CONFIG_H

#include <filesystem>
#include <string>
#include <vector>
#include "LayeringTypes.h"
#include "SimpleIni.h"

// 工作区参数的缺省值与合法范围（配置解析、主窗口与新建对话框共用，避免各处口径不一致）
struct STParamLimits
{
    static constexpr f8 f8GapCmDefault = 10.0;
    static constexpr f8 f8GapCmMin = 0.0;
    static constexpr f8 f8GapCmMax = 1000.0;

    static constexpr f8 f8RansacTolCmDefault = 5.0;
    static constexpr f8 f8RansacTolCmMin = 0.5;
    static constexpr f8 f8RansacTolCmMax = 50.0;

    static constexpr f8 f8FacadeMinAreaDefault = 10.0;
    static constexpr f8 f8FacadeMinAreaMin = 0.0;
    static constexpr f8 f8FacadeMinAreaMax = 10000.0;

    static constexpr i4 i4WindowNDefault = 1;
    static constexpr i4 i4WindowNMin = 0;
    static constexpr i4 i4WindowNMax = 500;

    static constexpr f8 f8CentralMeridianDefault = 114.0;
    static constexpr f8 f8CentralMeridianMin = -180.0;
    static constexpr f8 f8CentralMeridianMax = 180.0;

    static constexpr f8 f8FalseEastingDefault = 500000.0;
    static constexpr f8 f8FalseEastingMin = 0.0;
    static constexpr f8 f8FalseEastingMax = 100000000.0;
};

// 单份合并 LAS 按点记录字段拆分来源的过滤方式
enum ENUM_SOURCE_FILTER : u1
{
    SourceFilterNone = 0,               // 不过滤（整份 LAS 作为一个来源）
    SourceFilterPointSourceId = 1,      // 按 LAS PointSourceID（0~65535）过滤
    SourceFilterUserData = 2,           // 按 LAS UserData（0~255）过滤
};

// 一个来源：一份 LAS 文件（可选按点记录字段过滤）
struct STSourceConfig
{
    std::string m_strLabel;             // 标签，如 "L1-go"
    std::string m_strLasPath;           // LAS 路径（UTF-8 字节的窄字符串，I/O 时经 pathcodec::ToPath）
    i4 m_i4LidarNo = -1;                // 从标签解析出的雷达号："L<k>-go"/"L<k>-back" 取 k，其余为 -1
    std::string m_strDirection;         // 从标签解析出的方向："go" 或 "back"，其余为空
    u1 m_u1FilterField = SourceFilterNone;  // 字段过滤方式（ENUM_SOURCE_FILTER）
    i4 m_i4FilterValue = 0;             // 过滤字段的目标整数值

    // 判断一个 LAS 点是否属于本来源
    bool MatchPoint(const STLasPoint& thePoint) const
    {
        if (SourceFilterNone == m_u1FilterField)
        {
            return true;
        }
        if (SourceFilterPointSourceId == m_u1FilterField)
        {
            return static_cast<i4>(thePoint.m_u2PointSourceId) == m_i4FilterValue;
        }
        if (SourceFilterUserData == m_u1FilterField)
        {
            return static_cast<i4>(thePoint.m_u1UserData) == m_i4FilterValue;
        }
        return false;
    }

    // 过滤条件的可读说明（无过滤时返回空串）
    std::string FilterText() const
    {
        if (SourceFilterPointSourceId == m_u1FilterField)
        {
            return "PointSourceID=" + std::to_string(m_i4FilterValue);
        }
        if (SourceFilterUserData == m_u1FilterField)
        {
            return "UserData=" + std::to_string(m_i4FilterValue);
        }
        return std::string();
    }
};

// 工作区配置
struct STWorkspaceConfig
{
    std::string m_strIniPath;           // ini 文件路径（UTF-8 字节）
    std::string m_strPosPath;           // POS 文件路径
    std::string m_strCacheDir;          // 缓存目录（已解析为绝对路径）
    f8 m_f8GapM = STParamLimits::f8GapCmDefault / 100.0;                // 层间错位阈值（m），缺省 0.10
    f8 m_f8RansacTolM = STParamLimits::f8RansacTolCmDefault / 100.0;    // RANSAC 内点距离（m），缺省 0.05
    f8 m_f8FacadeMinAreaM2 = STParamLimits::f8FacadeMinAreaDefault;     // 立面最小面积（m2），缺省 10
    f8 m_f8CellM = 1.0;                 // 单元边长（m），缺省 1.0
    i4 m_i4SamplesPerCell = i4SamplesPerRow; // 每（单元，来源）保留的样本数，允许 32/64/128，缺省 32
    i4 m_i4WindowN = STParamLimits::i4WindowNDefault;                   // 轨迹窗口：前后各 N 个轨迹点，缺省 1
    f8 m_f8CentralMeridianDeg = STParamLimits::f8CentralMeridianDefault;// 高斯/横轴墨卡托投影中央经线（度），缺省 114
    f8 m_f8FalseEastingM = STParamLimits::f8FalseEastingDefault;        // 投影东向加常数（m），缺省 500000
    std::vector<STSourceConfig> m_vecSources;   // 各来源
};

class CWorkspaceConfig
{
public:
    /*
    功能介绍：读取并校验工作区配置（ini）
    函数输入参数：strIniPath - ini 文件路径（UTF-8 字节）
    函数输出参数：theConfig - 配置内容（出错时不可用，原因写入日志）
    函数返回值：i4 错误码，0 成功；ini 打不开、必填项缺失或键值非法返回 LV_ERR_CONFIG
    */
    static i4 Load(const std::string& strIniPath, STWorkspaceConfig& theConfig);

    /*
    功能介绍：解析 [Sources] 中的来源条目文本：支持普通 LAS 路径，以及附带 "?PointSourceID=<n>"
              （简写 "?psid=<n>"）或 "?UserData=<n>"（亦兼容 "|" 分隔）的合并 LAS 字段过滤语法
    函数输入参数：strRawValue - 条目右侧原始文本（UTF-8 字节）
                  pathBaseDir - 相对路径的基准目录（为空时不作相对路径拼接）
    函数输出参数：theSource   - 填入规范化 m_strLasPath、m_u1FilterField、m_i4FilterValue
                  strError    - 失败时的可读原因
    函数返回值：语法合法返回 true
    */
    static bool ParseSourceSpec(const std::string& strRawValue, const std::filesystem::path& pathBaseDir,
                                STSourceConfig& theSource, std::string& strError);

    /*
    功能介绍：求一份 LAS 的时间索引缓存文件路径：<缓存目录>/<LAS 文件名>-<路径散列>.lti
              （不同目录下同名的 LAS 靠路径散列区分）
    函数输入参数：theConfig  - 工作区配置
                  strLasPath - LAS 路径（UTF-8 字节）
    函数返回值：缓存文件路径（UTF-8 字节）
    */
    static std::string TimeIndexPath(const STWorkspaceConfig& theConfig, const std::string& strLasPath);

    /*
    功能介绍：求评估结果缓存文件路径：<缓存目录>/analysis.bin
    函数输入参数：theConfig - 工作区配置
    函数返回值：缓存文件路径（UTF-8 字节）
    */
    static std::string AnalysisPath(const STWorkspaceConfig& theConfig);

private:
    /*
    功能介绍：读取 [Workspace] 节里的文件路径：PosPath（必填）、CacheDir（缺省 cache）
    函数输入参数：pathIniDir - ini 所在目录（相对路径的基准）
    函数返回值：i4 错误码，0 成功，负值失败
    */
    i4 ReadWorkspace(const std::filesystem::path& pathIniDir);

    /*
    功能介绍：读取 [Workspace] 节里的参数：GapCm、RansacTolCm、FacadeMinAreaM2、CellM、WindowN
    函数返回值：i4 错误码，0 成功，负值失败
    */
    i4 ReadParameters();

    /*
    功能介绍：读取 [Sources] 节：标签为键、LAS 路径为值；检查条数、文件是否存在、标签是否重复
    函数输入参数：pathIniDir - ini 所在目录
    函数返回值：i4 错误码，0 成功，负值失败
    */
    i4 ReadSources(const std::filesystem::path& pathIniDir);

    /*
    功能介绍：读取 [Workspace] 节的一个数值键：缺省值、是否为合法数字、取值范围
    函数输入参数：pKey      - 键名
                  f8Default - 键缺失时的缺省值
                  f8Min、f8Max - 取值范围（闭区间）
    函数输出参数：f8Value - 读到的值
    函数返回值：0 成功；键值不是合法数字或超出范围返回 -1
    */
    i4 ReadNumber(const char* pKey, f8 f8Default, f8 f8Min, f8 f8Max, f8& f8Value);

    /*
    功能介绍：把配置里的路径解析成绝对路径（相对路径按 ini 所在目录）
    函数输入参数：strText    - 配置里的路径文本
                  pathIniDir - ini 所在目录
    函数返回值：绝对路径（UTF-8 字节）
    */
    static std::string ResolvePath(const std::string& strText, const std::filesystem::path& pathIniDir);

    /*
    功能介绍：从标签解析雷达号与方向（只识别 "L<k>-go"、"L<k>-back"，不区分大小写）
    函数输入参数：strLabel - 标签
    函数输出参数：theSource - m_i4LidarNo、m_strDirection
    */
    static void ParseLabel(const std::string& strLabel, STSourceConfig& theSource);

    /*
    功能介绍：按宽路径读入整个文件的字节
    函数输入参数：strPath - 文件路径（UTF-8 字节）
    函数输出参数：strBytes - 内容
    函数返回值：0 成功；打不开文件返回 LV_ERR_IO
    */
    static i4 ReadBytes(const std::string& strPath, std::string& strBytes);

    /*
    功能介绍：统一文本的编码：已是合法 UTF-8 的不动；否则按系统 ANSI 代码页转成 UTF-8
    函数输出参数：strText - 文本（必要时被替换）
    函数返回值：转换成功返回 true
    */
    static bool NormalizeEncoding(std::string& strText);

    /*
    功能介绍：求字符串的 32 位 FNV-1a 散列（缓存文件名里区分同名 LAS 用）
    函数输入参数：strText - 字符串
    函数返回值：散列值
    */
    static u4 Hash32(const std::string& strText);

    /*
    功能介绍：把目录与文件名拼成一个路径
    函数输入参数：strDir  - 目录（UTF-8 字节）
                  strName - 文件名（UTF-8 字节）
    函数返回值：拼成的路径（UTF-8 字节）
    */
    static std::string JoinPath(const std::string& strDir, const std::string& strName);

    static constexpr f8 f8Epsilon = 1.0e-9;        // 整数判断用的容差（CellM、WindowN 须为整数）

    CSimpleIniA* m_pIni = NULL;         // Load 期间指向正在读取的 ini
    STWorkspaceConfig* m_pConfig = NULL;    // Load 期间指向正在填充的配置
};

#endif // WORKSPACE_CONFIG_H
