/*
* Copyright (c) 2026, 武汉际上导航科技有限公司
* All rights reserved.
*
* 文件名称：PosTrajectory.h
* 文件标识：见《分层可视化工具详细设计_2026-11-26.md》第 3 章
* 摘    要：POS 轨迹：读取 11 列文本、ECEF 投影到 ENH 格网、按时间查历元、
*           GPS 周/秒换算北京时间。
*
* 当前版本：1.0
* 作    者：wusha
* 完成日期：2026年11月27日
*/

#ifndef POS_TRAJECTORY_H
#define POS_TRAJECTORY_H

#include <string>
#include <vector>
#include "LayeringTypes.h"

// 一个历元（轨迹点）
struct STEpoch
{
    f8 m_f8GpsSecond = 0.0;         // GPS 周内秒
    f8 m_f8E = 0.0;                 // 位置，ENH 格网坐标（由 ECEF 投影得到）
    f8 m_f8N = 0.0;
    f8 m_f8H = 0.0;
};

// 界面显示用的历元信息
struct STEpochInfo
{
    i4 m_i4Index = 0;               // 轨迹点序号（从 0 起）
    i4 m_i4GpsWeek = 0;             // GPS 周
    f8 m_f8GpsSecond = 0.0;         // GPS 周内秒
    f8 m_f8E = 0.0;                 // 位置
    f8 m_f8N = 0.0;
    f8 m_f8H = 0.0;
    std::string m_strBeijing;       // 北京时间，"YYYY-MM-DD HH:MM:SS.mmm"
};

class CPosTrajectory
{
public:
    /*
    功能介绍：读取 POS 文件（11 列文本，只用前 5 列），校验，并把 ECEF 位置投影到 ENH 格网
    函数输入参数：strPosPath            - POS 文件路径（UTF-8 字节）
                  f8CentralMeridianDeg  - 横轴墨卡托投影中央经线（度，缺省 114°）
                  f8FalseEastingM       - 东向加常数（m，缺省 500000 m）
    函数返回值：i4 错误码，0 成功；投影参数超范围返回 LV_ERR_CONFIG；打不开文件返回 LV_ERR_IO；
              历元少于 2 个、GPS 周不一致、周内秒不是严格递增或投影失败返回 LV_ERR_POS
    */
    i4 Load(const std::string& strPosPath, f8 f8CentralMeridianDeg = 114.0, f8 f8FalseEastingM = 500000.0);

    /*
    功能介绍：求离给定 GPS 周内秒最近的历元序号（按时间二分查找，不用序号换算）
    函数输入参数：f8GpsSecond - GPS 周内秒
    函数输出参数：i4Index - 历元序号（从 0 起）
    函数返回值：0 成功；时间早于首历元返回 1，晚于末历元返回 2（i4Index 取 0 或末序号）；
              轨迹为空返回 LV_ERR_POS
    */
    i4 FindEpoch(f8 f8GpsSecond, i4& i4Index) const;

    /*
    功能介绍：求某轨迹点前后各 N 个轨迹点构成的时间窗（闭区间）
    函数输入参数：i4Index - 该轨迹点的序号；i4N - 前后各取的轨迹点数
    函数输出参数：f8Begin、f8End - 时间窗起止（GPS 周内秒）
                  i4First、i4Last - 窗两端实际取到的轨迹点序号
    函数返回值：0 成功；轨迹为空或序号越界返回 LV_ERR_POS
    */
    i4 WindowOf(i4 i4Index, i4 i4N, f8& f8Begin, f8& f8End, i4& i4First, i4& i4Last) const;

    /*
    功能介绍：取某历元的显示信息（含北京时间）
    函数输入参数：i4Index - 轨迹点序号
    函数输出参数：theInfo - 历元信息
    函数返回值：0 成功；序号越界或时间换算失败返回负值
    */
    i4 EpochInfo(i4 i4Index, STEpochInfo& theInfo) const;

    /*
    功能介绍：GPS 周、周内秒换算成北京时间（UTC + 8 小时）
    函数输入参数：i4Week - GPS 周；f8Second - GPS 周内秒
    函数输出参数：strText - "YYYY-MM-DD HH:MM:SS.mmm"
    函数返回值：0 成功，负值失败
    */
    i4 ToBeijing(i4 i4Week, f8 f8Second, std::string& strText) const;

    i4 Count() const;                    // 历元个数
    i4 Week() const;                     // GPS 周
    f8 MinTime() const;                  // 首历元的周内秒
    f8 MaxTime() const;                  // 末历元的周内秒
    const std::vector<STEpoch>& Epochs() const;
    const vec3d& MinBound() const;      // 历元位置的最小 E、N、H
    const vec3d& MaxBound() const;      // 历元位置的最大 E、N、H
    vec3d Center() const;               // 包围盒中心
    u8 FileSize() const;                // POS 文件大小（字节）
    i8 ModifyTime() const;              // POS 文件修改时间
    f8 CentralMeridianDeg() const;      // 投影中央经线（度）
    f8 FalseEastingM() const;           // 投影东向加常数（m）

private:
    /*
    功能介绍：把整个 POS 文本文件读进字符串
    函数输入参数：strPosPath - POS 文件路径（UTF-8 字节）
    函数输出参数：strData - 文件内容
    函数返回值：0 成功；打不开文件返回 LV_ERR_IO，文件为空返回 LV_ERR_POS
    */
    static i4 ReadText(const std::string& strPosPath, std::string& strData);

    /*
    功能介绍：解析一行历元的前 5 列（GPS 周、周内秒、ECEF X/Y/Z）
    函数输入参数：pLine、pLineEnd - 行的起止位置
    函数输出参数：arrValue - 5 个数值
    函数返回值：解析成功返回 true
    */
    static bool ParseEpochLine(const char* pLine, const char* pLineEnd, f8* arrValue);

    /*
    功能介绍：逐行解析历元（暂存 ECEF 坐标），同时检查是否同一 GPS 周、周内秒是否严格递增
    函数输入参数：strData - 文件内容
    函数输出参数：i4WeekFirst - 首个历元的 GPS 周；bValid - 两项检查是否通过
    函数返回值：0 成功（至少解析出 1 个历元）；一个历元也没有返回 LV_ERR_POS
    */
    i4 ParseEpochs(const std::string& strData, i4& i4WeekFirst, bool& bValid);

    /*
    功能介绍：把全部历元的 ECEF 坐标投影到 ENH 格网（原地覆盖），并求位置范围
    函数返回值：0 成功；投影结果不是有限数返回 LV_ERR_POS
    */
    i4 Project();

    /*
    功能介绍：自 1970-01-01 起的天数换算成公历日期
    函数输入参数：i4Days - 天数
    函数输出参数：i4Year、i4Month、i4Day - 公历日期
    */
    static void CivilFromDays(i4 i4Days, i4& i4Year, i4& i4Month, i4& i4Day);

    static constexpr i4 i4PosColumnsUsed = 5;            // POS 文件 11 列，只用前 5 列
    static constexpr i4 i4BeijingOffsetSec = 8 * 3600;   // 北京时间 = UTC + 8 小时

    // 时间换算常数，与标定工程相同（include/LidStruct.h:26-27、src/LidProcessor.cpp:93-97）
    static constexpr f8 f8LeapSeconds = 18.0;            // UTC 与 GPS 时间的闰秒差（s）：GPS = UTC + 18
    static constexpr f8 f8GpsEpochSec = 315964800.0;     // 1980-01-06 00:00:00 UTC 的纪元秒

    std::vector<STEpoch> m_vecEpochs;       // 历元，按周内秒升序
    i4 m_i4GpsWeek = 0;                     // GPS 周
    u8 m_u8FileSize = 0;                    // POS 文件大小（字节）
    i8 m_i8ModifyTime = 0;                  // POS 文件修改时间
    f8 m_f8CentralMeridianDeg = 114.0;      // 投影中央经线（度）
    f8 m_f8FalseEastingM = 500000.0;        // 投影东向加常数（m）
    vec3d m_vec3dMinBound = vec3d::Zero();  // 历元位置的最小 E、N、H
    vec3d m_vec3dMaxBound = vec3d::Zero();  // 历元位置的最大 E、N、H
};

#endif // POS_TRAJECTORY_H
