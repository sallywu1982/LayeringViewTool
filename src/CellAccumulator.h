/*
* Copyright (c) 2026, 武汉际上导航科技有限公司
* All rights reserved.
*
* 文件名称：CellAccumulator.h
* 文件标识：见《分层可视化工具详细设计_2026-11-26.md》第 1.8、4 章
* 摘    要：流式单元统计。一个来源（一份 LAS）一个累加器，在扫描线程里逐点加入：
*           按（单元，来源）累计精确点数，并做蓄水池抽样保留至多 32 个样本。
*           样本的坐标相对单元中心、时间相对该行的时间基准保存。
*
* 当前版本：1.0
* 作    者：wusha
* 完成日期：2026年11月27日
*/

#ifndef CELL_ACCUMULATOR_H
#define CELL_ACCUMULATOR_H

#include <random>
#include <unordered_map>
#include "LayeringTypes.h"

// 一个抽样点
struct STSample
{
    f4 m_f4X = 0.0F;             // 相对单元中心的坐标（m）
    f4 m_f4Y = 0.0F;
    f4 m_f4Z = 0.0F;
    f4 m_f4GpsTime = 0.0F;       // 相对该行时间基准的时间（s）
};

// 一个（单元，来源）的统计行
//   m_u64Key     = (单元键 << 4) | 来源序号（来源不超过 16 个）
//   m_f8TimeBase = 该行的时间基准，取该来源第一个进入该行的点的 GPS 周内秒；
//                  样本的相对时间都在正负数千秒以内，float32 在该量级的分辨率优于 0.001 s
struct STStatsRow
{
    u8 m_u64Key = 0;                              // 行键
    u4 m_u32Count = 0;                            // 精确点数（蓄水池抽样用）
    std::vector<STSample> m_vecSamples;           // 蓄水池抽样（上限由配置决定，缺省 32）
    f8 m_f8TimeBase = 0.0;                        // 时间基准（GPS 周内秒）
};

class CCellAccumulator
{
public:
    typedef std::unordered_map<u8, STStatsRow> RowMap;      // 统计表：行键 -> 统计行

    /*
    功能介绍：设置单元化参数，清空统计表
    函数输入参数：f8CellM      - 单元边长（m）
                  vec3iBase    - 三轴整数号的基准（单元键 = 整数号 - 基准）
                  u1Source     - 来源序号（0~15）
                  u8Seed       - 蓄水池抽样的随机数种子
                  i4MaxSamples - 每行最多保留的样本数（缺省 32，范围 8~128）
    函数返回值：i4 错误码，0 成功；参数超范围返回 LV_ERR_CONFIG
    */
    i4 Setup(f8 f8CellM, const vec3i& vec3iBase, u1 u1Source, u8 u8Seed, i4 i4MaxSamples = i4SamplesPerRow);

    /*
    功能介绍：加入一个点：落入单元，累计点数，蓄水池抽样（单线程调用；各来源各用一个累加器）
    函数输入参数：thePoint - 解析后的 LAS 点
    函数返回值：i4 错误码，0 成功；坐标或时间不是有限数、整数号越界返回 LV_ERR_CELL_RANGE（该点不计入）
    */
    i4 Add(const STLasPoint& thePoint);

    /*
    功能介绍：取统计表（扫描结束后交给评估模块）
    函数返回值：统计表的引用
    */
    RowMap& Rows();

    /*
    功能介绍：取不计入统计的点数（坐标或时间异常、整数号越界）
    函数返回值：点数
    */
    u8 OutOfRangeCount() const;

private:
    /*
    功能介绍：求点所在单元的三轴整数号（已减去基准）
    函数输入参数：thePoint - 解析后的 LAS 点
    函数输出参数：i4I、i4J、i4K - 单元的整数号
    函数返回值：坐标、时间为有限数且在可表示范围内返回 true
    */
    bool CellIndexOf(const STLasPoint& thePoint, i4& i4I, i4& i4J, i4& i4K) const;

    /*
    功能介绍：按行键找统计行，没有则新建（新行的时间基准取 f8Time）
    函数输入参数：u64Key - 行键；f8Time - 当前点的 GPS 周内秒
    函数返回值：统计行的引用
    */
    STStatsRow& FindOrCreate(u8 u64Key, f8 f8Time);

    f8 m_f8CellM = 1.0;                       // 单元边长（m）
    vec3i m_vec3iBase = vec3i::Zero();        // 三轴整数号的基准
    u1 m_u1Source = 0;                        // 来源序号
    i4 m_i4MaxSamples = i4SamplesPerRow;      // 每行最多保留的样本数
    RowMap m_mapRows;                         // 统计表
    std::mt19937_64 m_theRng;                 // 蓄水池抽样的随机数发生器
    STStatsRow* m_pLastRow = NULL;            // 上一个点所在的行（相邻点常在同一行，免去查表）
    u8 m_u64LastKey = 0;                      // 上一个点的行键
    u8 m_u8OutOfRangeCount = 0;               // 不计入统计的点数
};

#endif // CELL_ACCUMULATOR_H
