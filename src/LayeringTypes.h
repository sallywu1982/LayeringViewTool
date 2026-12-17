/*
* Copyright (c) 2026, 武汉际上导航科技有限公司
* All rights reserved.
*
* 文件名称：LayeringTypes.h
* 文件标识：见《分层可视化工具详细设计_2026-11-26.md》第 1 章
* 摘    要：分层可视化工具共用的基本类型：解析后的 LAS 点、单元键及其编码。
*           单元键把空间划分为立方格，三轴整数号各占 20 位拼成 64 位整数。
*
* 当前版本：1.0
* 作    者：wusha
* 完成日期：2026年11月27日
*/

#ifndef LAYERING_TYPES_H
#define LAYERING_TYPES_H

#include <cmath>
#include <cstdio>
#include <functional>
#include <string>
#include <vector>
#include "BasePara.h"       // i4、f8、u1、u2、u4、i8、u8 的 typedef
#include <Eigen/Dense>

typedef Eigen::Vector3d vec3d;
typedef Eigen::Vector3i vec3i;

// LAS 点记录的解析结果（与 LAS 版本、点格式无关）
struct STLasPoint
{
    f8 m_f8X = 0.0;             // E（m）
    f8 m_f8Y = 0.0;             // N（m）
    f8 m_f8Z = 0.0;             // H（m）
    f8 m_f8GpsTime = 0.0;       // GPS 周内秒（s）
    u8 m_u8RecordIndex = 0;     // 在所属 LAS 文件中的记录序号（从 0 起）
    u2 m_u2PointSourceId = 0;   // LAS 点源编号（Point Source ID）
    u1 m_u1UserData = 0;        // LAS 用户数据字节（User Data）
};

// 单元键：三轴整数号各占 20 位的有符号 64 位整数
// 每轴 20 位，其中符号占 1 位，范围 -524288 ~ +524287（单位：单元）；基准由 POS 范围自动求出，
// 写入键前已减去基准（见详细设计 1.6、4.2）
typedef i8 CELLKEY;

// 单元键的编码与解码
struct STCellKeyOp
{
    static const i4 i4Bits = 20;                        // 每轴位数
    static const i4 i4Half = static_cast<i4>(1) << (i4Bits - 1);   // 524288

    // 整数号是否在每轴可表示的范围内
    static bool InRange(i4 i4Index)
    {
        return (i4Index >= -i4Half) && (i4Index < i4Half);
    }

    // 尚未取整的整数号是否在可表示范围内（先判断再取整，避免越界的浮点数转整数）
    static bool InRangeF(f8 f8Index)
    {
        return (f8Index >= -(f8)i4Half) && (f8Index < (f8)i4Half);
    }

    // 点所在单元的三轴整数号（已减去基准）
    // 坐标为有限数且整数号在可表示范围内返回 true（先判断再取整，避免越界的浮点数转整数）
    static bool IndexOf(const vec3d& vec3dPoint, const vec3i& vec3iBase, f8 f8CellM, i4& i4I, i4& i4J, i4& i4K)
    {
        if (!std::isfinite(vec3dPoint.x()) || !std::isfinite(vec3dPoint.y()) || !std::isfinite(vec3dPoint.z()))
        {
            return false;
        }
        const f8 f8I = std::floor(vec3dPoint.x() / f8CellM) - static_cast<f8>(vec3iBase.x());
        const f8 f8J = std::floor(vec3dPoint.y() / f8CellM) - static_cast<f8>(vec3iBase.y());
        const f8 f8K = std::floor(vec3dPoint.z() / f8CellM) - static_cast<f8>(vec3iBase.z());
        if (!InRangeF(f8I) || !InRangeF(f8J) || !InRangeF(f8K))
        {
            return false;
        }
        i4I = static_cast<i4>(f8I);
        i4J = static_cast<i4>(f8J);
        i4K = static_cast<i4>(f8K);
        return true;
    }

    // 单元中心的 ENH 坐标
    static vec3d Center(CELLKEY i8Key, const vec3i& vec3iBase, f8 f8CellM)
    {
        i4 i4I = 0;
        i4 i4J = 0;
        i4 i4K = 0;
        Decode(i8Key, i4I, i4J, i4K);
        return (vec3i(i4I, i4J, i4K) + vec3iBase).cast<f8>() * f8CellM + vec3d::Constant(0.5 * f8CellM);
    }

    // 三个整数号拼成单元键
    static CELLKEY Make(i4 i4I, i4 i4J, i4 i4K)
    {
        return ((static_cast<CELLKEY>(i4K) + i4Half) << (2 * i4Bits))
            | ((static_cast<CELLKEY>(i4J) + i4Half) << i4Bits)
            | (static_cast<CELLKEY>(i4I) + i4Half);
    }

    // 单元键拆成三个整数号
    static void Decode(CELLKEY i8Key, i4& i4I, i4& i4J, i4& i4K)
    {
        i4I = static_cast<i4>(i8Key & ((static_cast<CELLKEY>(1) << i4Bits) - 1)) - i4Half;
        i4J = static_cast<i4>((i8Key >> i4Bits) & ((static_cast<CELLKEY>(1) << i4Bits) - 1)) - i4Half;
        i4K = static_cast<i4>((i8Key >> (2 * i4Bits)) & ((static_cast<CELLKEY>(1) << i4Bits) - 1)) - i4Half;
    }
};

// 各模块共用的常量
const i4 i4MaxSources = 16;                             // 来源（LAS 文件）数上限
const i4 i4SamplesPerRow = 32;                          // 每个（单元，来源）缺省保留的样本数
const i4 i4MaxSamplesPerRow = 128;                      // 每个（单元，来源）保留样本数的配置上限
const i4 i4LasBlockRecords = 65536;                     // 时间索引：每块的记录数

// 文本格式
struct STTextOp
{
    /*
    功能介绍：数值转成定小数位的字符串（小数位数限制在 0~6）
    函数输入参数：f8Value - 数值；i4Digits - 小数位数
    函数返回值：字符串
    */
    static std::string Number(f8 f8Value, i4 i4Digits)
    {
        i4Digits = (i4Digits < 0) ? 0 : ((i4Digits > 6) ? 6 : i4Digits);
        char arrText[64] = {};
        std::snprintf(arrText, sizeof(arrText), "%.*f", i4Digits, f8Value);
        return std::string(arrText);
    }
};

#endif // LAYERING_TYPES_H
