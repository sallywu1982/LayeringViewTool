/*
* Copyright (c) 2026, 武汉际上导航科技有限公司
* All rights reserved.
*
* 文件名称：CellAccumulator.cpp
* 文件标识：见 CellAccumulator.h
* 摘    要：流式单元统计的实现。
*
* 当前版本：1.0
* 作    者：wusha
* 完成日期：2026年11月27日
*/

#include "CellAccumulator.h"
#include <cmath>
#include <limits>
#include <utility>
#include "LayeringError.h"

i4 CCellAccumulator::Setup(f8 f8CellM, const vec3i& vec3iBase, u1 u1Source, u8 u8Seed, i4 i4MaxSamples)
{
    // 入口检查：单元边长为正、来源序号与样本上限在范围内
    if ((f8CellM <= 0.0) || (u1Source >= i4MaxSources) || (i4MaxSamples < 8) || (i4MaxSamples > i4MaxSamplesPerRow))
    {
        return LV_ERR_CONFIG;
    }
    m_f8CellM = f8CellM;
    m_vec3iBase = vec3iBase;
    m_u1Source = u1Source;
    m_i4MaxSamples = i4MaxSamples;
    m_mapRows.clear();
    m_theRng.seed(u8Seed);
    m_pLastRow = NULL;
    m_u64LastKey = 0;
    m_u8OutOfRangeCount = 0;
    return LV_OK;
}

i4 CCellAccumulator::Add(const STLasPoint& thePoint)
{
    i4 i4I = 0;
    i4 i4J = 0;
    i4 i4K = 0;
    if (!CellIndexOf(thePoint, i4I, i4J, i4K))
    {
        ++m_u8OutOfRangeCount;
        return LV_ERR_CELL_RANGE;
    }
    const CELLKEY i8Key = STCellKeyOp::Make(i4I, i4J, i4K);
    const u8 u64Key = (static_cast<u8>(i8Key) << 4) | static_cast<u8>(m_u1Source);
    STStatsRow& theRow = FindOrCreate(u64Key, thePoint.m_f8GpsTime);

    // 单格单来源点数达 u4 上限时饱和保护，避免无符号回绕为 0 清空样本槽
    if ((std::numeric_limits<u4>::max)() == theRow.m_u32Count)
    {
        return LV_OK;
    }

    // 行内第 n 个点（n 从 1 起）：n ≤ m_i4MaxSamples 追加入槽；否则以 K/n 的概率替换随机一个槽
    const u4 u32Count = theRow.m_u32Count + 1;
    theRow.m_u32Count = u32Count;
    const u4 u32Cap = static_cast<u4>(m_i4MaxSamples);
    i4 i4Slot = -1;
    if (u32Count <= u32Cap)
    {
        i4Slot = static_cast<i4>(u32Count) - 1;
        theRow.m_vecSamples.resize(static_cast<size_t>(u32Count));
    }
    else
    {
        const u4 u32Pick = static_cast<u4>(m_theRng() % u32Count);
        if (u32Pick < u32Cap)
        {
            i4Slot = static_cast<i4>(u32Pick);
        }
    }
    if (i4Slot < 0)
    {
        return LV_OK;
    }

    // 相对单元中心的坐标、相对时间基准的时间
    const f8 f8BaseE = static_cast<f8>(i4I + m_vec3iBase.x()) * m_f8CellM;
    const f8 f8BaseN = static_cast<f8>(i4J + m_vec3iBase.y()) * m_f8CellM;
    const f8 f8BaseH = static_cast<f8>(i4K + m_vec3iBase.z()) * m_f8CellM;
    const f8 f8Half = 0.5 * m_f8CellM;
    STSample& theSample = theRow.m_vecSamples[static_cast<size_t>(i4Slot)];
    theSample.m_f4X = static_cast<f4>(thePoint.m_f8X - f8BaseE - f8Half);
    theSample.m_f4Y = static_cast<f4>(thePoint.m_f8Y - f8BaseN - f8Half);
    theSample.m_f4Z = static_cast<f4>(thePoint.m_f8Z - f8BaseH - f8Half);
    theSample.m_f4GpsTime = static_cast<f4>(thePoint.m_f8GpsTime - theRow.m_f8TimeBase);
    return LV_OK;
}

CCellAccumulator::RowMap& CCellAccumulator::Rows()
{
    return m_mapRows;
}

u8 CCellAccumulator::OutOfRangeCount() const
{
    return m_u8OutOfRangeCount;
}

bool CCellAccumulator::CellIndexOf(const STLasPoint& thePoint, i4& i4I, i4& i4J, i4& i4K) const
{
    // 坐标与时间须为有限数
    if (!std::isfinite(thePoint.m_f8GpsTime))
    {
        return false;
    }
    const vec3d vec3dPoint(thePoint.m_f8X, thePoint.m_f8Y, thePoint.m_f8Z);
    return STCellKeyOp::IndexOf(vec3dPoint, m_vec3iBase, m_f8CellM, i4I, i4J, i4K);
}

STStatsRow& CCellAccumulator::FindOrCreate(u8 u64Key, f8 f8Time)
{
    if ((NULL != m_pLastRow) && (m_u64LastKey == u64Key))
    {
        return *m_pLastRow;
    }
    std::pair<RowMap::iterator, bool> theResult = m_mapRows.try_emplace(u64Key);
    if (theResult.second)
    {
        theResult.first->second.m_u64Key = u64Key;
        theResult.first->second.m_f8TimeBase = f8Time;
    }
    m_pLastRow = &theResult.first->second;
    m_u64LastKey = u64Key;
    return theResult.first->second;
}
