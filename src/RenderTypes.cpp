/*
* Copyright (c) 2026, 武汉际上导航科技有限公司
* All rights reserved.
*
* 文件名称：RenderTypes.cpp
* 文件标识：见 RenderTypes.h
* 摘    要：颜色表的实现。
*
* 当前版本：1.0
* 作    者：wusha
* 完成日期：2026年11月27日
*/

#include "RenderTypes.h"
#include <algorithm>
#include <cmath>

void STColorOp::SourceColor(u1 u1Source, u1& u1Red, u1& u1Green, u1& u1Blue)
{
    const size_t u4Index = u1Source % static_cast<u1>(i4MaxSources);
    u1Red = arrSourceColor[u4Index][0];
    u1Green = arrSourceColor[u4Index][1];
    u1Blue = arrSourceColor[u4Index][2];
}

void STColorOp::HeatColor(f8 f8Ratio, u1& u1Red, u1& u1Green, u1& u1Blue)
{
    const f8 f8Blue[3] = {0.0, 0.0, 255.0};       // 比值 0：蓝
    const f8 f8Yellow[3] = {255.0, 255.0, 0.0};   // 比值 1（阈值）：黄
    const f8 f8Red[3] = {255.0, 0.0, 0.0};        // 比值 2 及以上：红
    f8 arrColor[3] = {};
    for (i4 i = 0; i < 3; ++i)
    {
        if (f8Ratio <= 0.0)
        {
            arrColor[i] = f8Blue[i];
        }
        else if (f8Ratio >= 2.0)
        {
            arrColor[i] = f8Red[i];
        }
        else if (f8Ratio <= 1.0)
        {
            arrColor[i] = f8Blue[i] + (f8Yellow[i] - f8Blue[i]) * f8Ratio;
        }
        else
        {
            arrColor[i] = f8Yellow[i] + (f8Red[i] - f8Yellow[i]) * (f8Ratio - 1.0);
        }
        arrColor[i] = std::round((std::max<f8>)(0.0, (std::min<f8>)(255.0, arrColor[i])));
    }
    u1Red = static_cast<u1>(arrColor[0]);
    u1Green = static_cast<u1>(arrColor[1]);
    u1Blue = static_cast<u1>(arrColor[2]);
}
