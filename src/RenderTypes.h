/*
* Copyright (c) 2026, 武汉际上导航科技有限公司
* All rights reserved.
*
* 文件名称：RenderTypes.h
* 文件标识：见《分层可视化工具详细设计_2026-11-26.md》第 8 章
* 摘    要：3D 视图的输入数据：一帧的显示内容由若干绘制批次组成，每个批次是同一种图元的顶点数组。
*           顶点坐标相对场景原点（取 POS 范围的中点），以单精度送往着色器，避免数十万米量级的
*           格网坐标在单精度下丢失厘米级精度。
*
* 当前版本：1.0
* 作    者：wusha
* 完成日期：2026年11月27日
*/

#ifndef RENDER_TYPES_H
#define RENDER_TYPES_H

#include <vector>
#include "LayeringTypes.h"

// 绘制图元（取值与 OpenGL 的同名常量一致）
enum ENUM_DRAW_MODE
{
    ModePoints = 0x0000,            // GL_POINTS：点
    ModeLines = 0x0001,             // GL_LINES：每两个点一段线
    ModeLineStrip = 0x0003,         // GL_LINE_STRIP：折线
    ModeTriangles = 0x0004,         // GL_TRIANGLES：每三个点一个三角形
};

// 一个渲染顶点：相对场景原点的坐标与颜色
struct STRenderVertex
{
    f4 m_f4X = 0.0F;                // 相对场景原点的 E、N、H（m）
    f4 m_f4Y = 0.0F;
    f4 m_f4Z = 0.0F;
    u1 m_u1Red = 255;               // 颜色，0~255
    u1 m_u1Green = 255;
    u1 m_u1Blue = 255;
    u1 m_u1Alpha = 255;             // 不透明度，255 为不透明
};

// 一个绘制批次：同一种图元、同一个点大小
struct STRenderBatch
{
    std::vector<STRenderVertex> m_vecVertices;     // 顶点
    ENUM_DRAW_MODE m_emMode = ModePoints;          // 图元
    f8 m_f8PointSize = 2.0;                        // 点大小（像素），只对 ModePoints 有效
    bool m_bBlend = false;                         // 是否半透明（需要颜色混合）
};

// 一帧的显示内容
struct STRenderScene
{
    std::vector<STRenderBatch> m_vecBatches;       // 绘制批次（半透明的排在后面）
    i4 m_i4PickBatch = -1;                         // 拾取用的批次序号（时间窗内的点），-1 表示不拾取
    vec3d m_vec3dOrigin = vec3d::Zero();           // 场景原点（ENH 坐标）
    vec3d m_vec3dMin = vec3d::Zero();              // 需要显示的范围（ENH 坐标）
    vec3d m_vec3dMax = vec3d::Zero();
    bool m_bHasBounds = false;                     // 显示范围是否有效
};

// 颜色
struct STColorOp
{
    /*
    功能介绍：取来源的固定颜色（16 种循环）
    函数输入参数：u1Source - 来源序号
    函数输出参数：u1Red、u1Green、u1Blue - 颜色分量，0~255
    */
    static void SourceColor(u1 u1Source, u1& u1Red, u1& u1Green, u1& u1Blue);

    /*
    功能介绍：取层间错位热力图的颜色：比值 0 → 蓝，1（阈值）→ 黄，2 及以上 → 红，之间线性过渡
    函数输入参数：f8Ratio - 层间错位 / 阈值
    函数输出参数：u1Red、u1Green、u1Blue - 颜色分量，0~255
    */
    static void HeatColor(f8 f8Ratio, u1& u1Red, u1& u1Green, u1& u1Blue);

    // 16 种来源颜色（红、蓝、绿、紫、橙、青、棕、粉……），下标为来源序号
    static constexpr u1 arrSourceColor[i4MaxSources][3] = {
        {228, 26, 28}, {55, 126, 184}, {77, 175, 74}, {152, 78, 163},
        {255, 127, 0}, {23, 190, 207}, {166, 86, 40}, {247, 129, 191},
        {0, 100, 0}, {0, 0, 139}, {218, 165, 32}, {75, 0, 130},
        {139, 69, 19}, {0, 128, 128}, {128, 128, 0}, {199, 21, 133}};
};

#endif // RENDER_TYPES_H
