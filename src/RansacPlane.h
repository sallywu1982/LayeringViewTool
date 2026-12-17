/*
* Copyright (c) 2026, 武汉际上导航科技有限公司
* All rights reserved.
*
* 文件名称：RansacPlane.h
* 文件标识：见《分层可视化工具详细设计_2026-11-26.md》第 5 章
* 摘    要：平面 RANSAC：随机取 3 点定平面，取内点最多者，再对内点做最小二乘精化。
*
* 当前版本：1.0
* 作    者：wusha
* 完成日期：2026年11月27日
*/

#ifndef RANSAC_PLANE_H
#define RANSAC_PLANE_H

#include <vector>
#include "LayeringTypes.h"

// 平面拟合结果
struct STRansacResult
{
    vec3d m_vec3dNormal = vec3d::Zero();          // 单位法向（z 分量非负；竖直平面的符号由调用方统一）
    f8 m_f8D = 0.0;                               // 平面方程 n·p + d = 0 的 d
    std::vector<u1> m_vecU1Inlier;                // 内点掩码（1 内点，0 外点），与输入点等长
    i4 m_i4InlierCount = 0;                       // 内点数
    f8 m_f8RmsResidual = 0.0;                     // 内点到平面的距离的均方根
    vec3d m_vec3dInlierCentroid = vec3d::Zero();  // 内点质心
};

class CRansacPlane
{
public:
    /*
    功能介绍：对一组点做平面 RANSAC，取内点最多的平面，再对内点做最小二乘（PCA）精化
    函数输入参数：vecPoints       - 点（单元内相对坐标，模长在 1 m 量级）
                  f8Tol           - 内点距离阈值（m）
                  i4MaxIterations - 迭代次数
                  u8Seed          - 随机数种子（相同输入得到相同结果）
    函数输出参数：theResult       - 法向、d、内点掩码、内点数、均方根残差、内点质心
    函数返回值：i4 错误码，0 成功；点数不足 3、参数非正或全部点共线返回 LV_ERR_RANSAC
    */
    static i4 FitPlane(const std::vector<vec3d>& vecPoints, f8 f8Tol, i4 i4MaxIterations, u8 u8Seed,
                       STRansacResult& theResult);

    static constexpr i4 i4DefaultIterations = 200;         // 缺省迭代次数

private:
    /*
    功能介绍：随机取 3 点定平面，重复 i4MaxIterations 次，保留内点最多的平面
    函数输入参数：vecPoints、f8Tol、i4MaxIterations、u8Seed - 同 FitPlane
    函数输出参数：theBest - 最优平面的法向、d、内点数
    函数返回值：i4 错误码，0 成功；没有得到内点不少于 3 的平面返回 LV_ERR_RANSAC
    */
    static i4 SampleBestPlane(const std::vector<vec3d>& vecPoints, f8 f8Tol, i4 i4MaxIterations, u8 u8Seed,
                              STRansacResult& theBest);

    /*
    功能介绍：对最优平面的内点做 PCA，取协方差最小特征向量作法向；内点不减才采用
    函数输入参数：vecPoints、f8Tol - 同 FitPlane
    函数输出参数：thePlane - 精化后的法向、d、内点数（精化失败或内点不足时保持不变）
    函数返回值：i4 错误码，0 成功
    */
    static i4 RefinePlane(const std::vector<vec3d>& vecPoints, f8 f8Tol, STRansacResult& thePlane);

    /*
    功能介绍：把法向的 z 分量统一为非负，并统计内点掩码、内点数、质心与均方根残差
    函数输入参数：vecPoints、f8Tol - 同 FitPlane
    函数输出参数：theResult - 最终的平面与内点统计
    函数返回值：i4 错误码，0 成功
    */
    static i4 Finalize(const std::vector<vec3d>& vecPoints, f8 f8Tol, STRansacResult& theResult);

    /*
    功能介绍：判断一点是否为平面的内点（到平面的距离不超过阈值）
    函数输入参数：vec3dPoint - 点；vec3dNormal、f8D - 平面 n·p + d = 0；f8Tol - 内点距离阈值
    函数返回值：是内点返回 true
    */
    static bool IsInlier(const vec3d& vec3dPoint, const vec3d& vec3dNormal, f8 f8D, f8 f8Tol);

    /*
    功能介绍：统计一个平面的内点个数
    函数输入参数：vecPoints - 点；vec3dNormal、f8D - 平面；f8Tol - 内点距离阈值
    函数返回值：内点个数
    */
    static i4 CountInliers(const std::vector<vec3d>& vecPoints, const vec3d& vec3dNormal, f8 f8D, f8 f8Tol);

    static constexpr f8 f8DegenerateSine = 1.0e-6;    // 采样三点近乎共线（叉积模长与两向量模长之积的比小于它）即弃用
};

#endif // RANSAC_PLANE_H
