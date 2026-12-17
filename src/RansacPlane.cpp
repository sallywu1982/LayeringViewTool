/*
* Copyright (c) 2026, 武汉际上导航科技有限公司
* All rights reserved.
*
* 文件名称：RansacPlane.cpp
* 文件标识：见 RansacPlane.h
* 摘    要：平面 RANSAC 的实现。
*
* 当前版本：1.0
* 作    者：wusha
* 完成日期：2026年11月27日
*/

#include "RansacPlane.h"
#include <cmath>
#include <random>
#include <Eigen/Eigenvalues>
#include "LayeringError.h"

i4 CRansacPlane::FitPlane(const std::vector<vec3d>& vecPoints, f8 f8Tol, i4 i4MaxIterations, u8 u8Seed,
                          STRansacResult& theResult)
{
    // 入口检查：点数不少于 3、阈值与迭代次数为正
    theResult.m_vec3dNormal = vec3d::Zero();
    theResult.m_f8D = 0.0;
    theResult.m_i4InlierCount = 0;
    theResult.m_f8RmsResidual = 0.0;
    theResult.m_vec3dInlierCentroid = vec3d::Zero();
    theResult.m_vecU1Inlier.assign(vecPoints.size(), 0);
    if ((vecPoints.size() < 3) || (f8Tol <= 0.0) || (i4MaxIterations <= 0))
    {
        return LV_ERR_RANSAC;
    }
    STRansacResult thePlane;
    const i4 i4Ret = SampleBestPlane(vecPoints, f8Tol, i4MaxIterations, u8Seed, thePlane);
    if (LV_OK != i4Ret)
    {
        return i4Ret;
    }
    RefinePlane(vecPoints, f8Tol, thePlane);
    theResult.m_vec3dNormal = thePlane.m_vec3dNormal;
    theResult.m_f8D = thePlane.m_f8D;
    return Finalize(vecPoints, f8Tol, theResult);
}

i4 CRansacPlane::SampleBestPlane(const std::vector<vec3d>& vecPoints, f8 f8Tol, i4 i4MaxIterations, u8 u8Seed,
                                 STRansacResult& theBest)
{
    const i4 i4N = static_cast<i4>(vecPoints.size());
    theBest.m_vec3dNormal = vec3d::Zero();
    theBest.m_f8D = 0.0;
    theBest.m_i4InlierCount = 0;
    std::mt19937_64 theRng(u8Seed);
    std::uniform_int_distribution<i4> thePick(0, i4N - 1);
    for (i4 i = 0; i < i4MaxIterations; ++i)
    {
        // 随机取 3 个不同的点
        const i4 i4A = thePick(theRng);
        const i4 i4B = thePick(theRng);
        const i4 i4C = thePick(theRng);
        if ((i4A == i4B) || (i4B == i4C) || (i4A == i4C))
        {
            continue;
        }
        const vec3d vec3dP1 = vecPoints[static_cast<size_t>(i4A)];
        const vec3d vec3dP2 = vecPoints[static_cast<size_t>(i4B)];
        const vec3d vec3dP3 = vecPoints[static_cast<size_t>(i4C)];
        const vec3d vec3dU = vec3dP2 - vec3dP1;
        const vec3d vec3dV = vec3dP3 - vec3dP1;
        vec3d vec3dNormal = vec3dU.cross(vec3dV);
        const f8 f8Length = vec3dNormal.norm();

        // 三点近乎共线：弃用
        if (f8Length <= f8DegenerateSine * vec3dU.norm() * vec3dV.norm())
        {
            continue;
        }
        vec3dNormal /= f8Length;
        const f8 f8D = -vec3dNormal.dot(vec3dP1);
        const i4 i4Count = CountInliers(vecPoints, vec3dNormal, f8D, f8Tol);
        if (i4Count > theBest.m_i4InlierCount)
        {
            theBest.m_vec3dNormal = vec3dNormal;
            theBest.m_f8D = f8D;
            theBest.m_i4InlierCount = i4Count;
        }
    }
    return (theBest.m_i4InlierCount >= 3) ? LV_OK : LV_ERR_RANSAC;
}

i4 CRansacPlane::RefinePlane(const std::vector<vec3d>& vecPoints, f8 f8Tol, STRansacResult& thePlane)
{
    // 内点的和与外积和：一次遍历
    vec3d vec3dSum = vec3d::Zero();
    Eigen::Matrix3d theSumOuter = Eigen::Matrix3d::Zero();
    i4 i4Count = 0;
    const i4 i4N = static_cast<i4>(vecPoints.size());
    for (i4 i = 0; i < i4N; ++i)
    {
        const vec3d& vec3dPoint = vecPoints[static_cast<size_t>(i)];
        if (!IsInlier(vec3dPoint, thePlane.m_vec3dNormal, thePlane.m_f8D, f8Tol))
        {
            continue;
        }
        vec3dSum += vec3dPoint;
        theSumOuter += vec3dPoint * vec3dPoint.transpose();
        ++i4Count;
    }

    // 内点不足 3 个：无法做最小二乘，保留采样平面
    if (i4Count < 3)
    {
        return LV_OK;
    }
    // 协方差 = 外积和 / 内点数 - 质心 ⊗ 质心；最小特征值对应的特征向量即法向
    const vec3d vec3dCentroid = vec3dSum / static_cast<f8>(i4Count);
    const Eigen::Matrix3d theCovariance = theSumOuter / static_cast<f8>(i4Count)
        - vec3dCentroid * vec3dCentroid.transpose();
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> theSolver(theCovariance);
    if (Eigen::Success != theSolver.info())
    {
        return LV_OK;
    }
    vec3d vec3dRefined = theSolver.eigenvectors().col(0);
    const f8 f8D = -vec3dRefined.dot(vec3dCentroid);
    const i4 i4RefinedCount = CountInliers(vecPoints, vec3dRefined, f8D, f8Tol);
    if (i4RefinedCount >= thePlane.m_i4InlierCount)
    {
        thePlane.m_vec3dNormal = vec3dRefined;
        thePlane.m_f8D = f8D;
        thePlane.m_i4InlierCount = i4RefinedCount;
    }
    return LV_OK;
}

i4 CRansacPlane::Finalize(const std::vector<vec3d>& vecPoints, f8 f8Tol, STRansacResult& theResult)
{
    // 法向符号统一：z 分量非负
    if (theResult.m_vec3dNormal.z() < 0.0)
    {
        theResult.m_vec3dNormal = -theResult.m_vec3dNormal;
        theResult.m_f8D = -theResult.m_f8D;
    }
    theResult.m_vecU1Inlier.assign(vecPoints.size(), 0);
    vec3d vec3dSum = vec3d::Zero();
    f8 f8Square = 0.0;
    i4 i4Count = 0;
    const i4 i4N = static_cast<i4>(vecPoints.size());
    for (i4 i = 0; i < i4N; ++i)
    {
        const vec3d& vec3dPoint = vecPoints[static_cast<size_t>(i)];
        const f8 f8Distance = theResult.m_vec3dNormal.dot(vec3dPoint) + theResult.m_f8D;
        if (std::fabs(f8Distance) > f8Tol)
        {
            continue;
        }
        theResult.m_vecU1Inlier[static_cast<size_t>(i)] = 1;
        vec3dSum += vec3dPoint;
        f8Square += f8Distance * f8Distance;
        ++i4Count;
    }
    theResult.m_i4InlierCount = i4Count;
    theResult.m_vec3dInlierCentroid = vec3dSum / static_cast<f8>(i4Count);
    theResult.m_f8RmsResidual = std::sqrt(f8Square / static_cast<f8>(i4Count));
    return LV_OK;
}

bool CRansacPlane::IsInlier(const vec3d& vec3dPoint, const vec3d& vec3dNormal, f8 f8D, f8 f8Tol)
{
    return std::fabs(vec3dNormal.dot(vec3dPoint) + f8D) <= f8Tol;
}

i4 CRansacPlane::CountInliers(const std::vector<vec3d>& vecPoints, const vec3d& vec3dNormal, f8 f8D, f8 f8Tol)
{
    i4 i4Count = 0;
    const i4 i4N = static_cast<i4>(vecPoints.size());
    for (i4 i = 0; i < i4N; ++i)
    {
        if (IsInlier(vecPoints[static_cast<size_t>(i)], vec3dNormal, f8D, f8Tol))
        {
            ++i4Count;
        }
    }
    return i4Count;
}
