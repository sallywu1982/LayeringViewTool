/*
* Copyright (c) 2026, 武汉际上导航科技有限公司
* All rights reserved.
*
* 文件名称：PosTrajectory.cpp
* 文件标识：见 PosTrajectory.h
* 摘    要：POS 轨迹的实现。ECEF 投影到 ENH 调用 Base 库的 CStation，与标定管线写出 LAS 时
*           用的是同一套调用；GPS 周、周内秒换算北京时间按标定工程的时间换算常数
*           （闰秒差 18 s）自行换算，不用 Base 的 CPosTime——自检 ST-10 表明它不扣闰秒。
*
* 当前版本：1.0
* 作    者：wusha
* 完成日期：2026年11月27日
*/

#include "PosTrajectory.h"
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <limits>
#include "PathCodec.h"    // 定义 WIN32_LEAN_AND_MEAN、NOMINMAX 并包含 <windows.h>，须先于 Base 头文件（与 Base 的 pch.h 顺序一致）
#include "Matrix.h"
#include "Vector.h"
#include "Station.h"
#include "LayeringError.h"

i4 CPosTrajectory::Load(const std::string& strPosPath, f8 f8CentralMeridianDeg, f8 f8FalseEastingM)
{
    m_vecEpochs.clear();
    m_i4GpsWeek = 0;
    m_u8FileSize = 0;
    m_i8ModifyTime = 0;
    m_f8CentralMeridianDeg = 114.0;
    m_f8FalseEastingM = 500000.0;
    m_vec3dMinBound = vec3d::Zero();
    m_vec3dMaxBound = vec3d::Zero();

    if (!std::isfinite(f8CentralMeridianDeg) || (f8CentralMeridianDeg < -180.0) || (f8CentralMeridianDeg > 180.0)
        || !std::isfinite(f8FalseEastingM) || (f8FalseEastingM < 0.0) || (f8FalseEastingM > 100000000.0))
    {
        return LV_ERR_CONFIG;
    }

    std::error_code theError;
    const std::filesystem::path pathPos = pathcodec::ToPath(strPosPath);
    const u8 u8FileSize = std::filesystem::file_size(pathPos, theError);
    if (theError)
    {
        return LV_ERR_IO;
    }
    const i8 i8ModifyTime = std::filesystem::last_write_time(pathPos, theError).time_since_epoch().count();
    if (theError)
    {
        return LV_ERR_IO;
    }

    // 入口检查（文件能否打开、是否为空）在 ReadText 内完成
    std::string strData;
    i4 i4Ret = ReadText(strPosPath, strData);
    if (LV_OK != i4Ret)
    {
        return i4Ret;
    }
    i4 i4WeekFirst = -1;
    bool bValid = false;
    i4Ret = ParseEpochs(strData, i4WeekFirst, bValid);

    // 校验：历元不少于 2 个、同一 GPS 周、周内秒严格递增
    if ((LV_OK != i4Ret) || (m_vecEpochs.size() < 2) || !bValid)
    {
        m_vecEpochs.clear();
        return LV_ERR_POS;
    }
    m_i4GpsWeek = i4WeekFirst;
    m_u8FileSize = u8FileSize;
    m_i8ModifyTime = i8ModifyTime;
    m_f8CentralMeridianDeg = f8CentralMeridianDeg;
    m_f8FalseEastingM = f8FalseEastingM;
    return Project();
}

i4 CPosTrajectory::FindEpoch(f8 f8GpsSecond, i4& i4Index) const
{
    // 入口检查：轨迹非空且输入时间为有限数
    if (m_vecEpochs.empty() || !std::isfinite(f8GpsSecond))
    {
        i4Index = -1;
        return LV_ERR_POS;
    }
    // 第一个周内秒不小于 f8GpsSecond 的历元
    std::vector<STEpoch>::const_iterator itNext = std::lower_bound(m_vecEpochs.begin(), m_vecEpochs.end(), f8GpsSecond,
        [](const STEpoch& theEpoch, f8 f8Time) { return theEpoch.m_f8GpsSecond < f8Time; });
    if (itNext == m_vecEpochs.end())
    {
        i4Index = static_cast<i4>(m_vecEpochs.size()) - 1;
        return 2;
    }
    if (itNext == m_vecEpochs.begin())
    {
        i4Index = 0;
        return (itNext->m_f8GpsSecond > f8GpsSecond) ? 1 : 0;
    }

    // 取前后两个历元中离给定时间近的一个
    std::vector<STEpoch>::const_iterator itPrev = itNext - 1;
    if (std::fabs(itPrev->m_f8GpsSecond - f8GpsSecond) <= std::fabs(itNext->m_f8GpsSecond - f8GpsSecond))
    {
        i4Index = static_cast<i4>(itPrev - m_vecEpochs.begin());
    }
    else
    {
        i4Index = static_cast<i4>(itNext - m_vecEpochs.begin());
    }
    return 0;
}

i4 CPosTrajectory::WindowOf(i4 i4Index, i4 i4N, f8& f8Begin, f8& f8End, i4& i4First, i4& i4Last) const
{
    // 入口检查：序号在范围内、N 不为负
    const i4 i4Count = static_cast<i4>(m_vecEpochs.size());
    if ((i4Count < 1) || (i4Index < 0) || (i4Index >= i4Count) || (i4N < 0))
    {
        return LV_ERR_POS;
    }
    i4First = (i4N >= i4Index) ? 0 : (i4Index - i4N);
    i4Last = (i4N >= (i4Count - 1 - i4Index)) ? (i4Count - 1) : (i4Index + i4N);
    f8Begin = m_vecEpochs[static_cast<size_t>(i4First)].m_f8GpsSecond;
    f8End = m_vecEpochs[static_cast<size_t>(i4Last)].m_f8GpsSecond;
    return 0;
}

i4 CPosTrajectory::EpochInfo(i4 i4Index, STEpochInfo& theInfo) const
{
    // 入口检查：序号在范围内
    if ((i4Index < 0) || (i4Index >= static_cast<i4>(m_vecEpochs.size())))
    {
        return LV_ERR_POS;
    }
    const STEpoch& theEpoch = m_vecEpochs[static_cast<size_t>(i4Index)];
    theInfo.m_i4Index = i4Index;
    theInfo.m_i4GpsWeek = m_i4GpsWeek;
    theInfo.m_f8GpsSecond = theEpoch.m_f8GpsSecond;
    theInfo.m_f8E = theEpoch.m_f8E;
    theInfo.m_f8N = theEpoch.m_f8N;
    theInfo.m_f8H = theEpoch.m_f8H;
    return ToBeijing(m_i4GpsWeek, theEpoch.m_f8GpsSecond, theInfo.m_strBeijing);
}

i4 CPosTrajectory::ToBeijing(i4 i4Week, f8 f8Second, std::string& strText) const
{
    // 入口检查：参数为有限数
    strText.clear();
    if (!std::isfinite(f8Second) || (i4Week < 0))
    {
        return -1;
    }

    // 北京时间的纪元秒 = GPS 周 × 604800 + 周内秒 - 闰秒差 + GPS 历元的 UTC 纪元秒 + 8 小时
    const f8 f8Epoch = static_cast<f8>(i4Week) * 604800.0 + f8Second - f8LeapSeconds + f8GpsEpochSec
        + static_cast<f8>(i4BeijingOffsetSec);
    if (!std::isfinite(f8Epoch) || (f8Epoch < 0.0) || (f8Epoch >= 4.0e11))
    {
        return -1;
    }

    // 纪元秒拆成日期与当秒时刻；毫秒四舍五入，满 1000 向秒、向天进位
    const i8 i8Whole = static_cast<i8>(std::floor(f8Epoch));
    i8 i8SecondOfDay = i8Whole % 86400;
    i8 i8Days = i8Whole / 86400;
    i4 i4Milli = static_cast<i4>(std::llround((f8Epoch - static_cast<f8>(i8Whole)) * 1000.0));
    if (i4Milli >= 1000)
    {
        i4Milli -= 1000;
        ++i8SecondOfDay;
        if (86400 == i8SecondOfDay)
        {
            i8SecondOfDay = 0;
            ++i8Days;
        }
    }
    i4 i4Year = 0;
    i4 i4Month = 0;
    i4 i4Day = 0;
    CivilFromDays(static_cast<i4>(i8Days), i4Year, i4Month, i4Day);
    const i4 i4SecondOfDay = static_cast<i4>(i8SecondOfDay);
    char arrText[40] = {};
    std::snprintf(arrText, sizeof(arrText), "%04d-%02d-%02d %02d:%02d:%02d.%03d",
        i4Year, i4Month, i4Day, i4SecondOfDay / 3600, (i4SecondOfDay / 60) % 60, i4SecondOfDay % 60, i4Milli);
    strText = arrText;
    return 0;
}

i4 CPosTrajectory::Count() const
{
    return static_cast<i4>(m_vecEpochs.size());
}

i4 CPosTrajectory::Week() const
{
    return m_i4GpsWeek;
}

f8 CPosTrajectory::MinTime() const
{
    return m_vecEpochs.empty() ? 0.0 : m_vecEpochs.front().m_f8GpsSecond;
}

f8 CPosTrajectory::MaxTime() const
{
    return m_vecEpochs.empty() ? 0.0 : m_vecEpochs.back().m_f8GpsSecond;
}

const std::vector<STEpoch>& CPosTrajectory::Epochs() const
{
    return m_vecEpochs;
}

const vec3d& CPosTrajectory::MinBound() const
{
    return m_vec3dMinBound;
}

const vec3d& CPosTrajectory::MaxBound() const
{
    return m_vec3dMaxBound;
}

vec3d CPosTrajectory::Center() const
{
    return 0.5 * (m_vec3dMinBound + m_vec3dMaxBound);
}

u8 CPosTrajectory::FileSize() const
{
    return m_u8FileSize;
}

i8 CPosTrajectory::ModifyTime() const
{
    return m_i8ModifyTime;
}

f8 CPosTrajectory::CentralMeridianDeg() const
{
    return m_f8CentralMeridianDeg;
}

f8 CPosTrajectory::FalseEastingM() const
{
    return m_f8FalseEastingM;
}

i4 CPosTrajectory::ReadText(const std::string& strPosPath, std::string& strData)
{
    strData.clear();
    std::ifstream inFile(pathcodec::ToPath(strPosPath), std::ios::binary);
    if (!inFile.is_open())
    {
        return LV_ERR_IO;
    }
    inFile.seekg(0, std::ios::end);
    const std::streamoff nSize = inFile.tellg();
    inFile.seekg(0, std::ios::beg);
    if (nSize <= 0)
    {
        return LV_ERR_POS;
    }
    strData.resize(static_cast<size_t>(nSize));
    inFile.read(&strData[0], nSize);
    const size_t u4Size = static_cast<size_t>(inFile.gcount());
    if (0 == u4Size)
    {
        strData.clear();
        return LV_ERR_POS;
    }
    strData.resize(u4Size);
    return LV_OK;
}

bool CPosTrajectory::ParseEpochLine(const char* pLine, const char* pLineEnd, f8* arrValue)
{
    const char* pCursor = pLine;
    for (i4 i = 0; i < i4PosColumnsUsed; ++i)
    {
        while ((pCursor < pLineEnd) && (0 != std::isspace(static_cast<unsigned char>(*pCursor))))
        {
            ++pCursor;
        }
        char* pNumberEnd = NULL;
        const f8 f8Value = std::strtod(pCursor, &pNumberEnd);
        if ((pNumberEnd == pCursor) || (pNumberEnd > pLineEnd) || !std::isfinite(f8Value))
        {
            return false;
        }
        arrValue[i] = f8Value;
        pCursor = pNumberEnd;
    }
    return true;
}

i4 CPosTrajectory::ParseEpochs(const std::string& strData, i4& i4WeekFirst, bool& bValid)
{
    const char* pLine = strData.data();
    const char* pDataEnd = strData.data() + strData.size();
    i4WeekFirst = -1;
    bool bHasWeek = false;
    bValid = true;
    while (pLine < pDataEnd)
    {
        const char* pLineEnd = std::strchr(pLine, '\n');
        if (NULL == pLineEnd)
        {
            pLineEnd = pDataEnd;
        }
        f8 arrValue[i4PosColumnsUsed] = {};
        if (ParseEpochLine(pLine, pLineEnd, arrValue))
        {
            // 先暂存 ECEF 坐标，Project 再投影
            STEpoch theEpoch;
            theEpoch.m_f8GpsSecond = arrValue[1];
            theEpoch.m_f8E = arrValue[2];
            theEpoch.m_f8N = arrValue[3];
            theEpoch.m_f8H = arrValue[4];
            if (!std::isfinite(arrValue[0]) || (arrValue[0] < 0.0) || (arrValue[0] > 100000.0))
            {
                bValid = false;
                m_vecEpochs.push_back(theEpoch);
                pLine = (pLineEnd == pDataEnd) ? pDataEnd : pLineEnd + 1;
                continue;
            }
            const i4 i4Week = static_cast<i4>(arrValue[0]);
            if (!bHasWeek)
            {
                i4WeekFirst = i4Week;
                bHasWeek = true;
            }
            else if (i4Week != i4WeekFirst)
            {
                bValid = false;
            }
            if (!m_vecEpochs.empty() && !(arrValue[1] > m_vecEpochs.back().m_f8GpsSecond))
            {
                bValid = false;
            }
            m_vecEpochs.push_back(theEpoch);
        }
        pLine = (pLineEnd == pDataEnd) ? pDataEnd : pLineEnd + 1;
    }
    return m_vecEpochs.empty() ? LV_ERR_POS : LV_OK;
}

i4 CPosTrajectory::Project()
{
    // ECEF -> ENH：与标定管线 EcefPosToEnh 相同的三步调用。CStation 含共享静态状态，
    // 本函数单线程执行，投影完成后不再调用 CStation。
    CStation theStation;
    CVector<f8> veTmp(3);
    theStation.SetDatumPara(CGCS2000);
    PROJECTIONPARA theProjection;
    theProjection.f8CentralMeridian = m_f8CentralMeridianDeg;
    theProjection.f8FalseEasting = m_f8FalseEastingM;
    vec3d vec3dMin = vec3d::Constant((std::numeric_limits<f8>::infinity)());
    vec3d vec3dMax = vec3d::Constant(-(std::numeric_limits<f8>::infinity)());
    for (i4 i = 0; i < static_cast<i4>(m_vecEpochs.size()); ++i)
    {
        STEpoch& theEpoch = m_vecEpochs[static_cast<size_t>(i)];
        veTmp(0) = theEpoch.m_f8E;
        veTmp(1) = theEpoch.m_f8N;
        veTmp(2) = theEpoch.m_f8H;
        theStation.SetXYZ(veTmp);
        theStation.GetENHWithL0(theProjection, veTmp);
        if (!std::isfinite(veTmp(0)) || !std::isfinite(veTmp(1)) || !std::isfinite(veTmp(2)))
        {
            m_vecEpochs.clear();
            return LV_ERR_POS;
        }
        theEpoch.m_f8E = veTmp(0);
        theEpoch.m_f8N = veTmp(1);
        theEpoch.m_f8H = veTmp(2);
        const vec3d vec3dPos(theEpoch.m_f8E, theEpoch.m_f8N, theEpoch.m_f8H);
        vec3dMin = vec3dMin.cwiseMin(vec3dPos);
        vec3dMax = vec3dMax.cwiseMax(vec3dPos);
    }
    m_vec3dMinBound = vec3dMin;
    m_vec3dMaxBound = vec3dMax;
    return LV_OK;
}

void CPosTrajectory::CivilFromDays(i4 i4Days, i4& i4Year, i4& i4Month, i4& i4Day)
{
    i4Days += 719468;
    const i4 i4Era = (i4Days >= 0 ? i4Days : i4Days - 146096) / 146097;
    const i4 i4DayOfEra = i4Days - i4Era * 146097;
    const i4 i4YearOfEra = (i4DayOfEra - i4DayOfEra / 1460 + i4DayOfEra / 36524 - i4DayOfEra / 146096) / 365;
    i4Year = i4YearOfEra + i4Era * 400;
    const i4 i4DayOfYear = i4DayOfEra - (365 * i4YearOfEra + i4YearOfEra / 4 - i4YearOfEra / 100);
    const i4 i4MonthPattern = (5 * i4DayOfYear + 2) / 153;
    i4Day = i4DayOfYear - (153 * i4MonthPattern + 2) / 5 + 1;
    i4Month = i4MonthPattern + ((i4MonthPattern < 10) ? 3 : -9);
    i4Year += (i4Month <= 2) ? 1 : 0;
}
