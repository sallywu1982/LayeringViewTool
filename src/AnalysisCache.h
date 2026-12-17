/*
* Copyright (c) 2026, 武汉际上导航科技有限公司
* All rights reserved.
*
* 文件名称：AnalysisCache.h
* 文件标识：见《分层可视化工具详细设计_2026-11-26.md》第 7.6 节
* 摘    要：评估结果缓存 <缓存目录>/analysis.bin：只存单元级结果与立面片，不存样本。
*           缓存有效的条件：文件标识正确；单元边长、RANSAC 内点距离、单元键基准、POS 的 GPS 周、
*           各来源的标签与 LAS 校验量（大小、修改时间）与当前一致。阈值与立面最小面积不在校验之列。
*
* 当前版本：1.0
* 作    者：wusha
* 完成日期：2026年11月27日
*/

#ifndef ANALYSIS_CACHE_H
#define ANALYSIS_CACHE_H

#include <string>
#include <vector>
#include "AnalysisResult.h"
#include "BinaryIo.h"

class CAnalysisCache
{
public:
    /*
    功能介绍：把评估结果写入缓存（先写临时文件，成功后改名）
    函数输入参数：strPath   - 缓存文件路径（UTF-8 字节）
                  theResult - 评估结果
    函数返回值：i4 错误码，0 成功；写失败返回 LV_ERR_IO
    */
    static i4 Save(const std::string& strPath, const STAnalysisResult& theResult);

    /*
    功能介绍：读入评估缓存；与当前的数据标识不一致时判为无效
    函数输入参数：strPath  - 缓存文件路径（UTF-8 字节）
                  theCheck - 当前的数据标识（评估参数、来源、LAS 校验量、GPS 周）
    函数输出参数：theResult - 评估结果（读入的内容）
    函数返回值：i4 错误码，0 成功；缓存不存在、损坏或与当前数据不一致返回 LV_ERR_CACHE
    */
    static i4 Load(const std::string& strPath, const STAnalysisResult& theCheck, STAnalysisResult& theResult);

private:
    /*
    功能介绍：写文件标识与数据标识（评估参数、来源、LAS 校验量、GPS 周、点数）
    函数输入参数：theWriter - 写入对象；theResult - 评估结果
    函数返回值：写入正常返回 true
    */
    static bool WriteHeader(CBinaryWriter& theWriter, const STAnalysisResult& theResult);

    /*
    功能介绍：读文件标识与数据标识
    函数输入参数：theReader - 读入对象
    函数输出参数：theResult - 数据标识部分
    函数返回值：读到文件末尾之前且文件标识正确返回 true
    */
    static bool ReadHeader(CBinaryReader& theReader, STAnalysisResult& theResult);

    /*
    功能介绍：比较两份数据标识是否一致（评估参数按容差比较，其余逐项相等）
    函数输入参数：theA、theB - 两份数据标识
    函数返回值：一致返回 true
    */
    static bool SameHeader(const STAnalysisResult& theA, const STAnalysisResult& theB);

    /*
    功能介绍：写全部单元结果（含各单元的拟合结果）
    函数输入参数：theWriter - 写入对象；theResult - 评估结果
    函数返回值：写入正常返回 true
    */
    static bool WriteCells(CBinaryWriter& theWriter, const STAnalysisResult& theResult);

    /*
    功能介绍：写全部立面片（含片级拟合结果）
    函数输入参数：theWriter - 写入对象；theResult - 评估结果
    函数返回值：写入正常返回 true
    */
    static bool WritePatches(CBinaryWriter& theWriter, const STAnalysisResult& theResult);

    /*
    功能介绍：读全部单元结果（含拟合结果）
    函数输入参数：theReader - 读入对象
    函数输出参数：theResult - 单元结果与拟合结果
    函数返回值：读取正常返回 true
    */
    static bool ReadCells(CBinaryReader& theReader, STAnalysisResult& theResult);

    /*
    功能介绍：读全部立面片；成员单元键换算成单元序号
    函数输入参数：theReader - 读入对象
    函数输出参数：theResult - 立面片与片级拟合结果
    函数返回值：读取正常返回 true
    */
    static bool ReadPatches(CBinaryReader& theReader, STAnalysisResult& theResult);

    /*
    功能介绍：读一个立面片的片平面、面积、层间错位与片级拟合结果（成员单元已由调用方读入）
    函数输入参数：theReader - 读入对象；theResult - 评估结果
    函数输出参数：thePatch  - 立面片（片级拟合结果的起点与个数在此填入）
                  theResult - m_vecFits 追加片级拟合结果
    函数返回值：读取正常返回 true
    */
    static bool ReadPatchBody(CBinaryReader& theReader, STAnalysisResult& theResult, STFacadePatch& thePatch);

    /*
    功能介绍：写若干个来源的拟合结果
    函数输入参数：theWriter - 写入对象；vecFits - 拟合结果；i4Begin、i4Count - 范围
    */
    static void WriteFits(CBinaryWriter& theWriter, const std::vector<STSourceFit>& vecFits, i4 i4Begin, i4 i4Count);

    /*
    功能介绍：读若干个来源的拟合结果，追加到 vecFits 末尾
    函数输入参数：theReader - 读入对象；i4Count - 个数
    函数输出参数：vecFits - 拟合结果
    函数返回值：读取正常返回 true
    */
    static bool ReadFits(CBinaryReader& theReader, i4 i4Count, std::vector<STSourceFit>& vecFits);

    static constexpr char arrMagic[8] = {'L', 'V', 'L', 'A', 'N', 'A', '0', '5'};   // 文件标识
    static constexpr f8 f8Epsilon = 1.0e-9;           // 评估参数比较的容差
    static constexpr u4 u4MaxCount = 100000000;       // 计数上限，超过判为缓存损坏
};

#endif // ANALYSIS_CACHE_H
