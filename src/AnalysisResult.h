/*
* Copyright (c) 2026, 武汉际上导航科技有限公司
* All rights reserved.
*
* 文件名称：AnalysisResult.h
* 文件标识：见《分层可视化工具详细设计_2026-11-26.md》第 1.9、1.10、7.6 节
* 摘    要：评估结果的数据结构：单元级结果、立面片、地物，以及承载它们的 STAnalysisResult。
*           单元级结果与立面片写入评估缓存；地物由单元级结果按阈值与最小面积即时生成，不缓存。
*
* 当前版本：1.0
* 作    者：wusha
* 完成日期：2026年11月27日
*/

#ifndef ANALYSIS_RESULT_H
#define ANALYSIS_RESULT_H

#include <string>
#include <vector>
#include "LayeringTypes.h"
#include "WorkspaceConfig.h"

// 单元类别
enum ENUM_CELL_CLASS
{
    ClassNone = 0,          // 未分类（没有局部地面高程参照，或两类判据都不满足）
    ClassRoad = 1,          // 路面
    ClassFacade = 2,        // 建筑立面
};

// 来源对的分组
enum ENUM_PAIR_GROUP
{
    GroupOther = 0,         // 其他：标签不是 L<k>-go / L<k>-back 形式
    GroupSameLidar = 1,     // 同雷达去/回
    GroupSameDir = 2,       // 雷达间同向
    GroupCrossDir = 3,      // 雷达间异向
};

// 一个来源在一个单元（或一个立面片）上的拟合结果（只保存有效来源）
struct STSourceFit
{
    u1 m_u1Source = 0;                          // 来源序号
    i4 m_i4SampleCount = 0;                     // 该来源在该单元的样本数
    i4 m_i4InlierCount = 0;                     // 内点数
    vec3d m_vec3dNormal = vec3d::Zero();        // 该来源自身平面的单位法向（立面片上为片平面法向）
    f8 m_f8D = 0.0;                             // 自身平面 n·p + d = 0 的 d（ENH 坐标）
    f8 m_f8BandPos = 0.0;                       // 点带位置：内点到参考平面的有向距离的中位数（m）
    f8 m_f8P10 = 0.0;                           // 有向距离的 10% 分位（m）
    f8 m_f8P90 = 0.0;                           // 有向距离的 90% 分位（m）
    f8 m_f8TMin = 0.0;                          // 内点 GPS 周内秒的最小值
    f8 m_f8TMed = 0.0;                          // 中位数
    f8 m_f8TMax = 0.0;                          // 最大值
    vec3d m_vec3dCentroid = vec3d::Zero();      // 内点质心（ENH 坐标）
    u1 m_u1NearFace = 0;                        // 是否贴近单元边界：1 表示该来源的平面离单元的面不足内点距离，
                                                // 且未能与相邻单元合并评估，点带位置可能偏小
    u1 m_u1Merged = 0;                          // 与相邻单元合并评估：1 与负侧相邻单元合并（本单元在面的正侧）；
                                                // 2 与正侧相邻单元合并（本单元在面的负侧）；0 没有合并
    u1 m_u1MergedAxis = 0;                      // 合并所沿的坐标轴（0 东、1 北、2 高程，仅在 m_u1Merged != 0 时有效）
};

// 层间错位及其来源对
struct STGap
{
    f8 m_f8Gap = 0.0;           // 层间错位（m）：各来源对 |m_b − m_a| 的最大值；有效来源不足 2 个时为 0
    f8 m_f8Signed = 0.0;        // 取到最大值的来源对的带符号差 m_b − m_a（a < b）
    i4 m_i4SourceA = -1;        // 来源对
    i4 m_i4SourceB = -1;
};

// 一个单元的评估结果（有主导平面的单元才有记录）
struct STCellResult
{
    CELLKEY m_u64Key = 0;                       // 单元键
    vec3d m_vec3dCenter = vec3d::Zero();        // 参考平面的一个点（主导来源的内点质心）
    vec3d m_vec3dNormal = vec3d::Zero();        // 参考平面法向（单位）；立面单元的朝向指向传感器一侧
    ENUM_CELL_CLASS m_emClass = ClassNone;      // 类别
    i4 m_i4DominantSource = 0;                  // 主导来源序号
    f8 m_f8GroundZ = 0.0;                       // 所在 4 m 柱的局部地面高程（m），无则为 NaN
    STGap m_theGap;                             // 单元级层间错位
    i4 m_i4FitBegin = 0;                        // 各有效来源的拟合结果在 STAnalysisResult::m_vecFits 中的起点
    i4 m_i4FitCount = 0;                        // 个数
};

// 一个立面片（立面候选单元聚合成的连通分量）
struct STFacadePatch
{
    std::vector<i4> m_vecCells;                 // 成员单元在 STAnalysisResult::m_vecCells 中的序号
    vec3d m_vec3dCenter = vec3d::Zero();        // 片平面的一个点（成员单元参考点的加权质心）
    vec3d m_vec3dNormal = vec3d::Zero();        // 片平面法向（单位）
    f8 m_f8Area = 0.0;                          // 面积（m2）
    STGap m_theGap;                             // 片级层间错位（以片平面为参考平面重算）
    f8 m_f8MaxCellGap = 0.0;                    // 成员单元层间错位的最大值（m）
    i4 m_i4MaxGapCellIndex = -1;                // 取到最大单元错位的成员单元在 m_vecCells 中的序号（无则为 -1）
    u1 m_u1NearFace = 0;                        // 是否有片级来源贴近单元边界（片内多数成员单元的该来源都贴近边界）
    i4 m_i4FitBegin = 0;                        // 片级各来源的拟合结果在 m_vecFits 中的起点
    i4 m_i4FitCount = 0;                        // 个数
};

// 地物在一个来源上的汇总
struct STFeatureSource
{
    std::string m_strLabel;                     // 来源标签
    u1 m_u1Source = 0;                          // 来源序号
    i4 m_i4SampleCount = 0;                     // 样本数（成员单元之和）
    i4 m_i4InlierCount = 0;                     // 内点数（成员单元之和）
    f8 m_f8BandPos = 0.0;                       // 点带位置（m）
    f8 m_f8Thick = 0.0;                         // 厚度 = P90 − P10（m）
    f8 m_f8TMin = 0.0;                          // 采集时刻（GPS 周内秒）的最小值
    f8 m_f8TMed = 0.0;                          // 中位数
    f8 m_f8TMax = 0.0;                          // 最大值
    i4 m_i4EpochIndex = -1;                     // 离 m_f8TMed 最近的轨迹点序号；时间超出 POS 范围时为 -1
    vec3d m_vec3dSensor = vec3d::Zero();        // 该轨迹点处的位置
};

// 地物：一个立面片，或一个由层间错位超阈值的路面单元连通成的簇
struct STFeature
{
    i4 m_i4Id = 0;                              // 地物编号（按层间错位从大到小，从 1 起）
    ENUM_CELL_CLASS m_emClass = ClassNone;      // 类别
    i4 m_i4CellCount = 0;                       // 成员单元数
    std::vector<i4> m_vecCells;                 // 成员单元在 STAnalysisResult::m_vecCells 中的序号
    f8 m_f8Area = 0.0;                          // 面积（m2）
    vec3d m_vec3dCenter = vec3d::Zero();        // 代表位置：成员单元参考点的均值
    vec3d m_vec3dNormal = vec3d::Zero();        // 参考平面法向
    STGap m_theGap;                             // 层间错位：立面片为按片平面重算的值，路面簇为成员单元的最大值
    f8 m_f8MaxCellGap = 0.0;                    // 成员单元层间错位的最大值（m）
    i4 m_i4MaxGapCellIndex = -1;                // 取到最大单元错位的成员单元在 m_vecCells 中的序号（无则为 -1）
    f8 m_f8MaxThick = 0.0;                      // 各来源点带厚度（P90 − P10）的最大值（m）
    i4 m_i4NearFaceCount = 0;                   // 参与比对的结果中贴近单元边界的个数：立面片为片级来源个数，
                                                // 路面簇为各成员单元中贴近边界的来源个数之和；不为 0 时错位可能偏小
    f8 m_f8MinE = 0.0;                          // 包围盒
    f8 m_f8MaxE = 0.0;
    f8 m_f8MinN = 0.0;
    f8 m_f8MaxN = 0.0;
    f8 m_f8MinZ = 0.0;
    f8 m_f8MaxZ = 0.0;
    std::vector<STFeatureSource> m_vecSources;  // 各来源的汇总
};

// 一次评估的完整结果
struct STAnalysisResult
{
    // 评估时的参数与数据标识（评估缓存的校验量）
    f8 m_f8CellM = 1.0;                         // 单元边长（m）
    f8 m_f8RansacTolM = 0.05;                   // RANSAC 内点距离（m）
    i4 m_i4SamplesPerCell = i4SamplesPerRow;    // 每（单元，来源）保留的样本上限
    f8 m_f8CentralMeridianDeg = 114.0;          // 投影中央经线（度）
    f8 m_f8FalseEastingM = 500000.0;            // 投影东向加常数（m）
    vec3i m_vec3iBase = vec3i::Zero();          // 单元整数号的基准
    i4 m_i4GpsWeek = 0;                         // POS 的 GPS 周
    std::string m_strPosPath;                   // POS 文件路径（规范化 UTF-8）
    u8 m_u8PosSize = 0;                         // POS 文件大小
    i8 m_i8PosTime = 0;                         // POS 修改时间
    std::vector<STSourceConfig> m_vecSources;   // 各来源
    std::vector<u8> m_vecLasSize;               // 各 LAS 的文件大小
    std::vector<std::string> m_vecLasIdentity;  // 每个来源的文件变更标识
    std::vector<i8> m_vecLasTime;               // 各 LAS 的修改时间
    u8 m_u8PointCount = 0;                      // 各来源点数之和（日志用）

    // 结果
    std::vector<STCellResult> m_vecCells;       // 有主导平面的单元，按单元键升序
    std::vector<STSourceFit> m_vecFits;         // 单元级各有效来源的拟合结果
    std::vector<STFacadePatch> m_vecPatches;    // 立面片，按首个成员单元的序号升序
};

// 按分组与类别的标定诊断汇总（同一分组下所有来源对在共同有效单元上的统计）
struct STGroupDiag
{
    ENUM_PAIR_GROUP m_emGroup = GroupOther;     // 分组
    ENUM_CELL_CLASS m_emClass = ClassNone;      // 类别（路面 / 建筑立面）
    i4 m_i4PairCellCount = 0;                   // 参与统计的（单元 × 来源对）样本数
    i4 m_i4OverThresholdCount = 0;              // 错位 ≥ 阈值的样本数
    f8 m_f8P50Gap = 0.0;                        // 绝对层间错位中位数（m）
    f8 m_f8P90Gap = 0.0;                        // 90% 分位（m）
    f8 m_f8MaxGap = 0.0;                        // 最大值（m）
};

// 按来源对与类别的标定诊断汇总（来源序号 a < b，统计两者同时有效的全部单元）
struct STPairDiag
{
    i4 m_i4SourceA = -1;                        // 来源 A 序号
    i4 m_i4SourceB = -1;                        // 来源 B 序号
    ENUM_PAIR_GROUP m_emGroup = GroupOther;     // 分组
    ENUM_CELL_CLASS m_emClass = ClassNone;      // 类别（路面 / 建筑立面）
    i4 m_i4CellCount = 0;                       // 共同有效单元数
    i4 m_i4OverThresholdCount = 0;              // 错位 ≥ 阈值的单元数
    f8 m_f8P50Gap = 0.0;                        // 绝对错位 |m_b − m_a| 的中位数（m）
    f8 m_f8P90Gap = 0.0;                        // 90% 分位（m）
    f8 m_f8MaxGap = 0.0;                        // 最大值（m）
    f8 m_f8SignedMedian = 0.0;                  // 带符号差 m_b − m_a 的中位数（m），反映系统偏移方向
};

// 按单来源与类别的点带厚度诊断汇总
struct STSourceDiag
{
    u1 m_u1Source = 0;                          // 来源序号
    ENUM_CELL_CLASS m_emClass = ClassNone;      // 类别（路面 / 建筑立面）
    i4 m_i4CellCount = 0;                       // 有效单元数
    f8 m_f8P50Thick = 0.0;                      // 点带厚度（P90 − P10）中位数（m）
    f8 m_f8P90Thick = 0.0;                      // 90% 分位（m）
    f8 m_f8MaxThick = 0.0;                      // 最大值（m）
};

// 标定诊断汇总（按当前层间错位阈值统计）
struct STDiagnosticSummary
{
    f8 m_f8GapM = 0.0;                          // 统计所用的层间错位阈值（m）
    std::vector<STGroupDiag> m_vecGroups;       // 按（分组，类别）汇总
    std::vector<STPairDiag> m_vecPairs;         // 按（来源对，类别）汇总
    std::vector<STSourceDiag> m_vecSources;     // 按（来源，类别）的点带厚度汇总
};

#endif // ANALYSIS_RESULT_H
