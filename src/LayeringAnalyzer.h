/*
* Copyright (c) 2026, 武汉际上导航科技有限公司
* All rights reserved.
*
* 文件名称：LayeringAnalyzer.h
* 文件标识：见《分层可视化工具详细设计_2026-11-26.md》第 4、6、7 章及“实现与设计的差异”一节
* 摘    要：分层评估。由各来源的单元统计表得到单元级结果（各来源平面、点带位置、层间错位、
*           采集时刻）、局部地面高程、路面/立面分类与立面片；再按阈值与立面最小面积生成地物。
*           评估分两步：Evaluate 需要样本，结果可缓存；BuildFeatures 只用单元级结果与立面片，
*           改阈值、改最小面积时即时重算。
*           同一表面跨在单元边界两侧时，落入单元的只是各来源点云被截断的一部分，平面位置会有偏；
*           这类单元改为与边界另一侧的相邻单元合并评估（样本按它代表的点数加权），见 MergeNeighbor。
*
* 当前版本：1.0
* 作    者：wusha
* 完成日期：2026年11月27日
*/

#ifndef LAYERING_ANALYZER_H
#define LAYERING_ANALYZER_H

#include <atomic>
#include <unordered_map>
#include <vector>
#include "AnalysisResult.h"
#include "CellAccumulator.h"
#include "PosTrajectory.h"
#include "RansacPlane.h"

// 评估参数
struct STEvaluateParams
{
    f8 m_f8CellM = 1.0;                          // 单元边长（m）
    vec3i m_vec3iBase = vec3i::Zero();           // 单元整数号的基准
    f8 m_f8RansacTolM = 0.05;                    // RANSAC 内点距离（m）
    i4 m_i4ThreadCount = 1;                      // 评估线程数
    const CPosTrajectory* m_pTrajectory = NULL;  // 轨迹（立面法向朝向用），可为空
    std::function<bool(i4 i4Percent)> m_fnProgress;   // 进度回调（从评估线程调用，须线程安全；返回 false 表示取消），可为空
};

// 生成地物的参数
struct STBuildParams
{
    f8 m_f8GapM = 0.10;                          // 层间错位阈值（m）
    f8 m_f8FacadeMinAreaM2 = 10.0;               // 立面最小面积（m2）
    const CPosTrajectory* m_pTrajectory = NULL;  // 轨迹（采集时刻对应的轨迹点），不可为空
};

class CLayeringAnalyzer
{
private:
    // 一个来源在一个单元上的拟合工作量（EvaluateCell 的中间量）
    struct STFitWork
    {
        u1 m_u1Source = 0;                               // 来源序号
        i4 m_i4SampleCount = 0;                          // 样本数（本单元的，不含合并进来的）
        i4 m_i4InlierCount = 0;                          // 内点数
        bool m_bValid = true;                            // 是否为有效来源（通过内点判据且与主导平面夹角 ≤ 15°）
        bool m_bNearFace = false;                        // 是否贴近单元边界且未能与相邻单元合并评估
        u1 m_u1Merged = 0;                               // 与相邻单元合并评估：1 与负侧相邻单元合并（本单元在面的正侧）；
                                                        // 2 与正侧相邻单元合并（本单元在面的负侧）；0 没有合并
        u1 m_u1MergedAxis = 0;                           // 合并所沿的坐标轴（0 东、1 北、2 高程）
        i4 m_i4NearAxis = -1;                            // 贴近的面所在的坐标轴（0 东、1 北、2 高程），-1 不贴近
        i4 m_i4NearSide = 0;                             // 贴近的面在哪一侧：+1 正侧，-1 负侧
        vec3d m_vec3dNormal = vec3d::Zero();             // 自身平面法向（已与主导来源同向）
        f8 m_f8D = 0.0;                                  // 自身平面 n·p + d = 0 的 d（ENH 坐标）
        vec3d m_vec3dCentroid = vec3d::Zero();           // 内点质心（ENH 坐标）
        std::vector<vec3d> m_vecInlierPoints;            // 内点（ENH 坐标）
        std::vector<f8> m_vecInlierTimes;                // 内点的 GPS 周内秒
        std::vector<f8> m_vecInlierWeights;              // 各内点的权重（每个样本代表它所在单元内的点数；未合并时全为 1）
    };

    // 评估过程中的临时量（每个评估线程一份）
    struct STEvalContext
    {
        std::vector<vec3d> m_vecPoints;                  // 正在处理的样本（相对单元中心的坐标；合并评估时含相邻单元的样本）
        std::vector<f8> m_vecTimes;                      // 样本的 GPS 周内秒
        STRansacResult m_theRansac;                      // RANSAC 结果
        std::vector<STFitWork> m_vecWork;                // 本单元各来源的工作量
        std::vector<STSourceFit> m_vecCellFits;          // 本单元各有效来源的拟合结果
        vec3d m_vec3dRefNormal = vec3d::Zero();          // 本单元的参考平面法向
        vec3d m_vec3dRefCenter = vec3d::Zero();          // 本单元的参考平面上的点
        const std::vector<const STStatsRow*>* m_pvecRows = NULL;   // 按行键升序的全部统计行（合并评估时查相邻单元）
    };

    // 一个评估线程的输出
    struct STEvalOutput
    {
        std::vector<STCellResult> m_vecCells;            // 本段各单元的结果
        std::vector<STSourceFit> m_vecFits;              // 本段各单元的拟合结果
        std::atomic<size_t>* m_pu4Done = NULL;           // 各线程共用的“已评估统计行数”
        std::atomic<i4>* m_pi4LastPercent = NULL;        // 各线程共用的“上次报告的进度”
        std::atomic<bool>* m_pbCancel = NULL;            // 各线程共用的取消标志
    };

    // 地物生成时按来源累计的中间量
    struct STSourceSum
    {
        i4 m_i4SampleCount = 0;                          // 样本数之和
        i4 m_i4InlierCount = 0;                          // 内点数之和
        std::vector<f8> m_vecBand;                       // 各成员单元的点带位置
        std::vector<f8> m_vecThick;                      // 各成员单元的厚度
        std::vector<f8> m_vecTMin;                       // 各成员单元的最小采集时刻
        std::vector<f8> m_vecTMed;                       // 各成员单元的中位采集时刻
        std::vector<f8> m_vecTMax;                       // 各成员单元的最大采集时刻
    };

public:
    /*
    功能介绍：评估：由各来源的统计表得到单元级结果（参考平面、各来源点带位置与采集时刻、
              层间错位）、局部地面高程、路面/立面分类与立面片，写入 theResult。
              各单元的 RANSAC 用由单元键与来源序号散列得到的固定种子，结果与线程数无关
    函数输入参数：mapRows    - 各来源汇总后的统计表（评估期间只读）
                  theParams  - 评估参数
    函数输出参数：theResult  - 单元级结果与立面片（数据标识中的来源、LAS 校验量由调用方填好）
    函数返回值：i4 错误码，0 成功；参数非法返回 LV_ERR_CONFIG；没有一个单元有主导平面返回 LV_ERR_NO_DATA
    */
    i4 Evaluate(const CCellAccumulator::RowMap& mapRows, const STEvaluateParams& theParams,
                STAnalysisResult& theResult);

    /*
    功能介绍：由单元级结果与立面片，按层间错位阈值与立面最小面积生成地物
              （立面片：面积达标且片错位或成员单元最大错位达标；路面：错位达标的路面单元按 6 邻域连通成簇），
              结果按层间错位从大到小排序并从 1 起编号
    函数输入参数：theResult  - 评估结果
                  theParams  - 阈值、最小面积、轨迹
    函数输出参数：vecFeatures - 地物列表
    函数返回值：i4 错误码，0 成功（没有达标的地物时列表为空）；参数非法返回 LV_ERR_CONFIG
    */
    i4 BuildFeatures(const STAnalysisResult& theResult, const STBuildParams& theParams,
                     std::vector<STFeature>& vecFeatures) const;

    /*
    功能介绍：按两个来源标签解析出的雷达号与方向，求来源对的分组（详细设计 7.5）
    函数输入参数：theSourceA、theSourceB - 两个来源
    函数返回值：分组
    */
    static ENUM_PAIR_GROUP PairGroup(const STSourceConfig& theSourceA, const STSourceConfig& theSourceB);

    /*
    功能介绍：取来源对分组的文字（同雷达去/回、雷达间同向、雷达间异向、其他）
    函数输入参数：emGroup - 分组
    函数返回值：文字
    */
    static std::string PairGroupText(ENUM_PAIR_GROUP emGroup);

    /*
    功能介绍：由单元级评估结果生成标定诊断汇总：按分组、按来源对（含带符号中位差）及按单来源点带厚度，
              分别统计路面与建筑立面单元的 P50、P90、最大值与超阈值个数
    函数输入参数：theResult - 评估结果
                  f8GapM    - 层间错位阈值（m）
    函数输出参数：theSummary - 标定诊断汇总
    */
    static void BuildDiagnostics(const STAnalysisResult& theResult, f8 f8GapM, STDiagnosticSummary& theSummary);

    /*
    功能介绍：按单元键在单元结果中二分查找（单元结果按单元键升序）
    函数输入参数：vecCells - 单元结果；i8Key - 单元键
    函数返回值：单元的序号；找不到返回 -1
    */
    static i4 FindCell(const std::vector<STCellResult>& vecCells, CELLKEY i8Key);

    /*
    功能介绍：单元沿某一坐标轴平移一格后的单元键
    函数输入参数：i8Key  - 单元键
                  i4Axis - 坐标轴（0 东、1 北、2 高程）
                  i4Step - 平移的格数（正负皆可）
    函数返回值：平移后的单元键；越出可表示范围时返回原键
    */
    static CELLKEY NeighborKey(CELLKEY i8Key, i4 i4Axis, i4 i4Step);

    /*
    功能介绍：已升序排序的数组取分位数（下标四舍五入，不做插值）
    函数输入参数：vecSorted - 升序数组；f8Q - 分位（0~1）
    函数返回值：分位值
    */
    static f8 Quantile(const std::vector<f8>& vecSorted, f8 f8Q);

private:
    /*
    功能介绍：对已按行键升序的统计行做评估：分段并行求各单元结果，合并去重后估计局部地面高程、
              分类、聚合立面片
    函数输入参数：vecRows   - 按行键升序的统计行指针
                  theParams - 评估参数
    函数输出参数：theResult - 评估结果
    函数返回值：i4 错误码，0 成功；没有一个单元有主导平面返回 LV_ERR_NO_DATA
    */
    i4 EvaluateSorted(const std::vector<const STStatsRow*>& vecRows, const STEvaluateParams& theParams,
                      STAnalysisResult& theResult);

    /*
    功能介绍：把一个评估线程的输出并入评估结果（拟合结果的起点加上偏移）
    函数输入参数：theOutput - 一个线程的输出
    函数输出参数：theResult - 评估结果
    */
    static void AppendOutput(const STEvalOutput& theOutput, STAnalysisResult& theResult);

    /*
    功能介绍：评估线程报告进度：累计已评估的统计行数，换算成百分比，每涨 1% 调用一次进度回调；
              回调返回 false 时置取消标志
    函数输入参数：theOutput - 本段的输出（进度与取消标志的指针）
                  u4Total   - 统计行总数
                  u4Add     - 本次新增的已评估行数
    */
    void ReportEval(STEvalOutput& theOutput, size_t u4Total, size_t u4Add) const;

    /*
    功能介绍：评估统计行的一个连续段（段边界不拆开同一单元的行）
    函数输入参数：vecRows - 按行键升序的统计行指针；u4Begin、u4End - 段的起止（半开区间）
    函数输出参数：theOutput - 本段的单元结果与拟合结果
    函数返回值：i4 错误码，0 成功；被取消返回 LV_ERR_CANCELLED
    */
    i4 EvaluateRange(const std::vector<const STStatsRow*>& vecRows, size_t u4Begin, size_t u4End,
                     STEvalOutput& theOutput);

    /*
    功能介绍：评估一个单元：各来源分别做 RANSAC，取主导平面与参考平面，算各有效来源的点带位置、
              采集时刻与层间错位
    函数输入参数：ppRows     - 本单元各来源的统计行；i4RowCount - 行数
                  theContext - 临时量（函数间传递本单元的工作量与参考平面）
    函数输出参数：theCell    - 单元结果（m_u64Key 须已填好）
                  theContext - m_vecCellFits 为本单元各有效来源的拟合结果（按来源序号升序）
    函数返回值：i4 错误码，0 成功；没有来源满足内点判据返回 LV_ERR_RANSAC
    */
    i4 EvaluateCell(const STStatsRow* const* ppRows, i4 i4RowCount, STCellResult& theCell,
                    STEvalContext& theContext) const;

    /*
    功能介绍：对一个来源的样本做 RANSAC；通过内点判据（样本 ≥ 8；内点 ≥ 6 且占样本 ≥ 40%）
              时把结果加入 theContext.m_vecWork；贴近单元边界的先与相邻单元合并评估
    函数输入参数：theRow      - 该来源在本单元的统计行
                  vec3dCenter - 单元中心（ENH 坐标）
    函数输出参数：theContext  - 样本、RANSAC 结果、工作量
    */
    void FitOneSource(const STStatsRow& theRow, const vec3d& vec3dCenter, STEvalContext& theContext) const;

    /*
    功能介绍：合并评估：把贴近的那一面另一侧相邻单元里同一来源的样本并进来重做 RANSAC。
              合并后的平面须仍贴近那一面（两侧是同一个表面），且相邻单元须有足够的内点；
              采用时内点带权重（每个样本代表它所在单元内的点数），点带位置按加权分位数算
    函数输入参数：theRow      - 本来源在本单元的统计行
                  vec3dCenter - 本单元中心（ENH 坐标）
    函数输出参数：theWork     - 本来源的工作量（theContext 须已装入本单元的样本；合并成功时
                              m_bNearFace 清零、m_u1Merged 记下合并方向、内点与权重换成合并后的）
                  theContext  - 样本、RANSAC 结果
    */
    void MergeNeighbor(STFitWork& theWork, const STStatsRow& theRow, const vec3d& vec3dCenter,
                       STEvalContext& theContext) const;

    /*
    功能介绍：确定主导来源（内点最多），统一各来源法向的朝向，剔除与主导平面夹角超过 15° 的来源，
              求参考平面（法向按内点数加权；位置取主导来源的内点质心）
    函数输出参数：theContext - m_vecWork（已排序、已标注有效性）、m_vec3dRefNormal、m_vec3dRefCenter
    */
    void MakeReferencePlane(STEvalContext& theContext) const;

    /*
    功能介绍：对本单元各有效来源算点带位置、厚度、采集时刻（以参考平面为准）
    函数输入参数：theContext - 工作量与参考平面
    函数输出参数：vecFits    - 各有效来源的拟合结果（按来源序号升序）
    */
    void MeasureBands(const STEvalContext& theContext, std::vector<STSourceFit>& vecFits) const;

    /*
    功能介绍：对一个有效来源算点带位置、厚度、采集时刻（以参考平面为准），分位数按内点权重取
    函数输入参数：theWork    - 该来源的工作量
                  theContext - 参考平面
    函数输出参数：theFit     - 拟合结果
    */
    void MeasureSource(const STFitWork& theWork, const STEvalContext& theContext, STSourceFit& theFit) const;

    /*
    功能介绍：求一组有效来源两两之间的层间错位，取最大值及其来源对
    函数输入参数：vecFits - 拟合结果（按来源序号升序）；i4Begin、i4Count - 范围
    函数输出参数：theGap  - 层间错位、带符号差、来源对（有效来源不足 2 个时全为零）
    */
    static void ComputeGap(const std::vector<STSourceFit>& vecFits, i4 i4Begin, i4 i4Count, STGap& theGap);

    /*
    功能介绍：同一表面跨在单元边界两侧时，边界两边的单元各自与对方合并评估，结果相同：
              保留正侧单元的结果，丢弃负侧单元的结果（负侧单元的全部有效来源都来自合并评估时才丢弃）
    函数输出参数：theResult - 单元结果与拟合结果被原地压缩
    */
    static void DropDuplicateMerged(STAnalysisResult& theResult);

    /*
    功能介绍：估计局部地面高程：水平候选单元按 4 个单元见方的柱分组，柱内取“最低且有支撑”
              的高程（其上方 0.3 m 内还有候选单元），结果存入 m_mapGround
    函数输入参数：vecCells - 单元结果
    函数返回值：i4 错误码，0 成功
    */
    i4 EstimateGround(const std::vector<STCellResult>& vecCells);

    /*
    功能介绍：柱内高程从小到大排好后，取“最低且有支撑”的高程；都不满足取最低的
    函数输入参数：vecSorted - 升序的高程
    函数返回值：地面高程
    */
    static f8 GroundOfColumn(const std::vector<f8>& vecSorted);

    /*
    功能介绍：查某个柱的地面高程；该柱没有候选单元时取周围 8 个柱的中位数；都没有返回 NaN
    函数输入参数：i4ColI、i4ColJ - 柱的整数号
    函数返回值：地面高程（m）
    */
    f8 GroundZOfColumn(i4 i4ColI, i4 i4ColJ) const;

    /*
    功能介绍：按单元类别（路面、立面）给单元结果分类；路面单元里自身平面不在路面离地范围内的
              来源不再参与比对（它看到的是另一个表面，如车顶），层间错位在删除后重算；
              立面单元的法向统一成指向传感器一侧
    函数输出参数：theResult - m_vecCells 的类别、地面高程、法向、层间错位；m_vecFits 被原地压缩
    */
    void ClassifyCells(STAnalysisResult& theResult);

    /*
    功能介绍：把一个立面单元的法向统一成指向传感器一侧（传感器取主导来源中位采集时刻的轨迹点位置）
    函数输出参数：theResult - 评估结果（法向翻转时同步翻转对应拟合结果的带符号距离）
                  theCell   - 法向与带符号差（必要时取反）
    */
    void OrientTowardSensor(STAnalysisResult& theResult, STCellResult& theCell) const;

    /*
    功能介绍：立面聚合：立面单元中相邻（水平 8 邻域同层或上下相邻一层）、法向夹角 ≤ 10° 且共面
              （参考点到对方平面的距离 ≤ 0.1 m）的用并查集连成片，每个连通分量生成一个立面片，
              并在统一片平面上重算片级拟合与层间错位
    函数输入参数：vecRows   - 按行键升序的全部统计行
    函数输出参数：theResult - m_vecPatches 与追加到 m_vecFits 末尾的片级拟合结果
    函数返回值：i4 错误码，0 成功
    */
    i4 BuildPatches(const std::vector<const STStatsRow*>& vecRows, STAnalysisResult& theResult);

    /*
    功能介绍：把一个立面单元与它的相邻单元（水平 8 邻域同层、上下相邻一层）中能并入同一片的连边
    函数输入参数：theResult   - 评估结果
                  vecMember   - 单元序号到立面候选编号的对照（不是立面单元为 -1）
                  i4Candidate - 本单元的候选编号
                  i4CellIndex - 本单元的序号
    函数输出参数：vecParent   - 并查集的父节点数组
    */
    void UnionNeighbors(const STAnalysisResult& theResult, const std::vector<i4>& vecMember, i4 i4Candidate,
                        i4 i4CellIndex, std::vector<i4>& vecParent) const;

    /*
    功能介绍：把一个路面单元与它 6 邻域中同属达标路面单元的邻居连边
              （参数含义同 UnionNeighbors，vecMember 为单元序号到路面候选编号的对照）
    */
    void UnionRoadNeighbors(const STAnalysisResult& theResult, const std::vector<i4>& vecMember, i4 i4Candidate,
                            i4 i4CellIndex, std::vector<i4>& vecParent) const;

    /*
    功能介绍：把并查集的各连通分量列成成员表
    函数输入参数：vecParent   - 父节点数组
                  vecCandidate - 候选编号到单元序号的对照
    函数输出参数：vecGroups   - 各连通分量的成员单元序号（升序；空分组对应没有成员的根）
    */
    static void GroupMembers(const std::vector<i4>& vecParent, const std::vector<i4>& vecCandidate,
                             std::vector<std::vector<i4>>& vecGroups);

    /*
    功能介绍：判断两个立面单元能否并入同一片（法向夹角 ≤ 10°，且互相对方平面的距离 ≤ 0.1 m）
    函数输入参数：theCellA、theCellB - 两个单元
    函数返回值：能并入返回 true
    */
    static bool CanJoin(const STCellResult& theCellA, const STCellResult& theCellB);

    /*
    功能介绍：由一个连通分量的成员单元生成立面片：片平面（法向按内点数加权、位置取参考点的加权质心）、
              面积、在统一片平面上重算的片级拟合与层间错位，以及成员单元最大错位
    函数输入参数：vecRows    - 按行键升序的全部统计行
                  vecMembers - 成员单元的序号
    函数输出参数：theResult  - 评估结果（追加片级拟合结果）
                  thePatch   - 立面片
    */
    void MakePatch(const std::vector<const STStatsRow*>& vecRows, const std::vector<i4>& vecMembers,
                   STAnalysisResult& theResult, STFacadePatch& thePatch) const;

    /*
    功能介绍：由达标（面积、错位）的立面片生成地物
    函数输入参数：theResult、theParams
    函数输出参数：vecFeatures - 追加立面地物
    */
    void BuildFacadeFeatures(const STAnalysisResult& theResult, const STBuildParams& theParams,
                             std::vector<STFeature>& vecFeatures) const;

    /*
    功能介绍：把层间错位达标的路面单元按 6 邻域连通成簇，生成路面地物
    函数输入参数：theResult、theParams
    函数输出参数：vecFeatures - 追加路面地物
    */
    void BuildRoadFeatures(const STAnalysisResult& theResult, const STBuildParams& theParams,
                           std::vector<STFeature>& vecFeatures) const;

    /*
    功能介绍：由一个路面连通分量生成路面地物：面积、层间错位（成员单元的最大值及其来源对）、
              参考平面法向（按内点数加权）
    函数输入参数：vecMembers - 成员单元序号
                  theResult、theParams
    函数输出参数：theFeature - 路面地物
    */
    void MakeRoadFeature(const std::vector<i4>& vecMembers, const STAnalysisResult& theResult,
                         const STBuildParams& theParams, STFeature& theFeature) const;

    /*
    功能介绍：补全地物的公共部分：贴近单元边界的成员单元数、各来源的汇总、代表位置、包围盒、
              各来源对应的轨迹点序号与传感器位置
              （调用方须先填好类别、成员单元、面积、层间错位、最大单元错位、法向）
    函数输入参数：theResult、theParams
    函数输出参数：theFeature - 地物
    */
    void CompleteFeature(const STAnalysisResult& theResult, const STBuildParams& theParams,
                         STFeature& theFeature) const;

    /*
    功能介绍：把各成员单元在某来源上的拟合结果汇总成地物在该来源上的汇总
              （样本数、内点数取和；点带位置、厚度、采集时刻取各成员单元的中位数与极值）
    函数输入参数：theResult - 评估结果；vecCells - 成员单元序号；u1Source - 来源序号
    函数输出参数：theSource - 汇总；没有成员单元在该来源上有效时 m_i4SampleCount 为 0
    */
    void SummarizeSource(const STAnalysisResult& theResult, const std::vector<i4>& vecCells, u1 u1Source,
                         STFeatureSource& theSource) const;

    /*
    功能介绍：补全地物的代表位置、包围盒与各来源对应的轨迹点序号、传感器位置
    函数输入参数：theResult     - 评估结果
                  theTrajectory - 轨迹
    函数输出参数：theFeature    - 地物（成员单元、各来源汇总须已填好）
    */
    void FinishFeature(const STAnalysisResult& theResult, const CPosTrajectory& theTrajectory,
                       STFeature& theFeature) const;

    /*
    功能介绍：求并查集中某节点的根（路径折半）
    函数输入参数：vecParent - 父节点数组；i4Index - 节点
    函数返回值：根节点
    */
    static i4 FindRoot(std::vector<i4>& vecParent, i4 i4Index);

    /*
    功能介绍：合并并查集中的两个节点（编号小的根作合并后的根）
    函数输出参数：vecParent - 父节点数组
    */
    static void UnionRoot(std::vector<i4>& vecParent, i4 i4A, i4 i4B);

    /*
    功能介绍：判断一个来源的平面是否贴近单元边界：在其法向最贴近的坐标轴上，内点质心离单元的面
              不足内点距离
    函数输入参数：vec3dNormal      - 该来源平面的单位法向
                  vec3dCentroidRel - 内点质心（相对单元中心）
                  f8HalfCellM      - 单元的半边长（m）
                  f8TolM           - 内点距离（m）
    函数返回值：0 不贴近；否则为 (坐标轴序号 + 1) × 面的方向（贴近正侧的面为正，负侧为负）
    */
    static i4 NearFaceCode(const vec3d& vec3dNormal, const vec3d& vec3dCentroidRel, f8 f8HalfCellM, f8 f8TolM);

    /*
    功能介绍：由立面片生成地物的来源汇总（优先使用片平面上统一重算的片级拟合结果）
    函数输入参数：theResult  - 评估结果
                  thePatch   - 立面片
                  theParams  - 生成参数
    函数输出参数：theFeature - 立面地物
    */
    void CompleteFacadeFeature(const STAnalysisResult& theResult, const STFacadePatch& thePatch,
                               const STBuildParams& theParams, STFeature& theFeature) const;

    /*
    功能介绍：求一个单元的 RANSAC 随机数种子（单元键与来源序号散列，使结果与遍历顺序无关）
    函数返回值：种子
    */
    static u8 SeedOf(CELLKEY i8Key, u1 u1Source);

    /*
    功能介绍：带权重的分位数：按下标数组给定的顺序累加权重，取累计权重首次达到“分位 × 总权重”的值
              （调用方先把值连同下标排好序）
    函数输入参数：vecValue   - 值
                  vecWeight  - 各值的权重（与 vecValue 等长）
                  vecOrder   - 按值升序的下标
                  f8Q        - 分位（0~1）
    函数返回值：分位值；没有值时返回 0
    */
    static f8 WeightedQuantile(const std::vector<f8>& vecValue, const std::vector<f8>& vecWeight,
                               const std::vector<i4>& vecOrder, f8 f8Q);

    /*
    功能介绍：柱的整数号拼成键
    函数输入参数：i4ColI、i4ColJ - 柱的整数号
    函数返回值：键
    */
    static u8 ColumnKey(i4 i4ColI, i4 i4ColJ);

    /*
    功能介绍：整数除法向下取整（负数也向下）
    函数输入参数：i4Value - 被除数；i4Divisor - 除数（正数）
    函数返回值：商
    */
    static i4 FloorDiv(i4 i4Value, i4 i4Divisor);

    /*
    功能介绍：把数组排序后取中位数
    函数输出参数：vecValue - 数组（函数内排序）
    函数返回值：中位数；数组为空返回 0
    */
    static f8 Median(std::vector<f8>& vecValue);

    /*
    功能介绍：取来源序号对应的标签（序号超范围时为空串）
    函数输入参数：theResult - 评估结果；u1Source - 来源序号
    函数返回值：标签
    */
    static std::string SourceLabel(const STAnalysisResult& theResult, u1 u1Source);

    // 立面聚合的相邻关系：水平 8 邻域同层、上下相邻一层（di、dj、dk，单位：单元）
    static constexpr i4 arrFacadeOffset[10][3] = {
        {-1, -1, 0}, {-1, 0, 0}, {-1, 1, 0}, {0, -1, 0}, {0, 1, 0}, {1, -1, 0}, {1, 0, 0}, {1, 1, 0}, {0, 0, -1}, {0, 0, 1}};
    // 路面连通的 6 邻域（di、dj、dk，单位：单元）
    static constexpr i4 arrRoadOffset[6][3] = {
        {-1, 0, 0}, {1, 0, 0}, {0, -1, 0}, {0, 1, 0}, {0, 0, -1}, {0, 0, 1}};
    // 三个坐标轴上的单位位移
    static const vec3d arrAxisUnit[3];

    static constexpr i4 i4MinSamples = 8;                  // 来源有效的最少样本数
    static constexpr i4 i4MinInliers = 6;                  // 来源有效的最少内点数
    static constexpr i4 i4MinNeighborInliers = 3;          // 合并评估时相邻单元至少要有这么多个内点
    static constexpr f8 f8MinInlierRatio = 0.40;           // 内点占样本的最少比例
    static constexpr f8 f8MinAlignDot = 0.965925826289068; // 来源法向与主导平面夹角 ≤ 15°（cos 15°）
    static constexpr f8 f8RoadNzMin = 0.9;                 // 路面：|nz| ≥ 0.9
    static constexpr f8 f8FacadeNzMax = 0.3;               // 立面：|nz| ≤ 0.3
    static constexpr f8 f8RoadLowM = -0.3;                 // 路面：离局部地面 −0.3 m
    static constexpr f8 f8RoadHighM = 0.5;                 // 路面：离局部地面 +0.5 m
    static constexpr f8 f8FacadeMinHeightM = 0.5;          // 立面：高于局部地面 0.5 m
    static constexpr f8 f8GroundSupportM = 0.3;            // 地面高程的支撑范围
    static constexpr i4 i4ColCells = 4;                    // 地面柱的边长：4 个单元
    static constexpr f8 f8FacadeAngleDot = 0.984807753012208;   // 立面聚合：法向夹角 ≤ 10°（cos 10°）
    static constexpr f8 f8FacadePlaneTolM = 0.1;           // 立面聚合：共面偏差 ≤ 0.1 m
    static constexpr f8 f8Epsilon = 1.0e-10;               // 浮点比较容差
    static constexpr u1 u1RemovedSource = 0xFF;            // 分类时给“不参与比对的来源”打的记号

    const STEvaluateParams* m_pParams = NULL;      // Evaluate 期间的评估参数（各线程只读）
    std::unordered_map<u8, f8> m_mapGround;        // 各地面柱的地面高程（ClassifyCells 期间有效）
};

#endif // LAYERING_ANALYZER_H
