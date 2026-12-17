/*
* Copyright (c) 2026, 武汉际上导航科技有限公司
* All rights reserved.
*
* 文件名称：Pipeline.h
* 文件标识：见《分层可视化工具详细设计_2026-11-26.md》第 10、13 章
* 摘    要：流程编排。Open 按图 13-1 打开工作区并评估（读配置与 POS、解析 LAS 文件头、
*           判断评估结果缓存、必要时扫描全部 LAS 并评估、写出缓存、生成地物列表）；
*           其余接口提供地物列表重算、按轨迹点查时间窗内的点、取地物的全分辨率点、导出 CSV。
*           本类不含界面；界面模块通过后台线程调用 Open 与各查询。
*
* 当前版本：1.0
* 作    者：wusha
* 完成日期：2026年11月27日
*/

#ifndef PIPELINE_H
#define PIPELINE_H

#include <atomic>
#include <fstream>
#include <functional>
#include <memory>
#include <mutex>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <vector>
#include "AnalysisCache.h"
#include "CellAccumulator.h"
#include "LayeringAnalyzer.h"
#include "LasTimeIndex.h"
#include "PosTrajectory.h"
#include "WorkspaceConfig.h"

// 进度回调：参数为 0~100 与阶段文字；返回 false 表示取消
typedef std::function<bool(i4 i4Percent, const std::string& strStage)> PROGRESSFN;

// 一个轨迹点时间窗内的点
struct STWindowQuery
{
    i4 m_i4Index = 0;                     // 轨迹点序号
    i4 m_i4First = 0;                     // 时间窗两端实际取到的轨迹点序号
    i4 m_i4Last = 0;
    f8 m_f8Begin = 0.0;                   // 时间窗起止（GPS 周内秒，闭区间）
    f8 m_f8End = 0.0;
    std::vector<vec3d> m_vecPoints;       // 窗内的点（ENH 坐标）
    std::vector<u1> m_vecSources;         // 各点的来源序号
    std::vector<i4> m_vecCounts;          // 各来源的点数
    i4 m_i4Code = 0;                      // 查询的错误码（0 成功；失败时点为空）
};

// 选中地物的全分辨率点与全分辨率精算指标
struct STFeatureQuery
{
    i4 m_i4Id = 0;                        // 地物编号
    std::vector<vec3d> m_vecPoints;       // 点（ENH 坐标）
    std::vector<u1> m_vecSources;         // 各点的来源序号
    std::vector<u1> m_vecInliers;         // 各点是否内点（1 内点，0 外点）
    std::vector<i4> m_vecCounts;          // 各来源的总点数
    std::vector<i4> m_vecInlierCounts;    // 各来源的全分辨率内点数
    bool m_bHasExact = false;             // 是否求出了有效的全分辨率精算层间错位
    STGap m_theExactGap;                  // 基于全分辨率内点重算的精确层间错位
    std::vector<f8> m_vecExactBandPos;    // 各来源全分辨率精算点带位置（m，无则为 NaN）
    std::vector<f8> m_vecExactThick;      // 各来源全分辨率精算点带厚度 P90 − P10（m，无则为 NaN）
    i4 m_i4Code = 0;                      // 查询的错误码（0 成功；失败时点为空）
};

class CPipeline
{
private:
    // 一个时间段（GPS 周内秒）
    struct STInterval
    {
        f8 m_f8Begin = 0.0;
        f8 m_f8End = 0.0;
    };

    // 扫描阶段的共享状态（各扫描线程共用）
    struct STScanState
    {
        std::atomic<u8> m_u8Done{0};              // 已扫描的点数
        std::atomic<u8> m_u8MatchedPoints{0};     // 通过来源过滤并参与统计的实际点数之和
        std::atomic<u8> m_u8OutOfRange{0};        // 不计入统计的点数
        std::atomic<i4> m_i4Next{0};              // 下一个待扫描的来源序号
        std::atomic<i4> m_i4LastPercent{0};       // 上次报告的进度
        std::atomic<bool> m_bCancel{false};       // 取消标志（进度回调返回 false，或某份 LAS 扫描失败）
        std::atomic<i4> m_i4FailCode{0};          // 首个失败的错误码
        std::atomic<i4> m_i4FailSource{-1};       // 首个失败的来源序号
        std::mutex m_theReportMutex;              // 进度回调的互斥（一次只有一个线程调用回调）
        const PROGRESSFN* m_pfnProgress = NULL;   // 进度回调（不拥有）
    };

    // 地物回查时某来源在一个目标单元（成员单元或合并评估借用的相邻单元）上的判定平面
    struct STTargetCell
    {
        bool m_bHasPlane = false;                           // 该来源是否有局部拟合平面
        vec3d m_vec3dNormal = vec3d::Zero();                // 局部拟合平面法向
        f8 m_f8D = 0.0;                                     // 局部拟合平面 d
        i4 m_i4OwnerCellIndex = -1;                         // 归属的成员单元在 m_vecCells 中的序号
    };

    // 地物取点时的逐点处理
    struct STFeatureCollector
    {
        const STAnalysisResult* m_pResult = NULL;           // 评估结果
        const STFeature* m_pFeature = NULL;                 // 正在查询的地物
        const std::unordered_map<CELLKEY, STTargetCell>* m_pTargets = NULL; // 目标单元表（含合并借用的邻格）
        vec3i m_vec3iBase = vec3i::Zero();                  // 单元整数号的基准
        f8 m_f8CellM = 1.0;                                 // 单元边长（m）
        f8 m_f8TolM = 0.05;                                 // 内点距离（m）
        u1 m_u1Source = 0;                                  // 来源序号
        STFeatureQuery* m_pQuery = NULL;                    // 取到的点追加到这里
        std::vector<f8>* m_pvecFacadeDist = NULL;           // 立面：本来源全分辨率内点到统一片平面的有向距离
        std::unordered_map<i4, std::vector<f8>>* m_pmapRoadCellDist = NULL; // 路面：归属成员单元序号 -> 有向距离

        /*
        功能介绍：处理一个点：落在目标单元（成员单元或合并邻格）内才保留，并按对应拟合平面区分内点、外点
        函数输入参数：thePoint - 点
        */
        void Add(const STLasPoint& thePoint);
    };

public:
    /*
    功能介绍：打开工作区并评估（图 13-1）。成功后可用 Result、Rebuild、QueryWindow、QueryFeature
    函数输入参数：strIniPath - 工作区 ini 文件路径（UTF-8 字节）
                  fnProgress - 进度回调（参数为 0~100 与阶段文字；扫描、评估阶段从工作线程调用，
                               回调须线程安全）
    函数返回值：i4 错误码，0 成功，负值失败（原因写入日志）；被取消返回 LV_ERR_CANCELLED
    */
    i4 Open(const std::string& strIniPath, const PROGRESSFN& fnProgress);

    /*
    功能介绍：按层间错位阈值与立面最小面积重新生成地物列表（纯内存计算，不读 LAS）
    函数输入参数：f8GapM          - 层间错位阈值（m）
                  f8FacadeMinAreaM2 - 立面最小面积（m2）
    函数输出参数：vecFeatures     - 地物列表
    函数返回值：i4 错误码，0 成功（没有达标的地物时列表为空）
    */
    i4 Rebuild(f8 f8GapM, f8 f8FacadeMinAreaM2, std::vector<STFeature>& vecFeatures) const;

    /*
    功能介绍：取轨迹点 i4Index 前后各 i4N 个轨迹点之间的点云（各来源合成一份，带来源序号）
    函数输入参数：i4Index - 轨迹点序号；i4N - 前后各取的轨迹点数
    函数输出参数：theQuery - 时间窗与窗内的点
    函数返回值：i4 错误码，0 成功；工作区未打开返回 LV_ERR_NO_DATA
    */
    i4 QueryWindow(i4 i4Index, i4 i4N, STWindowQuery& theQuery) const;

    /*
    功能介绍：取地物的全分辨率点（详细设计 8.3）：对该地物的每个来源，按它在各成员单元上的采集时刻
              范围（两端各放宽 0.5 s，相邻的时间段合并）查 LAS，保留落在成员单元内的点，
              并按该来源在该单元的自身平面区分内点、外点
    函数输入参数：theFeature - 地物
    函数输出参数：theQuery  - 点、来源序号、内外点标记
    函数返回值：i4 错误码，0 成功
    */
    i4 QueryFeature(const STFeature& theFeature, STFeatureQuery& theQuery) const;

    /*
    功能介绍：导出地物列表为 CSV（详细设计 9.7）：UTF-8 带 BOM，第一行为 GPS 周注释，第二行为表头，
              每个地物一行：17 个固定列之后每个来源占 13 列（顺序按工作区配置）；
              f8GapM 非负时在文件末尾附以 # 开头的标定诊断汇总注释段
    函数输入参数：strPath      - 输出文件路径（UTF-8 字节）
                  vecFeatures  - 地物列表
                  theResult    - 评估结果
                  theTrajectory - 轨迹（北京时间换算用）
                  f8GapM       - 层间错位阈值（m），负值时不附诊断汇总
    函数返回值：i4 错误码，0 成功；打不开输出文件返回 LV_ERR_IO
    */
    static i4 ExportCsv(const std::string& strPath, const std::vector<STFeature>& vecFeatures,
                        const STAnalysisResult& theResult, const CPosTrajectory& theTrajectory,
                        f8 f8GapM = -1.0);

    /*
    功能介绍：把标定诊断汇总格式化为可读的文本行（日志与批处理输出用）
    函数输入参数：theSummary - 标定诊断汇总
                  theResult  - 评估结果（取来源标签）
    函数输出参数：vecLines   - 文本行
    */
    static void FormatDiagnostics(const STDiagnosticSummary& theSummary, const STAnalysisResult& theResult,
                                  std::vector<std::string>& vecLines);

    /*
    功能介绍：数值转成带正负号的定小数位字符串（四舍五入为零时不显示负号）
    函数输入参数：f8Value - 数值；i4Digits - 小数位数（0~6）
    函数返回值：字符串
    */
    static std::string SignedNumber(f8 f8Value, i4 i4Digits);

    /*
    功能介绍：取工作区配置
    函数返回值：配置的常引用
    */
    const STWorkspaceConfig& Config() const;

    /*
    功能介绍：取轨迹
    函数返回值：轨迹的常引用
    */
    const CPosTrajectory& Trajectory() const;

    /*
    功能介绍：取评估结果（工作区打开成功后才有内容）
    函数返回值：评估结果的常引用
    */
    const STAnalysisResult& Result() const;

    /*
    功能介绍：工作区是否已打开成功
    函数返回值：已打开返回 true
    */
    bool IsOpened() const;

    /*
    功能介绍：在轨迹历元中寻找离 i4FromEpoch 最近且存在点云采集的历元序号（用于时间窗无点时的快捷跳转）
    函数输入参数：i4FromEpoch   - 当前历元序号
    函数输出参数：i4TargetEpoch - 找到的历元序号
    函数返回值：找到返回 true；工作区未打开或整个 POS 时间范围内均无点云时返回 false
    */
    bool FindNearestActiveEpoch(i4 i4FromEpoch, i4& i4TargetEpoch) const;

private:
    /*
    功能介绍：逐份 LAS 解析文件头（判断版本、点格式、时间类型、LAZ），并为每份建一个时间索引对象
    函数返回值：i4 错误码，0 成功；某份失败时把来源、路径与原因写入日志，返回该份的错误码
    */
    i4 LoadSources();

    /*
    功能介绍：打开工作区的后半段：先判断评估结果缓存——有效则载入并校验各时间索引缓存；
              无效则扫描全部 LAS、评估、写评估缓存；最后生成地物列表
    函数输入参数：fnProgress - 进度回调（同 Open）
    函数返回值：i4 错误码，0 成功，负值失败
    */
    i4 OpenAnalysis(const PROGRESSFN& fnProgress);

    /*
    功能介绍：扫描全部 LAS（建时间索引 + 单元统计）：各线程领取下一份待扫描的 LAS，
              进度按点数加权；全部扫完后把各线程的统计表汇总到 m_mapRows
    函数输入参数：fnProgress - 进度回调（从扫描线程调用）
    函数返回值：i4 错误码，0 成功；被取消返回 LV_ERR_CANCELLED，某份失败返回该份的错误码
    */
    i4 ScanAll(const PROGRESSFN& fnProgress);

    /*
    功能介绍：扫描线程的主体：循环领取来源序号，逐份扫描，统计表汇总到本线程的 mapRows；
              某份失败时记下首个失败并置取消标志
    函数输入参数：theState  - 共享状态
    函数输出参数：mapRows   - 本线程的统计表
    */
    void ScanWorker(STScanState& theState, CCellAccumulator::RowMap& mapRows);

    /*
    功能介绍：扫描一份 LAS：同一次扫描里建立时间索引（写缓存）并做单元统计
    函数输入参数：i4Source  - 来源序号
                  theState  - 共享状态（进度、取消）
    函数输出参数：mapRows   - 本份 LAS 的统计表并入这里
    函数返回值：i4 错误码，0 成功，负值失败
    */
    i4 ScanOne(i4 i4Source, CCellAccumulator::RowMap& mapRows, STScanState& theState);

    /*
    功能介绍：扫描线程报告进度：按已扫描点数换算到 5%~75%，每涨 1% 调用一次进度回调；
              回调返回 false 时置取消标志
    函数输入参数：theState - 共享状态
    */
    void ReportScan(STScanState& theState);

    /*
    功能介绍：越界检查：不计入统计的点超过全部点数的一半时，判为 POS 与 LAS 不是同一测区
    函数返回值：i4 错误码，0 成功；越界过半返回 LV_ERR_CELL_RANGE
    */
    i4 CheckRange() const;

    /*
    功能介绍：评估缓存有效时：逐份校验时间索引缓存，无效的 LAS 补扫一遍（只建索引，不做统计）
    函数输入参数：fnProgress - 进度回调
    函数返回值：i4 错误码，0 成功，负值失败
    */
    i4 LoadIndexes(const PROGRESSFN& fnProgress);

    /*
    功能介绍：由汇总后的统计表做分层评估，结果写入 theResult；完成后释放统计表
    函数输入参数：fnProgress - 进度回调（从评估线程调用）
    函数输出参数：theResult  - 单元级结果与立面片
    函数返回值：i4 错误码，0 成功，负值失败
    */
    i4 EvaluateAll(const PROGRESSFN& fnProgress, STAnalysisResult& theResult);

    /*
    功能介绍：填出当前的数据标识（评估参数、单元键基准、GPS 周、各来源与 LAS 校验量、点数），
              供评估缓存校验
    函数输出参数：theCheck - 数据标识
    */
    void FillCheck(STAnalysisResult& theCheck) const;

    /*
    功能介绍：取地物在某一个来源上的全分辨率点（含跨边界合并借用的相邻单元），追加到 theQuery
    函数输入参数：theFeature  - 地物
                  u1Source    - 来源序号
    函数输出参数：theQuery    - 取到的点追加到这里
                  vecFacadeDist - 立面地物在该来源上的全分辨率内点有向距离
                  mapRoadDist - 路面地物各成员单元在该来源上的全分辨率内点有向距离
    函数返回值：i4 错误码，0 成功，负值失败
    */
    i4 QueryFeatureSource(const STFeature& theFeature, u1 u1Source, STFeatureQuery& theQuery,
                          std::vector<f8>& vecFacadeDist,
                          std::unordered_map<i4, std::vector<f8>>& mapRoadDist) const;

    /*
    功能介绍：收集地物的成员单元在某来源上的采集时刻范围（两端各放宽 0.5 s），
              按起点排序后把间隔不超过 2 s 的相邻时间段合并
    函数输入参数：theFeature - 地物；u1Source - 来源序号
    函数输出参数：vecIntervals - 合并后的时间段（互不重叠，按时间升序）
    */
    void CollectIntervals(const STFeature& theFeature, u1 u1Source, std::vector<STInterval>& vecIntervals) const;

    /*
    功能介绍：把一个地物写成一行 CSV
    函数输入参数：outFile     - 输出文件流
                  theFeature  - 地物
                  theResult   - 评估结果
                  theTrajectory - 轨迹
    */
    static void WriteFeatureCsv(std::ofstream& outFile, const STFeature& theFeature,
                                const STAnalysisResult& theResult, const CPosTrajectory& theTrajectory);

    /*
    功能介绍：把一个地物在各来源上的 13 列追加到行里
    函数输入参数：theSource    - 地物在某来源上的汇总
                  i4GpsWeek    - GPS 周
                  theTrajectory - 轨迹
    函数输出参数：vecFields    - 行的各列（追加）
    */
    static void AppendSourceFields(std::vector<std::string>& vecFields, const STFeatureSource& theSource,
                                   i4 i4GpsWeek, const CPosTrajectory& theTrajectory);

    /*
    功能介绍：把各列拼成一行 CSV：以逗号分隔；含逗号、双引号或换行的列用双引号括起，内部的双引号写两遍
    函数输入参数：vecFields - 各列
    函数返回值：一行 CSV
    */
    static std::string JoinCsv(const std::vector<std::string>& vecFields);

    /*
    功能介绍：把单元级与地物级的计数写入日志
    */
    void LogSummary() const;

    /*
    功能介绍：把标定诊断汇总写入 CSV 文件末尾（以 # 开头的注释段，逗号分列）
    函数输入参数：outFile    - 输出文件流
                  theSummary - 标定诊断汇总
                  theResult  - 评估结果
    */
    static void WriteDiagnosticsCsv(std::ofstream& outFile, const STDiagnosticSummary& theSummary,
                                    const STAnalysisResult& theResult);

    /*
    功能介绍：写一行 CSV（以换行结束）
    函数输入参数：outFile - 输出文件流；strLine - 一行的内容
    */
    static void WriteCsvLine(std::ofstream& outFile, const std::string& strLine);

    static constexpr u8 u8ScanSeedBase = 20261126;        // 蓄水池抽样种子 = 基数 + 来源序号 × 7919
    static constexpr u8 u8ScanSeedStep = 7919;
    static constexpr f8 f8TimePadS = 0.5;                 // 地物取点时采集时刻范围两端的放宽量（s）
    static constexpr f8 f8IntervalGapS = 2.0;             // 地物取点时相邻时间段的合并间隔（s）

    STWorkspaceConfig m_theConfig;                     // 工作区配置
    CPosTrajectory m_theTrajectory;                    // 轨迹
    vec3i m_vec3iBase = vec3i::Zero();                 // 单元整数号的基准（POS 范围的中点所在整格）
    std::vector<STLasHeader> m_vecHeaders;             // 各 LAS 的文件头
    std::vector<std::unique_ptr<CLasTimeIndex>> m_vecIndexes;   // 各 LAS 的时间索引
    CCellAccumulator::RowMap m_mapRows;                // 扫描后汇总的统计表（评估后释放）
    u8 m_u8TotalPoints = 0;                            // 各 LAS 的点数之和
    u8 m_u8OutOfRange = 0;                             // 扫描时不计入统计的点数之和
    std::shared_ptr<STAnalysisResult> m_pResult;       // 评估结果
    std::vector<STFeature> m_vecFeatures;              // 最近一次生成的地物列表
    mutable std::mutex m_theQueryMutex;                // 查询互斥（时间索引的文件流不可并发使用）
};

#endif // PIPELINE_H
