/*
* Copyright (c) 2026, 武汉际上导航科技有限公司
* All rights reserved.
*
* 文件名称：SelfTest.h
* 文件标识：见《分层可视化工具详细设计_2026-11-26.md》第 14.1 节
* 摘    要：自检（ST-1～ST-10）：不依赖外部数据，在指定目录生成测试文件并逐项检验。
*           Run 返回失败项的个数，每项的结果打印到控制台。
*
* 当前版本：1.0
* 作    者：wusha
* 完成日期：2026年11月27日
*/

#ifndef SELF_TEST_H
#define SELF_TEST_H

#include <string>
#include <vector>
#include "LayeringAnalyzer.h"
#include "LasTimeIndex.h"
#include "PosTrajectory.h"
#include "RansacPlane.h"

class CSelfTest
{
public:
    /*
    功能介绍：运行全部自检项（ST-1～ST-10），逐项打印结果
    函数输入参数：strWorkDir - 自检用的目录（UTF-8 字节），生成的测试文件写在这里
    函数返回值：失败项的个数（0 表示全部通过）
    */
    static i4 Run(const std::string& strWorkDir);

private:
    /*
    功能介绍：ST-1 RANSAC 平面：800 个点的平面，其中 40% 换成离面 0.2～1 m 的随机外点；
              通过条件：法向与真值夹角 < 0.1°，内点全为真内点
    函数返回值：0 通过，-1 失败
    */
    static i4 TestRansacNormal();

    /*
    功能介绍：ST-2 RANSAC 分层保真：两层各 16 个点、相距 10 cm，加噪声 1 cm；
              对单层做 RANSAC 内点 ≥ 14
    函数返回值：0 通过，-1 失败
    */
    static i4 TestRansacLayers();

    /*
    功能介绍：ST-3 LAS 读取：生成小文件，覆盖 1.2、1.3 点格式 1/3/4/5，1.4 点格式 1/3/6/7/8/9/10，
              1.5 点格式 6～10；各文件 ParseHeader 成功，PointCount、RecordLength、GPS 时间偏移正确，
              且扫描后按时间窗取回全部点
    函数输入参数：strWorkDir - 目录
    函数返回值：0 通过，-1 失败
    */
    static i4 TestLasHeaders(const std::string& strWorkDir);

    /*
    功能介绍：ST-4 不支持的文件：点格式 0、2；版本 1.0、1.6；全局编码第 0 位置位；1.5 时间偏移置位；
              LAZ（扩展名、laszip 变长记录）；各自返回对应错误码
    函数输入参数：strWorkDir - 目录
    函数返回值：0 通过，-1 失败
    */
    static i4 TestUnsupported(const std::string& strWorkDir);

    /*
    功能介绍：ST-5 时间窗查询：生成的 LAS 含 4 段从新到旧排列、段内局部乱序；
              QueryWindow 的结果与逐条扫描完全一致
    函数输入参数：strWorkDir - 目录
    函数输出参数：theIndex - 已扫描的时间索引；vecPoints - 文件内的全部点（供 ST-6 用）
    函数返回值：0 通过，-1 失败
    */
    static i4 TestWindowQuery(const std::string& strWorkDir, CLasTimeIndex& theIndex,
                              std::vector<STLasPoint>& vecPoints);

    /*
    功能介绍：ST-6 缓存：写索引缓存后重新载入，各块的最小/最大时间逐块一致；改动 LAS 后缓存判为无效
    函数输入参数：strWorkDir - 目录；theIndex - ST-5 已扫描的时间索引
    函数返回值：0 通过，-1 失败
    */
    static i4 TestIndexCache(const std::string& strWorkDir, const CLasTimeIndex& theIndex);

    /*
    功能介绍：ST-7 轨迹查询：合成的 POS 中有两秒只有 199 个历元；FindEpoch 对每个历元时刻返回它自己，
              对两个历元之间的时刻返回较近者；超出范围时返回 1、2
    函数输入参数：strWorkDir - 目录（POS 文件写在这里）
    函数输出参数：theTrajectory - 载入的轨迹（供 ST-9 用）
    函数返回值：0 通过，-1 失败
    */
    static i4 TestFindEpoch(const std::string& strWorkDir, CPosTrajectory& theTrajectory);

    /*
    功能介绍：ST-8 GPS 跨周：POS 前一半历元为周 2445、后一半为周 2446（周内秒回绕），校验返回 LV_ERR_POS
    函数输入参数：strWorkDir - 目录
    函数返回值：0 通过，-1 失败
    */
    static i4 TestWeekRollover(const std::string& strWorkDir);

    /*
    功能介绍：ST-9 评估流程：合成 2 个来源、路面 1 片、立面 1 片，路面注入 5 cm、立面注入 4 cm 错位；
              立面被聚合成一片（面积约 18 m2），片层间错位 4 ± 0.5 cm；路面簇错位 5 ± 0.5 cm
    函数输入参数：theTrajectory - ST-7 载入的轨迹
    函数返回值：0 通过，-1 失败
    */
    static i4 TestEvaluate(const CPosTrajectory& theTrajectory);

    /*
    功能介绍：ST-10 时间换算：GPS 周 2445、周内秒 186647.295 的北京时间应为“2026-11-17 11:50:29”（秒位精确相等）
    函数返回值：0 通过，-1 失败
    */
    static i4 TestBeijing();

    /*
    功能介绍：ST-11 跨单元边界合并与全分辨率精算回查：路面跨在整米高程边界两侧（相差 4 cm），
              验证合并去重不翻倍、回查能取齐边界两侧全量内点且精算错位与真值误差 < 0.2 cm
    */
    static i4 TestBoundaryMergeAndExactQuery(const std::string& strWorkDir, const CPosTrajectory& theTrajectory);

    /*
    功能介绍：ST-12 零错位与单来源边界条件：双源完全重合在 0 阈值下来源对有效，单来源不生成伪地物
    */
    static i4 TestZeroGapAndSingleSource(const CPosTrajectory& theTrajectory);

    /*
    功能介绍：ST-13 评估缓存失效判据：核对 SamplesPerCell、投影参数、LAS 路径与字段过滤变更均触发缓存失效
    */
    static i4 TestAnalysisCacheInvalidation(const std::string& strWorkDir);

    /*
    功能介绍：ST-14 标定诊断汇总与统一立面片重算：4 来源场景区分同雷达去/回与雷达间系统偏移，
              并核对立面片统一平面重算错位与最大错位单元定位索引
    */
    static i4 TestDiagnosticsAndUnifiedPatch(const CPosTrajectory& theTrajectory);

    /*
    功能介绍：ST-15 投影参数配置化、单 LAS 按字段拆分来源与 0 点 LAS 索引闭环
    */
    static i4 TestProjectionAndSingleLasSplit(const std::string& strWorkDir);

    /*
    功能介绍：坐标与时间都随序号线性变化的一组测试点中的第 i4Index 个（ST-3、ST-4 用）
    函数输入参数：i4Index - 序号
    函数输出参数：thePoint - 点
    */
    static void RampPoint(i4 i4Index, STLasPoint& thePoint);

    /*
    功能介绍：核对一个小 LAS：文件头的点数（应为 300）、记录长度、GPS 时间偏移、版本，
              以及扫描后按全时间范围取回的 300 个点的坐标与时间
    函数输入参数：strPath  - 文件路径（UTF-8 字节）
                  u1Minor  - 版本次号
                  u1Format - 点格式
    函数返回值：0 一致；不一致时返回读到的错误码，或 LV_ERR_HEADER、LV_ERR_CORRUPT
    */
    static i4 CheckOneLas(const std::string& strPath, u1 u1Minor, u1 u1Format);

    /*
    功能介绍：生成一个小 LAS 文件（只写本工具读取的字段）
    函数输入参数：strPath          - 文件路径（UTF-8 字节）
                  u1Minor          - 版本次号（主号固定为 1）
                  u1Format         - 点格式
                  vecPoints        - 点记录（按写入顺序）
                  u2GlobalEncoding - 全局编码
                  bLegacyCount     - 点数写在 32 位旧字段（否则 1.4/1.5 写 64 位字段）
                  bLaszipVlr       - 是否带一条用户 ID 为“laszip encoded”的变长记录
    函数返回值：0 成功，负值失败
    */
    static i4 WriteLas(const std::string& strPath, u1 u1Minor, u1 u1Format, const std::vector<STLasPoint>& vecPoints,
                       u2 u2GlobalEncoding, bool bLegacyCount, bool bLaszipVlr);

    /*
    功能介绍：写一个合成 POS 文件：每行“GPS 周、周内秒、ECEF X/Y/Z”加 6 个 0
    函数输入参数：strPath     - 文件路径（UTF-8 字节）
                  vecEpochs   - 历元
                  i4WeekMode  - 0：全部周 2445；1：前一半周 2445、后一半周 2446
    函数返回值：0 成功，负值失败
    */
    static i4 WritePos(const std::string& strPath, const std::vector<STEpoch>& vecEpochs, i4 i4WeekMode);

    /*
    功能介绍：生成合成轨迹：200 Hz、60 s，其中第 20 秒与第 40 秒只有 199 个历元
    函数输出参数：vecEpochs - 历元
    */
    static void MakePos(std::vector<STEpoch>& vecEpochs);

    /*
    功能介绍：生成 ST-5 的点：15 万个点，4 段从新到旧排列，段内每 100 个点倒序
    函数输出参数：vecPoints - 点（按写入顺序）
    */
    static void MakeDisorderedPoints(std::vector<STLasPoint>& vecPoints);

    /*
    功能介绍：对一个时间窗，把 QueryWindow 的结果与逐条扫描比对（点数与每个点的坐标、时间）
    函数输入参数：theIndex   - 已扫描的时间索引
                  vecPoints  - 文件内的全部点
                  f8Begin、f8End - 时间窗
    函数返回值：0 一致，-1 不一致
    */
    static i4 CompareWithBruteForce(const CLasTimeIndex& theIndex, const std::vector<STLasPoint>& vecPoints,
                                    f8 f8Begin, f8 f8End);

    /*
    功能介绍：生成 ST-9 的两个来源的点：路面 10×10 个单元（来源 B 抬高 5 cm）、
              立面 6×3 个单元（来源 B 沿 -x 偏 4 cm）；每个单元每个来源 40 个点，噪声 1 cm
    函数输出参数：vecSourceA、vecSourceB - 两个来源的点
    */
    static void MakeScenePoints(std::vector<STLasPoint>& vecSourceA, std::vector<STLasPoint>& vecSourceB);

    /*
    功能介绍：把一组点经蓄水池抽样计入统计表（模拟一次扫描）
    函数输入参数：vecPoints - 点；i4Source  - 来源序号
    函数输出参数：mapRows   - 统计表（并入）
    */
    static void Accumulate(const std::vector<STLasPoint>& vecPoints, i4 i4Source, CCellAccumulator::RowMap& mapRows);

    /*
    功能介绍：各点格式的最小记录长度（字节），下标为点格式
    函数返回值：记录长度；点格式非法返回 0
    */
    static i4 MinRecordLength(u1 u1Format);

    /*
    功能介绍：往字节缓冲的指定位置写小端整数或浮点数
    函数输出参数：vecBuffer - 缓冲区
    */
    static void PutU2(std::vector<u1>& vecBuffer, size_t u4Offset, u2 u2Value);
    static void PutU4(std::vector<u1>& vecBuffer, size_t u4Offset, u4 u4Value);
    static void PutU8(std::vector<u1>& vecBuffer, size_t u4Offset, u8 u8Value);
    static void PutF8(std::vector<u1>& vecBuffer, size_t u4Offset, f8 f8Value);

    /*
    功能介绍：打印一项自检的结果
    函数输入参数：pName     - 项目名，如“ST-1”
                  i4Code    - 0 通过，-1 失败
                  strDetail - 说明
    */
    static void Report(const char* pName, i4 i4Code, const std::string& strDetail);
};

#endif // SELF_TEST_H
