/*
* Copyright (c) 2026, 武汉际上导航科技有限公司
* All rights reserved.
*
* 文件名称：Program.h
* 文件标识：见 readme.md“命令行”
* 摘    要：程序入口的辅助：解析命令行、开日志，按参数选择三种运行方式之一：
*           自检（--selftest）、批处理（--batch，不开界面）、界面（缺省）。
*
* 当前版本：1.0
* 作    者：wusha
* 完成日期：2026年11月27日
*/

#ifndef PROGRAM_H
#define PROGRAM_H

#include <string>
#include <vector>
#include "LayeringTypes.h"
#include "Pipeline.h"

class CProgram
{
public:
    // 命令行选项（未给出的项保持缺省值）
    struct STOptions
    {
        bool m_bHelp = false;                 // --help
        bool m_bSelfTest = false;             // --selftest
        std::string m_strWorkDir;             // 自检目录（--selftest 后的可选参数）
        bool m_bBatch = false;                // --batch
        std::string m_strIniPath;             // 工作区 ini（--batch 后或直接给出）
        std::string m_strCsvPath;             // --csv：导出地物列表
        i4 m_i4ProbeCount = 0;                // --probe：抽查 evenly 分布的轨迹点
        std::vector<i4> m_vecProbeAt;         // --probe-at：抽查指定的轨迹点序号
        std::string m_strProbeCsvPath;        // --probe-csv：抽查结果写出
        i4 m_i4WindowN = -1;                  // --window：覆盖前后各 N 点
        i4 m_i4FeatureId = -1;                // --feature：取指定编号地物的点
        f8 m_f8GapCm = -1.0;                  // --gap：覆盖层间错位阈值（cm）
        f8 m_f8MinAreaM2 = -1.0;              // --area：覆盖立面最小面积（m2）
        i4 m_i4Top = 20;                      // --top：批处理方式下打印前几个地物
    };

    /*
    功能介绍：程序的实际入口：解析命令行，开日志，执行自检、批处理或界面
    函数输入参数：argc、argv - 命令行（宽字符形式经 Windows 接口取得，argv 只用其个数）
    函数返回值：进程退出码，0 成功，非 0 失败
    */
    static i4 Main(i4 i4Argc, char* arrArgv[]);

private:
    /*
    功能介绍：解析命令行（宽字符形式经 GetCommandLineW 取得，按 UTF-8 保存）
    函数输出参数：theOptions - 选项
    函数返回值：0 成功；有无法识别的参数返回 -1
    */
    static i4 Parse(STOptions& theOptions);

    /*
    功能介绍：打开日志文件：<exe 所在目录>/logs/LayeringViewer_YYYYMMDD_HHMMSS.log
    函数返回值：0 成功；无法打开日志时返回 -1（仍可输出到控制台）
    */
    static i4 InitLog();

    /*
    功能介绍：打印命令行用法
    */
    static void PrintUsage();

    /*
    功能介绍：运行自检
    函数输入参数：theOptions - 选项
    函数返回值：失败项的个数
    */
    static i4 RunSelfTest(const STOptions& theOptions);

    /*
    功能介绍：批处理方式：打开工作区并评估，打印前几个地物，按选项导出 CSV、抽查时间窗点数、取地物的点
    函数输入参数：theOptions - 选项
    函数返回值：0 成功，非 0 失败
    */
    static i4 RunBatch(const STOptions& theOptions);

    /*
    功能介绍：打印地物列表的前几个（批处理方式）
    函数输入参数：thePipeline - 已打开的流程对象
                  vecFeatures - 地物列表
                  i4Top       - 打印个数
    */
    static void PrintFeatures(const CPipeline& thePipeline, const std::vector<STFeature>& vecFeatures, i4 i4Top);

    /*
    功能介绍：抽查时间窗点数：对指定的轨迹点序号查时间窗，记录耗时与各来源点数；
              结果打印并可写成 CSV（供与逐条统计比对）
    函数输入参数：thePipeline - 已打开的流程对象
                  theOptions  - 选项
    函数返回值：0 成功，负值失败
    */
    static i4 ProbeWindows(const CPipeline& thePipeline, const STOptions& theOptions);

    /*
    功能介绍：取指定编号地物的全分辨率点，打印各来源点数与内外点数
    函数输入参数：thePipeline - 已打开的流程对象
                  vecFeatures - 地物列表
                  theOptions  - 选项（--feature）
    函数返回值：0 成功，负值失败
    */
    static i4 QueryFeature(const CPipeline& thePipeline, const std::vector<STFeature>& vecFeatures,
                           const STOptions& theOptions);

    /*
    功能介绍：界面方式：启动 Qt 事件循环
    函数输入参数：i4Argc、arrArgv - 命令行
                  theOptions     - 选项（ini 路径）
    函数返回值：退出码
    */
    static i4 RunGui(i4 i4Argc, char* arrArgv[], const STOptions& theOptions);

    /*
    功能介绍：解析命令行里的数值
    函数输入参数：strText - 文本
    函数输出参数：f8Value - 数值
    函数返回值：合法有限数返回 true，否则返回 false
    */
    static bool TryParseNumber(const std::string& strText, f8& f8Value);

    /*
    功能介绍：解析逗号分隔的整数列表（如“10,20,30”）
    函数输入参数：strText  - 文本
    函数输出参数：vecIndex - 整数列表
    函数返回值：合法非空列表返回 true，否则返回 false
    */
    static bool ParseIndexList(const std::string& strText, std::vector<i4>& vecIndex);

    /*
    功能介绍：取地物在某来源上的中位采集时刻的文字（没有该来源时为“-”）
    函数输入参数：theFeature - 地物；i4Source - 来源序号
    函数返回值：文字
    */
    static std::string TimeText(const STFeature& theFeature, i4 i4Source);

    /*
    功能介绍：取地物在某来源上的轨迹点序号的文字（超出 POS 范围或没有该来源时为“-”）
    函数输入参数：theFeature - 地物；i4Source - 来源序号
    函数返回值：文字
    */
    static std::string EpochText(const STFeature& theFeature, i4 i4Source);

    /*
    功能介绍：取进程的峰值工作集（MB）
    函数返回值：峰值内存（MB）；取不到返回 0
    */
    static f8 PeakMemoryMb();
};

#endif // PROGRAM_H
