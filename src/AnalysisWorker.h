/*
* Copyright (c) 2026, 武汉际上导航科技有限公司
* All rights reserved.
*
* 文件名称：AnalysisWorker.h
* 文件标识：见《分层可视化工具详细设计_2026-11-26.md》第 10 章
* 摘    要：后台任务：在工作线程里执行“打开工作区并评估”，把进度与结果带回主线程。
*           本类继承 QObject，由主线程创建后 moveToThread 到工作线程；Run 只在所选 ini 上调用一次，
*           成功后主线程用 TakePipeline 取走流程对象。
*
* 当前版本：1.0
* 作    者：wusha
* 完成日期：2026年11月27日
*/

#ifndef ANALYSIS_WORKER_H
#define ANALYSIS_WORKER_H

#include <atomic>
#include <memory>
#include <string>
#include <QObject>
#include <QString>
#include "BasePara.h"
#include "Pipeline.h"

class CAnalysisWorker : public QObject
{
    Q_OBJECT

public:
    explicit CAnalysisWorker(QObject* pParent = NULL);

    /*
    功能介绍：设置待打开的工作区（须在 Run 之前调用）
    函数输入参数：strIniPath - 工作区 ini 文件路径（UTF-8 字节）
    */
    void SetWorkspace(const std::string& strIniPath);

    /*
    功能介绍：Run 成功后取走流程对象：主线程接管，之后工作线程不再访问它
    函数返回值：流程对象的共享指针；尚未成功时为空
    */
    std::shared_ptr<CPipeline> TakePipeline();

public slots:
    /*
    功能介绍：执行打开与评估（在工作线程里调用）；进度通过 Progress 信号报告，结束后发 Finished
    */
    void Run();

    /*
    功能介绍：置取消标志；扫描、评估阶段在下一块停下，Finished 带回 LV_ERR_CANCELLED
    */
    void Cancel();

signals:
    void Progress(int i4Percent, const QString& strStage);      // 进度：0~100 与阶段文字（从工作线程发出）
    void Finished(int i4Code, const QString& strMessage);       // 结束：错误码与提示文字

private:
    std::string m_strIniPath;                   // 工作区 ini 路径（UTF-8 字节）
    std::atomic<bool> m_bCancel;                // 取消标志
    std::shared_ptr<CPipeline> m_pPipeline;     // Run 中创建，成功后由主线程取走
};

#endif // ANALYSIS_WORKER_H
