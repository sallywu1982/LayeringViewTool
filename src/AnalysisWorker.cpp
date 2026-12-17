/*
* Copyright (c) 2026, 武汉际上导航科技有限公司
* All rights reserved.
*
* 文件名称：AnalysisWorker.cpp
* 文件标识：见 AnalysisWorker.h
* 摘    要：后台任务的实现。
*
* 当前版本：1.0
* 作    者：wusha
* 完成日期：2026年11月27日
*/

#include "AnalysisWorker.h"
#include "LayeringError.h"

CAnalysisWorker::CAnalysisWorker(QObject* pParent)
    : QObject(pParent)
    , m_bCancel(false)
{
}

void CAnalysisWorker::SetWorkspace(const std::string& strIniPath)
{
    m_bCancel.store(false);
    m_strIniPath = strIniPath;
}

std::shared_ptr<CPipeline> CAnalysisWorker::TakePipeline()
{
    std::shared_ptr<CPipeline> pPipeline = m_pPipeline;
    m_pPipeline.reset();
    return pPipeline;
}

void CAnalysisWorker::Run()
{
    // 入口检查：已设置工作区（取消标志在 SetWorkspace 中复位，避免覆盖启动前已触发的取消）
    m_pPipeline.reset();
    if (m_strIniPath.empty())
    {
        emit Finished(LV_ERR_CONFIG, QString::fromUtf8("未指定工作区"));
        return;
    }

    // 进度回调从扫描、评估线程调用：只发信号（线程安全），并读取取消标志
    std::shared_ptr<CPipeline> pPipeline(new CPipeline());
    PROGRESSFN fnProgress = [this](i4 i4Percent, const std::string& strStage) -> bool
    {
        emit Progress(static_cast<int>(i4Percent), QString::fromUtf8(strStage.c_str()));
        return !m_bCancel.load();
    };
    const i4 i4Code = pPipeline->Open(m_strIniPath, fnProgress);

    QString strMessage;
    if (LV_OK == i4Code)
    {
        m_pPipeline = pPipeline;
        strMessage = QString::fromUtf8("完成");
    }
    else
    {
        std::string strText;
        CLvError::Text(i4Code, strText);
        strMessage = QString::fromUtf8(strText.c_str());
    }
    emit Finished(static_cast<int>(i4Code), strMessage);
}

void CAnalysisWorker::Cancel()
{
    m_bCancel.store(true);
}
