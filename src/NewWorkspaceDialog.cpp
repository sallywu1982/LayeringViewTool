/*
* Copyright (c) 2026, 武汉际上导航科技有限公司
* All rights reserved.
*
* 文件名称：NewWorkspaceDialog.cpp
* 文件标识：见 NewWorkspaceDialog.h
* 摘    要：「新建工作区」对话框的实现。
*
* 当前版本：1.0
* 作    者：wusha
* 完成日期：2026年11月30日
*/

#include "NewWorkspaceDialog.h"
#include <filesystem>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QFileInfo>
#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QPushButton>
#include <QSpinBox>
#include <QTableWidget>
#include <QVBoxLayout>
#include <set>
#include <vector>
#include "LayeringTypes.h"
#include "PathCodec.h"
#include "SimpleIni.h"
#include "WorkspaceConfig.h"


CNewWorkspaceDialog::CNewWorkspaceDialog(QWidget* pParent)
    : QDialog(pParent)
    , m_bSaved(false)
{
    setWindowTitle(QString::fromUtf8("新建工作区"));
    setModal(true);
    BuildUi();
}

bool CNewWorkspaceDialog::IsSaved() const
{
    return m_bSaved;
}

QString CNewWorkspaceDialog::IniPath() const
{
    return m_pIniEdit->text();
}

QString CNewWorkspaceDialog::SuggestLabel(const QString& strLasPath) const
{
    // 文件主干：含 go/back 与数字时建议 L<数字>-go/back，否则用主干
    QFileInfo theInfo(strLasPath);
    const QString strBase = theInfo.completeBaseName();
    const QString strLower = strBase.toLower();
    const i4 i4PosGo = strLower.indexOf("back");
    QString strDirection;
    if (i4PosGo >= 0)
    {
        strDirection = "back";
    }
    else
    {
        strDirection = (strLower.indexOf("go") >= 0) ? "go" : QString();
    }

    // 主干里的第一个数字串作雷达号
    QString strNumber;
    for (i4 i = 0; i < strBase.size(); ++i)
    {
        if (strBase.at(i).isDigit())
        {
            strNumber += strBase.at(i);
        }
        else if (!strNumber.isEmpty())
        {
            break;
        }
    }
    if (strDirection.isEmpty() || strNumber.isEmpty())
    {
        return strBase;
    }
    return QString::fromUtf8("L%1-%2").arg(strNumber).arg(strDirection);
}


void CNewWorkspaceDialog::BuildUi()
{
    // 参数区：缺省值与范围统一取自 STParamLimits
    QGroupBox* pParamGroup = new QGroupBox(QString::fromUtf8("参数"), this);
    m_pGapSpin = new QDoubleSpinBox(pParamGroup);
    m_pGapSpin->setRange(STParamLimits::f8GapCmMin, STParamLimits::f8GapCmMax);
    m_pGapSpin->setDecimals(1);
    m_pGapSpin->setValue(STParamLimits::f8GapCmDefault);
    m_pGapSpin->setSuffix(QString::fromUtf8(" cm"));
    m_pTolSpin = new QDoubleSpinBox(pParamGroup);
    m_pTolSpin->setRange(STParamLimits::f8RansacTolCmMin, STParamLimits::f8RansacTolCmMax);
    m_pTolSpin->setDecimals(1);
    m_pTolSpin->setValue(STParamLimits::f8RansacTolCmDefault);
    m_pTolSpin->setSuffix(QString::fromUtf8(" cm"));
    m_pAreaSpin = new QDoubleSpinBox(pParamGroup);
    m_pAreaSpin->setRange(STParamLimits::f8FacadeMinAreaMin, STParamLimits::f8FacadeMinAreaMax);
    m_pAreaSpin->setDecimals(1);
    m_pAreaSpin->setValue(STParamLimits::f8FacadeMinAreaDefault);
    m_pAreaSpin->setSuffix(QString::fromUtf8(" m") + QChar(0xB2));
    m_pCellCombo = new QComboBox(pParamGroup);
    m_pCellCombo->addItems(QStringList() << "1" << "2" << "4" << "8");
    m_pSamplesCombo = new QComboBox(pParamGroup);
    m_pSamplesCombo->addItems(QStringList() << "32" << "64" << "128");
    m_pWindowSpin = new QSpinBox(pParamGroup);
    m_pWindowSpin->setRange(STParamLimits::i4WindowNMin, STParamLimits::i4WindowNMax);
    m_pWindowSpin->setValue(STParamLimits::i4WindowNDefault);
    m_pMeridianSpin = new QDoubleSpinBox(pParamGroup);
    m_pMeridianSpin->setRange(STParamLimits::f8CentralMeridianMin, STParamLimits::f8CentralMeridianMax);
    m_pMeridianSpin->setDecimals(4);
    m_pMeridianSpin->setValue(STParamLimits::f8CentralMeridianDefault);
    m_pMeridianSpin->setSuffix(QString::fromUtf8(" °"));
    m_pFalseEastSpin = new QDoubleSpinBox(pParamGroup);
    m_pFalseEastSpin->setRange(STParamLimits::f8FalseEastingMin, STParamLimits::f8FalseEastingMax);
    m_pFalseEastSpin->setDecimals(1);
    m_pFalseEastSpin->setValue(STParamLimits::f8FalseEastingDefault);
    m_pFalseEastSpin->setSuffix(QString::fromUtf8(" m"));
    QGridLayout* pParamLayout = new QGridLayout(pParamGroup);
    pParamLayout->addWidget(new QLabel(QString::fromUtf8("层间错位阈值"), pParamGroup), 0, 0);
    pParamLayout->addWidget(m_pGapSpin, 0, 1);
    pParamLayout->addWidget(new QLabel(QString::fromUtf8("RANSAC 内点距离"), pParamGroup), 0, 2);
    pParamLayout->addWidget(m_pTolSpin, 0, 3);
    pParamLayout->addWidget(new QLabel(QString::fromUtf8("立面最小面积"), pParamGroup), 1, 0);
    pParamLayout->addWidget(m_pAreaSpin, 1, 1);
    pParamLayout->addWidget(new QLabel(QString::fromUtf8("单元边长（m）"), pParamGroup), 1, 2);
    pParamLayout->addWidget(m_pCellCombo, 1, 3);
    pParamLayout->addWidget(new QLabel(QString::fromUtf8("前后各 N 点"), pParamGroup), 2, 0);
    pParamLayout->addWidget(m_pWindowSpin, 2, 1);
    pParamLayout->addWidget(new QLabel(QString::fromUtf8("每格抽样点数"), pParamGroup), 2, 2);
    pParamLayout->addWidget(m_pSamplesCombo, 2, 3);
    pParamLayout->addWidget(new QLabel(QString::fromUtf8("中央经线"), pParamGroup), 3, 0);
    pParamLayout->addWidget(m_pMeridianSpin, 3, 1);
    pParamLayout->addWidget(new QLabel(QString::fromUtf8("东向加常数"), pParamGroup), 3, 2);
    pParamLayout->addWidget(m_pFalseEastSpin, 3, 3);
    pParamLayout->setColumnStretch(1, 1);
    pParamLayout->setColumnStretch(3, 1);

    // LAS 列表：标签列与路径列均可编辑（路径末尾可加 ?PointSourceID=1 或 ?UserData=0 拆分合并 LAS）
    m_pLasTable = new QTableWidget(0, 2, this);
    m_pLasTable->setHorizontalHeaderLabels(
        QStringList() << QString::fromUtf8("标签") << QString::fromUtf8("LAS 路径（可附 ?PointSourceID=n 或 ?UserData=n）"));
    m_pLasTable->horizontalHeader()->setStretchLastSection(true);
    m_pLasTable->verticalHeader()->setVisible(false);
    m_pLasTable->setMinimumHeight(160);

    // 顶部：ini 保存路径、POS 文件、缓存目录
    m_pIniEdit = new QLineEdit(this);
    m_pPosEdit = new QLineEdit(this);
    m_pCacheEdit = new QLineEdit(this);
    m_pCacheEdit->setText(QString::fromUtf8("cache"));
    QPushButton* pBrowseIni = new QPushButton(QString::fromUtf8("浏览…"), this);
    QPushButton* pBrowsePos = new QPushButton(QString::fromUtf8("浏览…"), this);
    QPushButton* pAddLas = new QPushButton(QString::fromUtf8("添加 LAS…"), this);
    QPushButton* pRemoveLas = new QPushButton(QString::fromUtf8("删除选中"), this);
    QPushButton* pSave = new QPushButton(QString::fromUtf8("保存"), this);
    QPushButton* pCancel = new QPushButton(QString::fromUtf8("取消"), this);
    connect(pBrowseIni, &QPushButton::clicked, this, &CNewWorkspaceDialog::OnBrowseIni);
    connect(pBrowsePos, &QPushButton::clicked, this, &CNewWorkspaceDialog::OnBrowsePos);
    connect(pAddLas, &QPushButton::clicked, this, &CNewWorkspaceDialog::OnAddLas);
    connect(pRemoveLas, &QPushButton::clicked, this, &CNewWorkspaceDialog::OnRemoveLas);
    connect(pSave, &QPushButton::clicked, this, &CNewWorkspaceDialog::OnSaveClicked);
    connect(pCancel, &QPushButton::clicked, this, &QDialog::reject);

    QGridLayout* pTopLayout = new QGridLayout;
    pTopLayout->addWidget(new QLabel(QString::fromUtf8("保存为 ini"), this), 0, 0);
    pTopLayout->addWidget(m_pIniEdit, 0, 1);
    pTopLayout->addWidget(pBrowseIni, 0, 2);
    pTopLayout->addWidget(new QLabel(QString::fromUtf8("POS 文件"), this), 1, 0);
    pTopLayout->addWidget(m_pPosEdit, 1, 1);
    pTopLayout->addWidget(pBrowsePos, 1, 2);
    pTopLayout->addWidget(new QLabel(QString::fromUtf8("缓存目录"), this), 2, 0);
    pTopLayout->addWidget(m_pCacheEdit, 2, 1);
    pTopLayout->addWidget(new QLabel(QString::fromUtf8("相对 ini 所在目录解析"), this), 2, 2);

    QVBoxLayout* pMainLayout = new QVBoxLayout(this);
    pMainLayout->addLayout(pTopLayout);
    pMainLayout->addWidget(m_pLasTable, 1);
    QHBoxLayout* pLasButtonLayout = new QHBoxLayout;
    pLasButtonLayout->addWidget(pAddLas);
    pLasButtonLayout->addWidget(pRemoveLas);
    pLasButtonLayout->addStretch(1);
    pMainLayout->addLayout(pLasButtonLayout);
    pMainLayout->addWidget(pParamGroup);
    QHBoxLayout* pBottomLayout = new QHBoxLayout;
    pBottomLayout->addWidget(pSave);
    pBottomLayout->addWidget(pCancel);
    pBottomLayout->addStretch(1);
    pMainLayout->addLayout(pBottomLayout);
    resize(680, 560);
}


void CNewWorkspaceDialog::OnBrowseIni()
{
    const QString strPath = QFileDialog::getSaveFileName(this, QString::fromUtf8("保存工作区 ini"),
        QString(), QString::fromUtf8("工作区配置 (*.ini)"));
    if (!strPath.isEmpty())
    {
        m_pIniEdit->setText(strPath);
    }
}

void CNewWorkspaceDialog::OnBrowsePos()
{
    const QString strPath = QFileDialog::getOpenFileName(this, QString::fromUtf8("选择 POS 文件"),
        QString(), QString::fromUtf8("POS 文件 (*.txt);;所有文件 (*.*)"));
    if (!strPath.isEmpty())
    {
        m_pPosEdit->setText(strPath);
    }
}

void CNewWorkspaceDialog::OnAddLas()
{
    // 可多选；已有同路径的行不重复加
    const QStringList listPath = QFileDialog::getOpenFileNames(this, QString::fromUtf8("选择 LAS 文件"),
        QString(), QString::fromUtf8("LAS 点云 (*.las);;所有文件 (*.*)"));
    for (const QString& strPath : listPath)
    {
        bool bDup = false;
        for (i4 i = 0; i < m_pLasTable->rowCount(); ++i)
        {
            if (m_pLasTable->item(i, 1)->text() == strPath)
            {
                bDup = true;
            }
        }
        if (bDup)
        {
            continue;
        }
        const i4 i4Row = m_pLasTable->rowCount();
        m_pLasTable->insertRow(i4Row);
        m_pLasTable->setItem(i4Row, 0, new QTableWidgetItem(SuggestLabel(strPath)));
        m_pLasTable->setItem(i4Row, 1, new QTableWidgetItem(strPath));
    }
}

void CNewWorkspaceDialog::OnRemoveLas()
{
    // 从下往上删，避免行号移动
    QList<QTableWidgetItem*> listSel = m_pLasTable->selectedItems();
    std::set<i4> setRow;
    for (QTableWidgetItem* pItem : listSel)
    {
        setRow.insert(pItem->row());
    }
    for (std::set<i4>::reverse_iterator it = setRow.rbegin(); it != setRow.rend(); ++it)
    {
        m_pLasTable->removeRow(*it);
    }
}

void CNewWorkspaceDialog::OnSaveClicked()
{
    if (!CheckInputs())
    {
        return;
    }
    if (WriteIni(m_pIniEdit->text()))
    {
        m_bSaved = true;
        accept();
    }
}

bool CNewWorkspaceDialog::CheckInputs()
{
    // ini、POS、缓存目录非空；POS 与各 LAS 须存在
    const std::string strIni = m_pIniEdit->text().toUtf8().constData();
    const std::string strPos = m_pPosEdit->text().toUtf8().constData();
    if (strIni.empty() || strPos.empty() || m_pCacheEdit->text().isEmpty())
    {
        QMessageBox::warning(this, QString::fromUtf8("新建工作区"), QString::fromUtf8("ini 保存路径、POS 文件与缓存目录都不能为空"));
        return false;
    }
    std::error_code theError;
    if (!std::filesystem::is_regular_file(pathcodec::ToPath(strPos), theError) || theError)
    {
        QMessageBox::warning(this, QString::fromUtf8("新建工作区"), QString::fromUtf8("POS 文件不存在：%1").arg(m_pPosEdit->text()));
        return false;
    }

    // LAS：至少 1 条、路径存在、标签非空且互不相同
    std::vector<std::string> vecLabel;
    if (0 == m_pLasTable->rowCount())
    {
        QMessageBox::warning(this, QString::fromUtf8("新建工作区"), QString::fromUtf8("至少添加一个 LAS 来源"));
        return false;
    }
    const std::filesystem::path pathIniDir = std::filesystem::absolute(pathcodec::ToPath(strIni), theError).parent_path();
    for (i4 i = 0; i < m_pLasTable->rowCount(); ++i)
    {
        const std::string strLabel = m_pLasTable->item(i, 0)->text().toUtf8().constData();
        const std::string strLasSpec = m_pLasTable->item(i, 1)->text().toUtf8().constData();
        if (strLabel.empty() || strLasSpec.empty())
        {
            QMessageBox::warning(this, QString::fromUtf8("新建工作区"),
                QString::fromUtf8("第 %1 行的标签或 LAS 路径为空").arg(i + 1));
            return false;
        }
        STSourceConfig theSource;
        std::string strParseErr;
        if (!CWorkspaceConfig::ParseSourceSpec(strLasSpec, pathIniDir, theSource, strParseErr))
        {
            QMessageBox::warning(this, QString::fromUtf8("新建工作区"),
                QString::fromUtf8("第 %1 行 LAS 配置非法：%2").arg(i + 1).arg(QString::fromUtf8(strParseErr.c_str())));
            return false;
        }
        theError.clear();
        if (!std::filesystem::is_regular_file(pathcodec::ToPath(theSource.m_strLasPath), theError) || theError)
        {
            QMessageBox::warning(this, QString::fromUtf8("新建工作区"),
                QString::fromUtf8("LAS 文件不存在：%1").arg(QString::fromUtf8(theSource.m_strLasPath.c_str())));
            return false;
        }
        for (const std::string& strOld : vecLabel)
        {
            if (0 == _stricmp(strOld.c_str(), strLabel.c_str()))
            {
                QMessageBox::warning(this, QString::fromUtf8("新建工作区"),
                    QString::fromUtf8("标签重复：%1").arg(m_pLasTable->item(i, 0)->text()));
                return false;
            }
        }
        vecLabel.push_back(strLabel);
    }
    if (m_pLasTable->rowCount() > i4MaxSources)
    {
        QMessageBox::warning(this, QString::fromUtf8("新建工作区"),
            QString::fromUtf8("LAS 来源最多 %1 个").arg(i4MaxSources));
        return false;
    }
    return true;
}

bool CNewWorkspaceDialog::WriteIni(const QString& strIniPath)
{
    // SimpleIni 写出 UTF-8 带 BOM；路径转 ANSI 交给内部的窄路径接口（与读取一致）
    CSimpleIniA theIni;
    theIni.SetUnicode();
    theIni.SetValue("Workspace", "PosPath", m_pPosEdit->text().toUtf8().constData(),
        "POS 文件（11 列文本：GPS 周、周内秒、ECEF X/Y/Z、...）");
    theIni.SetValue("Workspace", "CacheDir", m_pCacheEdit->text().toUtf8().constData(),
        "缓存目录，相对 ini 所在目录解析");
    // 数值用 value() 再格式化，不用 text()——带后缀（如 "10.0 cm"）的文本读回时校验不过
    theIni.SetValue("Workspace", "GapCm", QString::number(m_pGapSpin->value(), 'f', 1).toUtf8().constData(),
        "层间错位阈值（cm）");
    theIni.SetValue("Workspace", "RansacTolCm", QString::number(m_pTolSpin->value(), 'f', 1).toUtf8().constData(),
        "RANSAC 内点距离（cm）；改动须重扫");
    theIni.SetValue("Workspace", "FacadeMinAreaM2", QString::number(m_pAreaSpin->value(), 'f', 1).toUtf8().constData(),
        "立面最小面积（m2）");
    theIni.SetValue("Workspace", "CellM", m_pCellCombo->currentText().toUtf8().constData(), "单元边长（m）；改动须重扫");
    theIni.SetValue("Workspace", "SamplesPerCell", m_pSamplesCombo->currentText().toUtf8().constData(),
        "每（单元，来源）保留样本数（32/64/128）；改动须重扫");
    theIni.SetValue("Workspace", "WindowN", QString::number(m_pWindowSpin->value()).toUtf8().constData(),
        "轨迹窗口：前后各 N 个轨迹点");
    theIni.SetValue("Workspace", "CentralMeridian", QString::number(m_pMeridianSpin->value(), 'f', 4).toUtf8().constData(),
        "横轴墨卡托投影中央经线（度）；改动须重扫");
    theIni.SetValue("Workspace", "FalseEasting", QString::number(m_pFalseEastSpin->value(), 'f', 1).toUtf8().constData(),
        "投影东向加常数（m）；改动须重扫");
    for (i4 i = 0; i < m_pLasTable->rowCount(); ++i)
    {
        theIni.SetValue("Sources", m_pLasTable->item(i, 0)->text().toUtf8().constData(),
            m_pLasTable->item(i, 1)->text().toUtf8().constData(), "标签 = LAS 路径");
    }
    const std::string strIni = strIniPath.toUtf8().constData();
    const std::filesystem::path pathIni = pathcodec::ToPath(strIni);
    std::error_code theError;
    if (!pathIni.parent_path().empty())
    {
        std::filesystem::create_directories(pathIni.parent_path(), theError);
    }
    if (theError || (theIni.SaveFile(pathIni.c_str(), true) < 0))
    {
        QMessageBox::warning(this, QString::fromUtf8("新建工作区"),
            QString::fromUtf8("无法写出：%1").arg(strIniPath));
        return false;
    }
    return true;
}
