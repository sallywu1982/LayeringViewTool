/*
* Copyright (c) 2026, 武汉际上导航科技有限公司
* All rights reserved.
*
* 文件名称：MainWindow.cpp
* 文件标识：见 MainWindow.h
* 摘    要：主窗口与场景拼装的实现。
*
* 当前版本：1.0
* 作    者：wusha
* 完成日期：2026年11月27日
*/

#include "MainWindow.h"
#include <QAction>
#include <QCheckBox>
#include <QCloseEvent>
#include <QComboBox>
#include <QDragEnterEvent>
#include <QDropEvent>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QMenu>
#include <QMenuBar>
#include <QMessageBox>
#include <QMimeData>
#include <QProgressBar>
#include <QPushButton>
#include <QSlider>
#include <QSpinBox>
#include <QSplitter>
#include <QStatusBar>
#include <QTabWidget>
#include <QTableWidget>
#include <QTableView>
#include <QThreadPool>
#include <QThread>
#include <QUrl>
#include <QVBoxLayout>
#include <QtConcurrent/QtConcurrentRun>
#include <algorithm>
#include <cmath>
#include <limits>
#include "LayeringError.h"
#include "Logger.h"
#include "NewWorkspaceDialog.h"
#include "PathCodec.h"

// ====================================================================== CSceneBuilder

CSceneBuilder::CSceneBuilder(const STAnalysisResult* pResult, const CPosTrajectory* pTrajectory)
    : m_pResult(pResult)
    , m_pTrajectory(pTrajectory)
{
    // 场景原点取轨迹包围盒的中心；轨迹线批次只拼一次
    m_theTrajectory.m_emMode = ModeLineStrip;
    if (NULL == m_pTrajectory)
    {
        return;
    }
    m_vec3dOrigin = m_pTrajectory->Center();
    m_theTrajectory.m_vecVertices.reserve(m_pTrajectory->Epochs().size());
    for (const STEpoch& theEpoch : m_pTrajectory->Epochs())
    {
        AddVertex(m_theTrajectory, vec3d(theEpoch.m_f8E, theEpoch.m_f8N, theEpoch.m_f8H), m_vec3dOrigin, 160, 160, 160, 255);
    }
}

void CSceneBuilder::SetOptions(bool bHeatRoad, bool bHeatFacade, f8 f8GapM, f8 f8PointSize)
{
    // 阈值变化会改变热力图的颜色，须重算
    m_bHeatDirty = m_bHeatDirty || (bHeatRoad != m_bHeatRoad) || (bHeatFacade != m_bHeatFacade)
        || (std::fabs(f8GapM - m_f8GapM) > 1.0e-9);
    m_bHeatRoad = bHeatRoad;
    m_bHeatFacade = bHeatFacade;
    m_f8GapM = f8GapM;
    m_f8PointSize = f8PointSize;
}

void CSceneBuilder::Build(const STWindowQuery& theWindow, const STFeatureQuery* pFeature,
                          const STFeature* pFeatureInfo, STRenderScene& theScene) const
{
    theScene = STRenderScene();
    theScene.m_vec3dOrigin = m_vec3dOrigin;
    vec3d vec3dMin = vec3d::Constant((std::numeric_limits<f8>::infinity)());
    vec3d vec3dMax = vec3d::Constant(-(std::numeric_limits<f8>::infinity)());

    // 坐标轴、轨迹线、时间窗内的点（拾取用的批次）
    AddAxes(theScene);
    theScene.m_vecBatches.push_back(m_theTrajectory);
    STRenderBatch theWindowBatch;
    theWindowBatch.m_f8PointSize = m_f8PointSize;
    for (i4 i = 0; i < static_cast<i4>(theWindow.m_vecPoints.size()); ++i)
    {
        const vec3d& vec3dPoint = theWindow.m_vecPoints[static_cast<size_t>(i)];
        u1 u1Red = 255;
        u1 u1Green = 255;
        u1 u1Blue = 255;
        STColorOp::SourceColor(theWindow.m_vecSources[static_cast<size_t>(i)], u1Red, u1Green, u1Blue);
        AddVertex(theWindowBatch, vec3dPoint, m_vec3dOrigin, u1Red, u1Green, u1Blue, 255);
        Expand(vec3dMin, vec3dMax, vec3dPoint);
    }
    theScene.m_i4PickBatch = static_cast<i4>(theScene.m_vecBatches.size());
    theScene.m_vecBatches.push_back(std::move(theWindowBatch));

    // 热力图
    AddHeatmap(theScene, ClassRoad);
    AddHeatmap(theScene, ClassFacade);

    // 当前轨迹点：白色大点加一条竖短线
    if ((NULL != m_pTrajectory) && (theWindow.m_i4Index >= 0) && (theWindow.m_i4Index < m_pTrajectory->Count()))
    {
        const STEpoch& theEpoch = m_pTrajectory->Epochs()[static_cast<size_t>(theWindow.m_i4Index)];
        const vec3d vec3dEpoch(theEpoch.m_f8E, theEpoch.m_f8N, theEpoch.m_f8H);
        STRenderBatch theMarker;
        theMarker.m_f8PointSize = f8EpochMarkerPointSize;
        AddVertex(theMarker, vec3dEpoch, m_vec3dOrigin, 255, 255, 255, 255);
        theScene.m_vecBatches.push_back(std::move(theMarker));
        STRenderBatch theStem;
        theStem.m_emMode = ModeLines;
        AddVertex(theStem, vec3dEpoch + vec3d(0.0, 0.0, -f8MarkerHalfHeightM), m_vec3dOrigin, 255, 255, 255, 255);
        AddVertex(theStem, vec3dEpoch + vec3d(0.0, 0.0, f8MarkerHalfHeightM), m_vec3dOrigin, 255, 255, 255, 255);
        theScene.m_vecBatches.push_back(std::move(theStem));
        if (theWindow.m_vecPoints.empty())
        {
            Expand(vec3dMin, vec3dMax, vec3dEpoch + vec3d::Constant(-10.0));
            Expand(vec3dMin, vec3dMax, vec3dEpoch + vec3d::Constant(10.0));
        }
    }

    // 选中地物：分来源着色的点、传感器视线、参考平面（半透明的排在最后）
    if ((NULL != pFeature) && (NULL != pFeatureInfo))
    {
        STRenderBatch thePoints;
        thePoints.m_f8PointSize = f8FeaturePointSize;
        for (i4 i = 0; i < static_cast<i4>(pFeature->m_vecPoints.size()); ++i)
        {
            const vec3d& vec3dPoint = pFeature->m_vecPoints[static_cast<size_t>(i)];
            u1 u1Red = 150;
            u1 u1Green = 150;
            u1 u1Blue = 150;
            if (0 != pFeature->m_vecInliers[static_cast<size_t>(i)])
            {
                STColorOp::SourceColor(pFeature->m_vecSources[static_cast<size_t>(i)], u1Red, u1Green, u1Blue);
            }
            AddVertex(thePoints, vec3dPoint, m_vec3dOrigin, u1Red, u1Green, u1Blue, 255);
            Expand(vec3dMin, vec3dMax, vec3dPoint);
        }
        theScene.m_vecBatches.push_back(std::move(thePoints));
        AddSensorLines(theScene, *pFeatureInfo);
        AddReferencePlane(theScene, *pFeatureInfo);
    }
    theScene.m_bHasBounds = std::isfinite(vec3dMin.x()) && std::isfinite(vec3dMax.x());
    theScene.m_vec3dMin = vec3dMin;
    theScene.m_vec3dMax = vec3dMax;
}

void CSceneBuilder::AddVertex(STRenderBatch& theBatch, const vec3d& vec3dPoint, const vec3d& vec3dOrigin,
                              u1 u1Red, u1 u1Green, u1 u1Blue, u1 u1Alpha)
{
    STRenderVertex theVertex;
    theVertex.m_f4X = static_cast<f4>(vec3dPoint.x() - vec3dOrigin.x());
    theVertex.m_f4Y = static_cast<f4>(vec3dPoint.y() - vec3dOrigin.y());
    theVertex.m_f4Z = static_cast<f4>(vec3dPoint.z() - vec3dOrigin.z());
    theVertex.m_u1Red = u1Red;
    theVertex.m_u1Green = u1Green;
    theVertex.m_u1Blue = u1Blue;
    theVertex.m_u1Alpha = u1Alpha;
    theBatch.m_vecVertices.push_back(theVertex);
}

void CSceneBuilder::Expand(vec3d& vec3dMin, vec3d& vec3dMax, const vec3d& vec3dPoint)
{
    vec3dMin = vec3dMin.cwiseMin(vec3dPoint);
    vec3dMax = vec3dMax.cwiseMax(vec3dPoint);
}

void CSceneBuilder::AddAxes(STRenderScene& theScene) const
{
    // 三条轴线画在场景原点，轴端用两条短线作箭头
    STRenderBatch theBatch;
    theBatch.m_emMode = ModeLines;
    const vec3d arrAxis[3] = {vec3d(1.0, 0.0, 0.0), vec3d(0.0, 1.0, 0.0), vec3d(0.0, 0.0, 1.0)};
    const vec3d arrSide[3] = {vec3d(0.0, 1.0, 0.0), vec3d(1.0, 0.0, 0.0), vec3d(1.0, 0.0, 0.0)};
    const u1 arrColor[3][3] = {{255, 40, 40}, {40, 220, 40}, {70, 120, 255}};    // 红（E）、绿（N）、蓝（H）
    for (i4 i = 0; i < 3; ++i)
    {
        const vec3d vec3dTip = f8AxisLengthM * arrAxis[i];
        const vec3d vec3dBack = 0.88 * f8AxisLengthM * arrAxis[i];
        const vec3d vec3dSide = 0.2 * f8AxisLengthM * arrSide[i];
        AddVertex(theBatch, vec3d::Zero(), m_vec3dOrigin, arrColor[i][0], arrColor[i][1], arrColor[i][2], 255);
        AddVertex(theBatch, vec3dTip, m_vec3dOrigin, arrColor[i][0], arrColor[i][1], arrColor[i][2], 255);
        AddVertex(theBatch, vec3dBack + vec3dSide, m_vec3dOrigin, arrColor[i][0], arrColor[i][1], arrColor[i][2], 255);
        AddVertex(theBatch, vec3dTip, m_vec3dOrigin, arrColor[i][0], arrColor[i][1], arrColor[i][2], 255);
        AddVertex(theBatch, vec3dBack - vec3dSide, m_vec3dOrigin, arrColor[i][0], arrColor[i][1], arrColor[i][2], 255);
        AddVertex(theBatch, vec3dTip, m_vec3dOrigin, arrColor[i][0], arrColor[i][1], arrColor[i][2], 255);
    }
    theScene.m_vecBatches.push_back(std::move(theBatch));
}

void CSceneBuilder::AddHeatmap(STRenderScene& theScene, ENUM_CELL_CLASS emClass) const
{
    if (m_bHeatDirty)
    {
        BuildHeatmap(m_theHeatRoad, m_theHeatFacade);
    }
    const bool bShow = (ClassRoad == emClass) ? m_bHeatRoad : m_bHeatFacade;
    const STRenderBatch& theBatch = (ClassRoad == emClass) ? m_theHeatRoad : m_theHeatFacade;
    if (bShow)
    {
        theScene.m_vecBatches.push_back(theBatch);
    }
}

void CSceneBuilder::BuildHeatmap(STRenderBatch& theBatchRoad, STRenderBatch& theBatchFacade) const
{
    theBatchRoad = STRenderBatch();
    theBatchFacade = STRenderBatch();
    theBatchRoad.m_f8PointSize = f8HeatPointSize;
    theBatchFacade.m_f8PointSize = f8HeatPointSize;
    m_bHeatDirty = false;
    if (NULL == m_pResult)
    {
        return;
    }

    // 每个已分类、可评估的单元在参考点处画一点，颜色按错位与阈值之比取；贴近单元边界的单元用淡紫色
    const f8 f8Scale = (m_f8GapM > 0.0) ? m_f8GapM : 1.0e-6;
    for (const STCellResult& theCell : m_pResult->m_vecCells)
    {
        STRenderBatch* pBatch = NULL;
        if (ClassRoad == theCell.m_emClass)
        {
            pBatch = &theBatchRoad;
        }
        else if (ClassFacade == theCell.m_emClass)
        {
            pBatch = &theBatchFacade;
        }
        if ((NULL == pBatch) || (theCell.m_theGap.m_i4SourceA < 0))
        {
            continue;
        }
        u1 u1Red = 255;
        u1 u1Green = 255;
        u1 u1Blue = 255;
        STColorOp::HeatColor(theCell.m_theGap.m_f8Gap / f8Scale, u1Red, u1Green, u1Blue);
        if (HasNearFace(*m_pResult, theCell))
        {
            // 贴近单元边界的单元用淡紫色，提示错位可能偏小
            u1Red = 205;
            u1Green = 160;
            u1Blue = 255;
        }
        AddVertex(*pBatch, theCell.m_vec3dCenter, m_vec3dOrigin, u1Red, u1Green, u1Blue, 255);
    }
}

bool CSceneBuilder::HasNearFace(const STAnalysisResult& theResult, const STCellResult& theCell)
{
    // 该单元的任一有效来源贴近单元边界即为真
    for (i4 j = theCell.m_i4FitBegin; j < theCell.m_i4FitBegin + theCell.m_i4FitCount; ++j)
    {
        if (0 != theResult.m_vecFits[static_cast<size_t>(j)].m_u1NearFace)
        {
            return true;
        }
    }
    return false;
}

void CSceneBuilder::AddSensorLines(STRenderScene& theScene, const STFeature& theFeature) const
{
    // 从各来源采集时刻的轨迹点位置指向地物的代表位置
    STRenderBatch theBatch;
    theBatch.m_emMode = ModeLines;
    for (const STFeatureSource& theSource : theFeature.m_vecSources)
    {
        if (theSource.m_i4EpochIndex >= 0)
        {
            AddVertex(theBatch, theSource.m_vec3dSensor, m_vec3dOrigin, 255, 220, 0, 255);
            AddVertex(theBatch, theFeature.m_vec3dCenter, m_vec3dOrigin, 255, 220, 0, 255);
        }
    }
    theScene.m_vecBatches.push_back(std::move(theBatch));
}

void CSceneBuilder::AddReferencePlane(STRenderScene& theScene, const STFeature& theFeature) const
{
    // 入口检查：法向不是零向量
    const f8 f8Length = theFeature.m_vec3dNormal.norm();
    if (f8Length <= 0.0)
    {
        return;
    }

    // 平面内的两个正交方向：法向叉天顶方向（法向竖直时改叉东向）
    const vec3d vec3dNormal = theFeature.m_vec3dNormal / f8Length;
    vec3d vec3dU = vec3dNormal.cross(vec3d(0.0, 0.0, 1.0));
    if (vec3dU.norm() < 1.0e-6)
    {
        vec3dU = vec3dNormal.cross(vec3d(1.0, 0.0, 0.0));
    }
    vec3dU.normalize();
    const vec3d vec3dV = vec3dNormal.cross(vec3dU).normalized();

    // 正方形：中心为代表位置，边长为包围盒对角线的 1.2 倍
    const vec3d vec3dExtent(theFeature.m_f8MaxE - theFeature.m_f8MinE, theFeature.m_f8MaxN - theFeature.m_f8MinN,
        theFeature.m_f8MaxZ - theFeature.m_f8MinZ);
    const f8 f8Half = (std::max<f8>)(0.5, 0.5 * f8PlaneScale * vec3dExtent.norm());
    const vec3d arrCorner[4] = {
        theFeature.m_vec3dCenter - f8Half * (vec3dU + vec3dV),
        theFeature.m_vec3dCenter + f8Half * (vec3dU - vec3dV),
        theFeature.m_vec3dCenter + f8Half * (vec3dU + vec3dV),
        theFeature.m_vec3dCenter + f8Half * (vec3dV - vec3dU)};
    const i4 arrIndex[6] = {0, 1, 2, 0, 2, 3};
    STRenderBatch theBatch;
    theBatch.m_emMode = ModeTriangles;
    theBatch.m_bBlend = true;
    for (i4 i = 0; i < 6; ++i)
    {
        AddVertex(theBatch, arrCorner[arrIndex[i]], m_vec3dOrigin, 255, 235, 120, 70);
    }
    theScene.m_vecBatches.push_back(std::move(theBatch));
}

// ====================================================================== CMainWindow

CMainWindow::CMainWindow(QWidget* pParent)
    : QMainWindow(pParent)
{
    setWindowTitle(QString::fromUtf8("分层可视化工具"));
    resize(1680, 920);
    setAcceptDrops(true);
    BuildUi();
    StartWorker();
    SetBusy(false);
}

CMainWindow::~CMainWindow()
{
    // 等后台查询结束，再停后台线程
    QThreadPool::globalInstance()->waitForDone(10000);
    if (NULL != m_pWorkerThread)
    {
        m_pWorkerThread->quit();
        m_pWorkerThread->wait();
    }
    delete m_pSceneBuilder;
}

void CMainWindow::dragEnterEvent(QDragEnterEvent* pEvent)
{
    if (pEvent->mimeData()->hasUrls())
    {
        pEvent->acceptProposedAction();
    }
}

void CMainWindow::dropEvent(QDropEvent* pEvent)
{
    // 只认第一份 ini 文件
    const QList<QUrl> listUrl = pEvent->mimeData()->urls();
    for (const QUrl& theUrl : listUrl)
    {
        const QString strPath = theUrl.toLocalFile();
        if (strPath.endsWith(QString::fromUtf8(".ini"), Qt::CaseInsensitive))
        {
            pEvent->acceptProposedAction();
            OpenWorkspace(std::string(strPath.toUtf8().constData()));
            return;
        }
    }
}

void CMainWindow::closeEvent(QCloseEvent* pEvent)
{
    if (NULL != m_pWorker)
    {
        m_pWorker->Cancel();
    }
    QMainWindow::closeEvent(pEvent);
}

void CMainWindow::BuildUi()
{
    // 菜单
    QMenu* pFileMenu = menuBar()->addMenu(QString::fromUtf8("文件"));
    m_pNewAction = pFileMenu->addAction(QString::fromUtf8("新建工作区…"));
    m_pOpenAction = pFileMenu->addAction(QString::fromUtf8("打开工作区…"));
    m_pExportAction = pFileMenu->addAction(QString::fromUtf8("导出 CSV…"));
    pFileMenu->addAction(QString::fromUtf8("退出"), this, &QWidget::close);

    // 中间：顶部状态提示条、3D 视图、底部视图与剖面工具栏
    QWidget* pCenter = new QWidget(this);
    QVBoxLayout* pCenterLayout = new QVBoxLayout(pCenter);
    m_pViewBannerBar = new QWidget(pCenter);
    QHBoxLayout* pBannerLayout = new QHBoxLayout(m_pViewBannerBar);
    pBannerLayout->setContentsMargins(8, 4, 8, 4);
    m_pViewBannerLabel = new QLabel(m_pViewBannerBar);
    m_pViewBannerLabel->setWordWrap(true);
    m_pJumpActiveButton = new QPushButton(QString::fromUtf8("跳至有点历元"), m_pViewBannerBar);
    connect(m_pJumpActiveButton, &QPushButton::clicked, this, &CMainWindow::OnJumpActiveEpochClicked);
    pBannerLayout->addWidget(m_pViewBannerLabel, 1);
    pBannerLayout->addWidget(m_pJumpActiveButton, 0);
    m_pViewBannerBar->setVisible(false);
    pCenterLayout->addWidget(m_pViewBannerBar, 0);

    m_pView = new CPointCloudView(pCenter);
    pCenterLayout->addWidget(m_pView, 1);

    QPushButton* pFitButton = new QPushButton(QString::fromUtf8("适配视图"), pCenter);
    QPushButton* pTopButton = new QPushButton(QString::fromUtf8("俯视"), pCenter);
    m_pOrthoCheck = new QCheckBox(QString::fromUtf8("正交投影"), pCenter);
    m_pSliceCheck = new QCheckBox(QString::fromUtf8("剖面裁剪"), pCenter);
    m_pSliceThickSpin = new QDoubleSpinBox(pCenter);
    m_pSliceThickSpin->setRange(0.10, 20.00);
    m_pSliceThickSpin->setDecimals(2);
    m_pSliceThickSpin->setSingleStep(0.10);
    m_pSliceThickSpin->setValue(0.40);
    m_pSliceThickSpin->setSuffix(QString::fromUtf8(" m"));
    m_pSliceThickSpin->setToolTip(QString::fromUtf8("剖面薄片总厚度（保留基准面两侧各一半厚度内的点云）"));
    m_pSectionButton = new QPushButton(QString::fromUtf8("剖面侧视"), pCenter);
    m_pSectionButton->setToolTip(QString::fromUtf8("对准当前选中地物的最大错位单元，切为正交侧视并开启薄片剖面裁剪"));
    m_pSectionButton->setEnabled(false);

    connect(pFitButton, &QPushButton::clicked, this, &CMainWindow::OnFitClicked);
    connect(pTopButton, &QPushButton::clicked, this, &CMainWindow::OnTopClicked);
    connect(m_pOrthoCheck, &QCheckBox::toggled, this, &CMainWindow::OnOrthoToggled);
    connect(m_pSliceCheck, &QCheckBox::toggled, this, &CMainWindow::OnSliceToggled);
    connect(m_pSliceThickSpin, static_cast<void (QDoubleSpinBox::*)(double)>(&QDoubleSpinBox::valueChanged),
        this, &CMainWindow::OnSliceThickChanged);
    connect(m_pSectionButton, &QPushButton::clicked, this, &CMainWindow::OnSectionClicked);

    QHBoxLayout* pViewButtonLayout = new QHBoxLayout();
    pViewButtonLayout->addWidget(pFitButton);
    pViewButtonLayout->addWidget(pTopButton);
    pViewButtonLayout->addSpacing(12);
    pViewButtonLayout->addWidget(m_pOrthoCheck);
    pViewButtonLayout->addWidget(m_pSliceCheck);
    pViewButtonLayout->addWidget(new QLabel(QString::fromUtf8("切片厚度"), pCenter));
    pViewButtonLayout->addWidget(m_pSliceThickSpin);
    pViewButtonLayout->addWidget(m_pSectionButton);
    pViewButtonLayout->addStretch(1);
    pCenterLayout->addLayout(pViewButtonLayout);
    pCenter->setLayout(pCenterLayout);

    // 三栏：左「轨迹」、中 3D 视图、右「分层」
    QSplitter* pSplitter = new QSplitter(Qt::Horizontal, this);
    pSplitter->addWidget(CreateTrajectoryPanel());
    pSplitter->addWidget(pCenter);
    pSplitter->addWidget(CreateLayeringPanel());
    pSplitter->setStretchFactor(0, 0);
    pSplitter->setStretchFactor(1, 1);
    pSplitter->setStretchFactor(2, 0);
    setCentralWidget(pSplitter);
    CreateStatusBar();
    ConnectSignals();
}

QWidget* CMainWindow::CreateTrajectoryPanel()
{
    QGroupBox* pGroup = new QGroupBox(QString::fromUtf8("轨迹"), this);
    pGroup->setFixedWidth(300);
    QGridLayout* pLayout = new QGridLayout(pGroup);

    // 轨迹点序号、滑条、步进按钮（分两行）、前后各 N 点
    m_pEpochSpin = new QSpinBox(pGroup);
    m_pEpochSpin->setRange(0, 0);
    m_pEpochSpin->setButtonSymbols(QAbstractSpinBox::NoButtons);
    pLayout->addWidget(new QLabel(QString::fromUtf8("轨迹点序号"), pGroup), 0, 0);
    pLayout->addWidget(m_pEpochSpin, 0, 1);
    m_pEpochSlider = new QSlider(Qt::Horizontal, pGroup);
    m_pEpochSlider->setRange(0, 0);
    pLayout->addWidget(m_pEpochSlider, 1, 0, 1, 2);
    const char* arrText[8] = {"«1000", "«100", "«10", "‹", "›", "10›", "100›", "1000»"};
    const i4 arrStep[8] = {-1000, -100, -10, -1, 1, 10, 100, 1000};
    for (i4 i = 0; i < 8; ++i)
    {
        pLayout->addWidget(CreateStepButton(QString::fromUtf8(arrText[i]), arrStep[i], pGroup), 2 + i / 4, i % 4);
    }
    m_pWindowNSpin = new QSpinBox(pGroup);
    m_pWindowNSpin->setRange(STParamLimits::i4WindowNMin, STParamLimits::i4WindowNMax);
    m_pWindowNSpin->setValue(STParamLimits::i4WindowNDefault);
    pLayout->addWidget(new QLabel(QString::fromUtf8("前后各 N 点"), pGroup), 4, 0);
    pLayout->addWidget(m_pWindowNSpin, 4, 1);

    // GPS 时间、北京时间、位置、时间窗
    QLabel* arrLabel[4] = {NULL, NULL, NULL, NULL};
    for (i4 i = 0; i < 4; ++i)
    {
        arrLabel[i] = new QLabel(pGroup);
        arrLabel[i]->setWordWrap(true);
        pLayout->addWidget(arrLabel[i], 5 + i, 0, 1, 2);
    }
    m_pGpsLabel = arrLabel[0];
    m_pBeijingLabel = arrLabel[1];
    m_pPosLabel = arrLabel[2];
    m_pWindowLabel = arrLabel[3];

    // 各来源点数
    m_pCountTable = new QTableWidget(0, 2, pGroup);
    m_pCountTable->setHorizontalHeaderLabels(QStringList() << QString::fromUtf8("来源") << QString::fromUtf8("点数"));
    m_pCountTable->verticalHeader()->setVisible(false);
    m_pCountTable->horizontalHeader()->setStretchLastSection(true);
    pLayout->addWidget(m_pCountTable, 9, 0, 1, 2);
    pLayout->setRowStretch(9, 1);
    pLayout->setColumnStretch(1, 1);
    pGroup->setLayout(pLayout);
    return pGroup;
}

QPushButton* CMainWindow::CreateStepButton(const QString& strText, i4 i4Step, QWidget* pParent)
{
    QPushButton* pButton = new QPushButton(strText, pParent);
    pButton->setProperty("step", i4Step);            // 步长存在按钮的属性里，点击时取用
    connect(pButton, &QPushButton::clicked, this, &CMainWindow::OnStepClicked);
    return pButton;
}

QWidget* CMainWindow::CreateLayeringPanel()
{
    QGroupBox* pGroup = new QGroupBox(QString::fromUtf8("分层"), this);
    pGroup->setFixedWidth(540);
    QVBoxLayout* pLayout = new QVBoxLayout(pGroup);
    pLayout->addWidget(CreateShowGroup(pGroup));
    pLayout->addWidget(CreateFilterGroup(pGroup));

    // 下部标签页：地物列表与标定诊断汇总
    m_pRightTabs = new QTabWidget(pGroup);
    QWidget* pFeatureTab = new QWidget(m_pRightTabs);
    QVBoxLayout* pFeatureLayout = new QVBoxLayout(pFeatureTab);
    pFeatureLayout->setContentsMargins(4, 4, 4, 4);
    CreateFeatureTable(pFeatureTab);
    pFeatureLayout->addWidget(m_pFeatureCountLabel, 0);
    pFeatureLayout->addWidget(m_pFeatureTable, 3);
    CreateDetailTable(pFeatureTab);
    pFeatureLayout->addWidget(new QLabel(QString::fromUtf8("逐来源详情（选中一行后可跳转到该来源的轨迹点）"), pFeatureTab), 0);
    pFeatureLayout->addWidget(m_pDetailTable, 2);
    pFeatureTab->setLayout(pFeatureLayout);
    m_pRightTabs->addTab(pFeatureTab, QString::fromUtf8("地物列表"));
    m_pRightTabs->addTab(CreateDiagnosticTab(m_pRightTabs), QString::fromUtf8("标定诊断"));
    pLayout->addWidget(m_pRightTabs, 1);

    // 按钮：定位、定位最大单元、跳转、导出
    m_pLocateButton = new QPushButton(QString::fromUtf8("定位"), pGroup);
    m_pLocateMaxCellButton = new QPushButton(QString::fromUtf8("定位最大单元"), pGroup);
    m_pLocateMaxCellButton->setToolTip(QString::fromUtf8("将相机直接移至当前选中地物内错位最大的单个网格单元"));
    m_pJumpButton = new QPushButton(QString::fromUtf8("跳转到该来源轨迹点"), pGroup);
    m_pExportButton = new QPushButton(QString::fromUtf8("导出 CSV…"), pGroup);
    QHBoxLayout* pButtonLayout = new QHBoxLayout();
    pButtonLayout->addWidget(m_pLocateButton);
    pButtonLayout->addWidget(m_pLocateMaxCellButton);
    pButtonLayout->addWidget(m_pJumpButton);
    pButtonLayout->addWidget(m_pExportButton);
    pButtonLayout->addStretch(1);
    pLayout->addLayout(pButtonLayout);
    pGroup->setLayout(pLayout);
    return pGroup;
}

QWidget* CMainWindow::CreateShowGroup(QWidget* pParent)
{
    // 热力图开关、点大小
    QGroupBox* pGroup = new QGroupBox(QString::fromUtf8("显示"), pParent);
    m_pRoadCheck = new QCheckBox(QString::fromUtf8("路面热力图"), pGroup);
    m_pRoadCheck->setChecked(true);
    m_pFacadeCheck = new QCheckBox(QString::fromUtf8("立面热力图"), pGroup);
    m_pFacadeCheck->setChecked(true);
    m_pPointSizeSlider = new QSlider(Qt::Horizontal, pGroup);
    m_pPointSizeSlider->setRange(1, 8);
    m_pPointSizeSlider->setValue(2);
    m_pPointSizeLabel = new QLabel(QString::fromUtf8("点大小 2"), pGroup);
    QHBoxLayout* pLayout = new QHBoxLayout(pGroup);
    pLayout->addWidget(m_pRoadCheck);
    pLayout->addWidget(m_pFacadeCheck);
    pLayout->addWidget(m_pPointSizeLabel);
    pLayout->addWidget(m_pPointSizeSlider);
    pGroup->setLayout(pLayout);
    return pGroup;
}

QWidget* CMainWindow::CreateFilterGroup(QWidget* pParent)
{
    // 层间错位阈值、立面最小面积、类别（范围与缺省值统一取自 STParamLimits）
    QGroupBox* pGroup = new QGroupBox(QString::fromUtf8("筛选"), pParent);
    m_pGapSpin = new QDoubleSpinBox(pGroup);
    m_pGapSpin->setRange(STParamLimits::f8GapCmMin, STParamLimits::f8GapCmMax);
    m_pGapSpin->setDecimals(1);
    m_pGapSpin->setSingleStep(0.5);
    m_pGapSpin->setValue(STParamLimits::f8GapCmDefault);
    m_pGapSpin->setSuffix(QString::fromUtf8(" cm"));
    m_pMinAreaSpin = new QDoubleSpinBox(pGroup);
    m_pMinAreaSpin->setRange(STParamLimits::f8FacadeMinAreaMin, STParamLimits::f8FacadeMinAreaMax);
    m_pMinAreaSpin->setDecimals(1);
    m_pMinAreaSpin->setValue(STParamLimits::f8FacadeMinAreaDefault);
    m_pMinAreaSpin->setSuffix(QString::fromUtf8(" m²"));
    m_pClassCombo = new QComboBox(pGroup);
    m_pClassCombo->addItem(QString::fromUtf8("全部"));
    m_pClassCombo->addItem(QString::fromUtf8("路面"));
    m_pClassCombo->addItem(QString::fromUtf8("建筑立面"));
    QGridLayout* pLayout = new QGridLayout(pGroup);
    pLayout->addWidget(new QLabel(QString::fromUtf8("层间错位阈值"), pGroup), 0, 0);
    pLayout->addWidget(m_pGapSpin, 0, 1);
    pLayout->addWidget(new QLabel(QString::fromUtf8("立面最小面积"), pGroup), 0, 2);
    pLayout->addWidget(m_pMinAreaSpin, 0, 3);
    pLayout->addWidget(new QLabel(QString::fromUtf8("类别"), pGroup), 0, 4);
    pLayout->addWidget(m_pClassCombo, 0, 5);
    pLayout->setColumnStretch(1, 1);
    pLayout->setColumnStretch(3, 1);
    pLayout->setColumnStretch(5, 1);
    pGroup->setLayout(pLayout);
    return pGroup;
}

void CMainWindow::CreateFeatureTable(QWidget* pParent)
{
    // 地物列表：模型 + 排序筛选模型 + 表格视图
    m_pFeatureCountLabel = new QLabel(QString::fromUtf8("地物列表（打开工作区后显示）"), pParent);
    m_pFeatureModel = new CFeatureTableModel(this);
    m_pSortModel = new CFeatureSortModel(this);
    m_pSortModel->setSourceModel(m_pFeatureModel);
    m_pFeatureTable = new QTableView(pParent);
    m_pFeatureTable->setModel(m_pSortModel);
    m_pFeatureTable->setSortingEnabled(true);
    m_pFeatureTable->setSelectionBehavior(QAbstractItemView::SelectRows);
    m_pFeatureTable->setSelectionMode(QAbstractItemView::SingleSelection);
    m_pFeatureTable->setEditTriggers(QAbstractItemView::NoEditTriggers);
    m_pFeatureTable->setAlternatingRowColors(true);
    m_pFeatureTable->verticalHeader()->setVisible(false);
    m_pFeatureTable->horizontalHeader()->setStretchLastSection(true);
    m_pFeatureTable->sortByColumn(2, Qt::DescendingOrder);
}

void CMainWindow::CreateDetailTable(QWidget* pParent)
{
    // 逐来源详情（含抽样结果与全分辨率精算结果对照）
    const char* arrHeader[17] = {"来源", "样本数", "内点数", "内点占比(%)", "点带位置(cm)", "厚度(cm)",
        "全分内点", "精算位置(cm)", "精算厚度(cm)", "最小采集时刻", "中位采集时刻", "最大采集时刻",
        "北京时间", "轨迹点", "传感器E", "传感器N", "传感器H"};
    QStringList vecHeader;
    for (i4 i = 0; i < 17; ++i)
    {
        vecHeader << QString::fromUtf8(arrHeader[i]);
    }
    m_pDetailTable = new QTableWidget(0, 17, pParent);
    m_pDetailTable->setHorizontalHeaderLabels(vecHeader);
    m_pDetailTable->verticalHeader()->setVisible(false);
    m_pDetailTable->setEditTriggers(QAbstractItemView::NoEditTriggers);
    m_pDetailTable->setSelectionBehavior(QAbstractItemView::SelectRows);
    m_pDetailTable->setAlternatingRowColors(true);
}

QWidget* CMainWindow::CreateDiagnosticTab(QWidget* pParent)
{
    QWidget* pTab = new QWidget(pParent);
    QVBoxLayout* pLayout = new QVBoxLayout(pTab);
    pLayout->setContentsMargins(4, 4, 4, 4);
    m_pDiagSummaryLabel = new QLabel(QString::fromUtf8("标定诊断汇总（打开工作区后显示）"), pTab);
    pLayout->addWidget(m_pDiagSummaryLabel);

    auto fnMakeDiagTable = [pTab](const QStringList& vecHeader) -> QTableWidget*
    {
        QTableWidget* pTable = new QTableWidget(0, vecHeader.size(), pTab);
        pTable->setHorizontalHeaderLabels(vecHeader);
        pTable->verticalHeader()->setVisible(false);
        pTable->setEditTriggers(QAbstractItemView::NoEditTriggers);
        pTable->setSelectionBehavior(QAbstractItemView::SelectRows);
        pTable->setAlternatingRowColors(true);
        return pTable;
    };

    pLayout->addWidget(new QLabel(QString::fromUtf8("按分组汇总（同雷达去/回 · 雷达间同向 · 雷达间异向）"), pTab));
    m_pGroupDiagTable = fnMakeDiagTable(QStringList()
        << QString::fromUtf8("分组") << QString::fromUtf8("类别") << QString::fromUtf8("样本数")
        << QString::fromUtf8("超阈值(%)") << QString::fromUtf8("P50(cm)")
        << QString::fromUtf8("P90(cm)") << QString::fromUtf8("最大(cm)"));
    pLayout->addWidget(m_pGroupDiagTable, 2);

    pLayout->addWidget(new QLabel(QString::fromUtf8("按来源对汇总（带符号中位差 = 来源B − 来源A，用于判断系统偏移）"), pTab));
    m_pPairDiagTable = fnMakeDiagTable(QStringList()
        << QString::fromUtf8("来源对") << QString::fromUtf8("分组") << QString::fromUtf8("类别")
        << QString::fromUtf8("单元数") << QString::fromUtf8("超阈值(%)") << QString::fromUtf8("P50(cm)")
        << QString::fromUtf8("P90(cm)") << QString::fromUtf8("最大(cm)") << QString::fromUtf8("符号中位(cm)"));
    pLayout->addWidget(m_pPairDiagTable, 3);

    pLayout->addWidget(new QLabel(QString::fromUtf8("按单来源点带厚度汇总（P90 − P10，用于排查时间同步/内参异常）"), pTab));
    m_pSourceDiagTable = fnMakeDiagTable(QStringList()
        << QString::fromUtf8("来源") << QString::fromUtf8("类别") << QString::fromUtf8("单元数")
        << QString::fromUtf8("P50厚度(cm)") << QString::fromUtf8("P90厚度(cm)") << QString::fromUtf8("最大厚度(cm)"));
    pLayout->addWidget(m_pSourceDiagTable, 2);

    pTab->setLayout(pLayout);
    return pTab;
}

void CMainWindow::CreateStatusBar()
{
    // 阶段文字、进度条、取消按钮
    QStatusBar* pStatusBar = statusBar();
    m_pStageLabel = new QLabel(this);
    m_pProgressBar = new QProgressBar(this);
    m_pProgressBar->setRange(0, 100);
    m_pProgressBar->setFixedWidth(260);
    m_pCancelButton = new QPushButton(QString::fromUtf8("取消"), this);
    pStatusBar->addWidget(m_pStageLabel, 1);
    pStatusBar->addPermanentWidget(m_pProgressBar);
    pStatusBar->addPermanentWidget(m_pCancelButton);
}

void CMainWindow::ConnectSignals()
{
    // 菜单
    connect(m_pNewAction, &QAction::triggered, this, &CMainWindow::OnNewWorkspaceClicked);
    connect(m_pOpenAction, &QAction::triggered, this, &CMainWindow::OnOpenClicked);
    connect(m_pExportAction, &QAction::triggered, this, &CMainWindow::OnExportClicked);
    connect(m_pExportButton, &QPushButton::clicked, this, &CMainWindow::OnExportClicked);

    // 轨迹面板
    connect(m_pEpochSlider, &QSlider::valueChanged, this, &CMainWindow::OnEpochSlider);
    connect(m_pEpochSpin, static_cast<void (QSpinBox::*)(int)>(&QSpinBox::valueChanged), this, &CMainWindow::OnEpochSpin);
    connect(m_pWindowNSpin, static_cast<void (QSpinBox::*)(int)>(&QSpinBox::valueChanged), this, &CMainWindow::OnWindowNSpin);

    // 分层面板
    connect(m_pRoadCheck, &QCheckBox::stateChanged, this, &CMainWindow::OnHeatOptionChanged);
    connect(m_pFacadeCheck, &QCheckBox::stateChanged, this, &CMainWindow::OnHeatOptionChanged);
    connect(m_pPointSizeSlider, &QSlider::valueChanged, this, &CMainWindow::OnHeatOptionChanged);
    connect(m_pGapSpin, &QDoubleSpinBox::editingFinished, this, &CMainWindow::OnFilterChanged);
    connect(m_pMinAreaSpin, &QDoubleSpinBox::editingFinished, this, &CMainWindow::OnFilterChanged);
    connect(m_pClassCombo, static_cast<void (QComboBox::*)(int)>(&QComboBox::currentIndexChanged), this,
        &CMainWindow::OnClassChanged);
    connect(m_pFeatureTable->selectionModel(), &QItemSelectionModel::currentRowChanged, this,
        &CMainWindow::OnFeatureSelected);
    connect(m_pDetailTable, &QTableWidget::cellClicked, this, &CMainWindow::OnDetailRowClicked);
    connect(m_pLocateButton, &QPushButton::clicked, this, &CMainWindow::OnLocateClicked);
    connect(m_pLocateMaxCellButton, &QPushButton::clicked, this, &CMainWindow::OnLocateMaxCellClicked);
    connect(m_pJumpButton, &QPushButton::clicked, this, &CMainWindow::OnJumpClicked);

    // 后台查询
    m_pWindowWatcher = new QFutureWatcher<std::shared_ptr<STWindowQuery>>(this);
    connect(m_pWindowWatcher, &QFutureWatcher<std::shared_ptr<STWindowQuery>>::finished, this, &CMainWindow::OnWindowReady);
    m_pFeatureWatcher = new QFutureWatcher<std::shared_ptr<STFeatureQuery>>(this);
    connect(m_pFeatureWatcher, &QFutureWatcher<std::shared_ptr<STFeatureQuery>>::finished, this,
        &CMainWindow::OnFeatureReady);
}

void CMainWindow::StartWorker()
{
    // 后台任务对象没有父窗口，移到后台线程；线程结束时自动销毁
    m_pWorkerThread = new QThread(this);
    m_pWorker = new CAnalysisWorker();
    m_pWorker->moveToThread(m_pWorkerThread);
    connect(m_pWorkerThread, &QThread::finished, m_pWorker, &QObject::deleteLater);
    connect(m_pWorker, &CAnalysisWorker::Progress, this, &CMainWindow::OnProgress);
    connect(m_pWorker, &CAnalysisWorker::Finished, this, &CMainWindow::OnOpenFinished);
    // m_bCancel 为原子标志：必须用直连，否则工作线程阻塞在 Open() 时队列槽函数无法执行
    connect(m_pCancelButton, &QPushButton::clicked, m_pWorker, &CAnalysisWorker::Cancel, Qt::DirectConnection);
    m_pWorkerThread->start();
}

void CMainWindow::OpenWorkspace(const std::string& strIniPath)
{
    // 入口检查：没有正在进行的任务
    if (m_bBusy || strIniPath.empty())
    {
        return;
    }
    m_strIniPath = QString::fromUtf8(strIniPath.c_str());
    CLogger::Write("打开工作区：" + strIniPath);
    SetBusy(true);
    m_pStageLabel->setText(QString::fromUtf8("准备打开"));
    m_pWorker->SetWorkspace(strIniPath);
    QMetaObject::invokeMethod(m_pWorker, "Run", Qt::QueuedConnection);
}

void CMainWindow::OnNewWorkspaceClicked()
{
    // 对话框保存成功后直接打开工作区
    CNewWorkspaceDialog theDialog(this);
    if (QDialog::Accepted == theDialog.exec())
    {
        OpenWorkspace(theDialog.IniPath().toUtf8().constData());
    }
}

void CMainWindow::OnOpenClicked()
{
    const QString strPath = QFileDialog::getOpenFileName(this, QString::fromUtf8("打开工作区"), QString(),
        QString::fromUtf8("工作区配置 (*.ini)"));
    if (!strPath.isEmpty())
    {
        OpenWorkspace(std::string(strPath.toUtf8().constData()));
    }
}

void CMainWindow::OnExportClicked()
{
    // 入口检查：工作区已打开
    if ((NULL == m_pPipeline) || m_bBusy)
    {
        return;
    }

    // 列表里的全部行（筛选后的顺序）
    std::vector<STFeature> vecFeatures;
    for (i4 i = 0; i < m_pSortModel->rowCount(); ++i)
    {
        const QModelIndex theSourceIndex = m_pSortModel->mapToSource(m_pSortModel->index(i, 0));
        const STFeature* pFeature = m_pFeatureModel->FeatureOf(theSourceIndex.row());
        if (NULL != pFeature)
        {
            vecFeatures.push_back(*pFeature);
        }
    }
    if (vecFeatures.empty() && m_pPipeline->Result().m_vecCells.empty())
    {
        QMessageBox::information(this, QString::fromUtf8("导出 CSV"), QString::fromUtf8("没有评估数据，无需导出"));
        return;
    }
    const QString strPath = QFileDialog::getSaveFileName(this, QString::fromUtf8("导出 CSV"),
        QString::fromUtf8("layering_features.csv"), QString::fromUtf8("CSV 文件 (*.csv)"));
    if (strPath.isEmpty())
    {
        return;
    }
    const i4 i4Code = CPipeline::ExportCsv(std::string(strPath.toUtf8().constData()), vecFeatures,
        m_pPipeline->Result(), m_pPipeline->Trajectory(), m_pGapSpin->value() / 100.0);
    if (LV_OK == i4Code)
    {
        statusBar()->showMessage(QString::fromUtf8("已导出 %1 个地物：%2").arg(vecFeatures.size()).arg(strPath), 10000);
    }
    else
    {
        QMessageBox::warning(this, QString::fromUtf8("导出 CSV"),
            QString::fromUtf8("无法写入：%1").arg(strPath));
    }
}

void CMainWindow::OnProgress(int i4Percent, const QString& strStage)
{
    m_pProgressBar->setValue(i4Percent);
    m_pStageLabel->setText(strStage);
}

void CMainWindow::OnOpenFinished(int i4Code, const QString& strMessage)
{
    SetBusy(false);
    m_pStageLabel->setText(QString());
    if (LV_OK != i4Code)
    {
        if (LV_ERR_CANCELLED != i4Code)
        {
            QMessageBox::warning(this, QString::fromUtf8("打开失败"), strMessage
                + QString::fromUtf8("\n详见控制台与日志文件"));
        }
        return;
    }

    // 取走流程对象；先清空上一工作区的 3D 场景、剖面裁剪与选择，避免新查询完成前残留旧画面
    m_pPipeline = m_pWorker->TakePipeline();
    if (!m_pPipeline)
    {
        return;
    }
    const CPosTrajectory& theTrajectory = m_pPipeline->Trajectory();
    const STWorkspaceConfig& theConfig = m_pPipeline->Config();
    m_pWindow.reset();
    ClearFeature();
    m_pSliceCheck->blockSignals(true);
    m_pSliceCheck->setChecked(false);
    m_pSliceCheck->blockSignals(false);
    m_pView->SetSliceClip(false, 0.5 * m_pSliceThickSpin->value());
    m_pView->SetScene(STRenderScene());
    UpdateViewBanner();
    delete m_pSceneBuilder;
    m_pSceneBuilder = new CSceneBuilder(&m_pPipeline->Result(), &theTrajectory);
    m_pFeatureModel->SetTrajectory(&theTrajectory, m_pPipeline->Result().m_i4GpsWeek);
    m_pFeatureModel->SetResult(&m_pPipeline->Result());

    // 参数控件取工作区配置的值（不触发重算）
    m_pGapSpin->blockSignals(true);
    m_pGapSpin->setValue(theConfig.m_f8GapM * 100.0);
    m_pGapSpin->blockSignals(false);
    m_pMinAreaSpin->blockSignals(true);
    m_pMinAreaSpin->setValue(theConfig.m_f8FacadeMinAreaM2);
    m_pMinAreaSpin->blockSignals(false);
    m_pWindowNSpin->blockSignals(true);
    m_pWindowNSpin->setValue(theConfig.m_i4WindowN);
    m_pWindowNSpin->blockSignals(false);
    m_pClassCombo->blockSignals(true);
    m_pClassCombo->setCurrentIndex(0);
    m_pClassCombo->blockSignals(false);
    m_pSortModel->SetClassFilter(0);
    m_pEpochSlider->blockSignals(true);
    m_pEpochSlider->setRange(0, theTrajectory.Count() - 1);
    m_pEpochSlider->blockSignals(false);
    m_pEpochSpin->blockSignals(true);
    m_pEpochSpin->setRange(0, theTrajectory.Count() - 1);
    m_pEpochSpin->blockSignals(false);
    RebuildFeatures();
    UpdateCountTable(std::vector<i4>(m_pPipeline->Result().m_vecSources.size(), 0));
    setWindowTitle(QString::fromUtf8("分层可视化工具 - ") + QString::fromUtf8(theConfig.m_strIniPath.c_str()));
    SetBusy(false);
    SetEpoch(0);
}

void CMainWindow::SetEpoch(i4 i4Index)
{
    // 入口检查：工作区已打开、没有正在进行的任务
    if ((NULL == m_pPipeline) || m_bBusy)
    {
        return;
    }
    const i4 i4Count = m_pPipeline->Trajectory().Count();
    i4Index = (std::max<i4>)(0, (std::min<i4>)(i4Count - 1, i4Index));

    // 输入框与滑条互相同步；同步期间不发请求
    m_bEpochSync = true;
    m_pEpochSpin->setValue(i4Index);
    m_pEpochSlider->setValue(i4Index);
    m_bEpochSync = false;
    UpdateEpochLabels();
    RequestWindow();
}

void CMainWindow::OnEpochSlider(int i4Value)
{
    if (m_bEpochSync)
    {
        return;
    }
    ClearFeature();
    SetEpoch(i4Value);
}

void CMainWindow::OnEpochSpin()
{
    if (m_bEpochSync)
    {
        return;
    }
    ClearFeature();
    SetEpoch(m_pEpochSpin->value());
}

void CMainWindow::OnStepClicked()
{
    // 步长存在发信号的按钮的属性里
    const i4 i4Step = sender()->property("step").toInt();
    ClearFeature();
    SetEpoch(m_pEpochSpin->value() + i4Step);
}

void CMainWindow::OnWindowNSpin()
{
    if (m_bEpochSync)
    {
        return;
    }
    ClearFeature();
    UpdateEpochLabels();
    RequestWindow();
}

void CMainWindow::RequestWindow()
{
    // 入口检查：工作区已打开
    if (NULL == m_pPipeline)
    {
        return;
    }

    // 新请求到来时代次加 1；监视对象的代次记下来，结果回来时若已有更新的请求就丢弃
    ++m_u4WindowGeneration;
    std::shared_ptr<CPipeline> pPipeline = m_pPipeline;
    const i4 i4Index = m_pEpochSpin->value();
    const i4 i4N = m_pWindowNSpin->value();
    m_pWindowWatcher->future().cancel();
    QFuture<std::shared_ptr<STWindowQuery>> theFuture = QtConcurrent::run([pPipeline, i4Index, i4N]()
        -> std::shared_ptr<STWindowQuery>
    {
        std::shared_ptr<STWindowQuery> pQuery(new STWindowQuery());
        pQuery->m_i4Code = pPipeline->QueryWindow(i4Index, i4N, *pQuery);
        return pQuery;
    });
    m_u4WindowWatcherGeneration = m_u4WindowGeneration;
    m_pWindowWatcher->setFuture(theFuture);
}

void CMainWindow::OnWindowReady()
{
    // 已有更新的请求：丢弃
    if (m_u4WindowWatcherGeneration != m_u4WindowGeneration)
    {
        return;
    }
    const std::shared_ptr<STWindowQuery> pQuery = m_pWindowWatcher->result();
    if (NULL == pQuery)
    {
        return;
    }
    if (LV_OK != pQuery->m_i4Code)
    {
        std::string strText;
        CLvError::Text(pQuery->m_i4Code, strText);
        CLogger::Write("时间窗查询失败：" + strText);
        statusBar()->showMessage(QString::fromUtf8("时间窗查询失败：") + QString::fromUtf8(strText.c_str()), 10000);
        return;
    }
    m_pWindow = pQuery;
    ShowWindow(*pQuery);
}

void CMainWindow::ShowWindow(const STWindowQuery& theQuery)
{
    UpdateCountTable(theQuery.m_vecCounts);
    UpdateViewBanner();

    // 没有选中地物时，注视点跟随当前轨迹点；距离过远或过近时回到 40 m
    if (!m_bHasSelection)
    {
        STEpochInfo theInfo;
        if (0 == m_pPipeline->Trajectory().EpochInfo(theQuery.m_i4Index, theInfo))
        {
            f8 f8Distance = m_pView->Distance();
            if ((f8Distance < 1.0) || (f8Distance > 300.0))
            {
                f8Distance = 40.0;
            }
            m_pView->LookAt(vec3d(theInfo.m_f8E, theInfo.m_f8N, theInfo.m_f8H), f8Distance);
        }
    }
    RebuildScene();
}

void CMainWindow::UpdateEpochLabels()
{
    // 入口检查：工作区已打开
    if (NULL == m_pPipeline)
    {
        m_pGpsLabel->setText(QString());
        m_pBeijingLabel->setText(QString());
        m_pPosLabel->setText(QString());
        m_pWindowLabel->setText(QString());
        return;
    }
    STEpochInfo theInfo;
    if (0 != m_pPipeline->Trajectory().EpochInfo(m_pEpochSpin->value(), theInfo))
    {
        return;
    }
    f8 f8Begin = 0.0;
    f8 f8End = 0.0;
    i4 i4First = 0;
    i4 i4Last = 0;
    m_pPipeline->Trajectory().WindowOf(theInfo.m_i4Index, m_pWindowNSpin->value(), f8Begin, f8End, i4First, i4Last);
    m_pGpsLabel->setText(QString::fromUtf8("周 %1  周内秒 %2").arg(theInfo.m_i4GpsWeek)
        .arg(QString::fromStdString(STTextOp::Number(theInfo.m_f8GpsSecond, 3))));
    m_pBeijingLabel->setText(QString::fromUtf8("北京时间 %1").arg(QString::fromStdString(theInfo.m_strBeijing)));
    m_pPosLabel->setText(QString::fromUtf8("E %1  N %2  H %3")
        .arg(QString::fromStdString(STTextOp::Number(theInfo.m_f8E, 3)))
        .arg(QString::fromStdString(STTextOp::Number(theInfo.m_f8N, 3)))
        .arg(QString::fromStdString(STTextOp::Number(theInfo.m_f8H, 3))));
    m_pWindowLabel->setText(QString::fromUtf8("时间窗 [%1, %2]  %3 ms  轨迹点 %4～%5")
        .arg(QString::fromStdString(STTextOp::Number(f8Begin, 3)))
        .arg(QString::fromStdString(STTextOp::Number(f8End, 3)))
        .arg(QString::fromStdString(STTextOp::Number((f8End - f8Begin) * 1000.0, 1)))
        .arg(i4First).arg(i4Last));
}

void CMainWindow::UpdateCountTable(const std::vector<i4>& vecCounts)
{
    // 入口检查：工作区已打开
    if (NULL == m_pPipeline)
    {
        return;
    }
    const STAnalysisResult& theResult = m_pPipeline->Result();
    m_pCountTable->setRowCount(static_cast<int>(theResult.m_vecSources.size()));
    for (i4 i = 0; i < static_cast<i4>(theResult.m_vecSources.size()); ++i)
    {
        const i4 i4Count = (i < static_cast<i4>(vecCounts.size())) ? vecCounts[static_cast<size_t>(i)] : 0;
        QTableWidgetItem* pLabel = new QTableWidgetItem(QString::fromStdString(theResult.m_vecSources[static_cast<size_t>(i)].m_strLabel));
        QTableWidgetItem* pCount = new QTableWidgetItem(QString::number(i4Count));
        pCount->setTextAlignment(Qt::AlignRight | Qt::AlignVCenter);
        m_pCountTable->setItem(i, 0, pLabel);
        m_pCountTable->setItem(i, 1, pCount);
    }
}

void CMainWindow::OnHeatOptionChanged()
{
    m_pPointSizeLabel->setText(QString::fromUtf8("点大小 %1").arg(m_pPointSizeSlider->value()));
    RebuildScene();
}

void CMainWindow::OnFilterChanged()
{
    if (!m_bBusy)
    {
        RebuildFeatures();
        RebuildScene();
    }
}

void CMainWindow::OnClassChanged(int i4Index)
{
    m_pSortModel->SetClassFilter(i4Index);
    m_pFeatureCountLabel->setText(QString::fromUtf8("地物 %1 个（按层间错位从大到小）")
        .arg(m_pSortModel->rowCount()));
}

void CMainWindow::RebuildFeatures()
{
    // 入口检查：工作区已打开
    if ((NULL == m_pPipeline) || m_bBusy)
    {
        return;
    }
    const f8 f8GapM = m_pGapSpin->value() / 100.0;
    const f8 f8MinArea = m_pMinAreaSpin->value();
    m_vecFeatures.clear();
    const i4 i4Code = m_pPipeline->Rebuild(f8GapM, f8MinArea, m_vecFeatures);
    if (LV_OK != i4Code)
    {
        std::string strText;
        CLvError::Text(i4Code, strText);
        CLogger::Write("生成地物列表失败：" + strText);
        return;
    }

    // 选中的地物在新阈值下可能不再达标（编号随列表重排，按类别与首个成员单元辨认）
    bool bStillValid = false;
    if (m_bHasSelection && !m_theSelectedFeature.m_vecCells.empty())
    {
        for (const STFeature& theFeature : m_vecFeatures)
        {
            if ((theFeature.m_emClass == m_theSelectedFeature.m_emClass) && !theFeature.m_vecCells.empty()
                && (theFeature.m_vecCells.front() == m_theSelectedFeature.m_vecCells.front()))
            {
                m_theSelectedFeature = theFeature;
                bStillValid = true;
            }
        }
    }
    if (m_bHasSelection && !bStillValid)
    {
        ClearFeature();
    }
    m_pFeatureModel->SetGapThreshold(f8GapM);
    m_pFeatureModel->SetFeatures(m_vecFeatures);
    m_pSortModel->sort(2, Qt::DescendingOrder);
    m_pFeatureCountLabel->setText(QString::fromUtf8("地物 %1 个（按层间错位从大到小）").arg(m_pSortModel->rowCount()));
    UpdateDiagnostics(f8GapM);
    CLogger::Write("层间错位阈值 " + STTextOp::Number(f8GapM * 100.0, 1) + " cm、立面最小面积 "
        + STTextOp::Number(f8MinArea, 1) + " m2：地物 " + std::to_string(m_vecFeatures.size()) + " 个");
}

void CMainWindow::UpdateDiagnostics(f8 f8GapM)
{
    if (NULL == m_pPipeline)
    {
        return;
    }
    const STAnalysisResult& theResult = m_pPipeline->Result();
    STDiagnosticSummary theSummary;
    CLayeringAnalyzer::BuildDiagnostics(theResult, f8GapM, theSummary);
    m_pDiagSummaryLabel->setText(QString::fromUtf8("按当前层间错位阈值 %1 cm 统计（含全部已分类路面与立面单元）")
        .arg(QString::fromStdString(STTextOp::Number(theSummary.m_f8GapM * 100.0, 1))));

    auto fnFillTable = [](QTableWidget* pTable, const std::vector<QStringList>& vecRows, i4 i4LeftCols)
    {
        if (NULL == pTable)
        {
            return;
        }
        pTable->setRowCount(static_cast<int>(vecRows.size()));
        for (i4 i = 0; i < static_cast<i4>(vecRows.size()); ++i)
        {
            const QStringList& vecRow = vecRows[static_cast<size_t>(i)];
            for (i4 j = 0; j < vecRow.size(); ++j)
            {
                QTableWidgetItem* pItem = new QTableWidgetItem(vecRow[j]);
                pItem->setTextAlignment(((j < i4LeftCols) ? Qt::AlignLeft : Qt::AlignRight) | Qt::AlignVCenter);
                pTable->setItem(i, j, pItem);
            }
        }
        pTable->resizeColumnsToContents();
    };

    std::vector<QStringList> vecGroupRows;
    for (const STGroupDiag& theItem : theSummary.m_vecGroups)
    {
        const f8 f8Pct = (theItem.m_i4PairCellCount > 0)
            ? (100.0 * static_cast<f8>(theItem.m_i4OverThresholdCount) / static_cast<f8>(theItem.m_i4PairCellCount))
            : 0.0;
        vecGroupRows.push_back(QStringList()
            << QString::fromStdString(CLayeringAnalyzer::PairGroupText(theItem.m_emGroup))
            << ((ClassRoad == theItem.m_emClass) ? QString::fromUtf8("路面") : QString::fromUtf8("建筑立面"))
            << QString::number(theItem.m_i4PairCellCount)
            << QString::fromUtf8("%1 (%2%)").arg(theItem.m_i4OverThresholdCount)
                .arg(QString::fromStdString(STTextOp::Number(f8Pct, 1)))
            << QString::fromStdString(STTextOp::Number(theItem.m_f8P50Gap * 100.0, 2))
            << QString::fromStdString(STTextOp::Number(theItem.m_f8P90Gap * 100.0, 2))
            << QString::fromStdString(STTextOp::Number(theItem.m_f8MaxGap * 100.0, 2)));
    }
    fnFillTable(m_pGroupDiagTable, vecGroupRows, 2);

    std::vector<QStringList> vecPairRows;
    const i4 i4SourceCount = static_cast<i4>(theResult.m_vecSources.size());
    for (const STPairDiag& theItem : theSummary.m_vecPairs)
    {
        if ((theItem.m_i4SourceA < 0) || (theItem.m_i4SourceA >= i4SourceCount)
            || (theItem.m_i4SourceB < 0) || (theItem.m_i4SourceB >= i4SourceCount))
        {
            continue;
        }
        const f8 f8Pct = (theItem.m_i4CellCount > 0)
            ? (100.0 * static_cast<f8>(theItem.m_i4OverThresholdCount) / static_cast<f8>(theItem.m_i4CellCount))
            : 0.0;
        const std::string strPair = theResult.m_vecSources[static_cast<size_t>(theItem.m_i4SourceA)].m_strLabel
            + " / " + theResult.m_vecSources[static_cast<size_t>(theItem.m_i4SourceB)].m_strLabel;
        vecPairRows.push_back(QStringList()
            << QString::fromStdString(strPair)
            << QString::fromStdString(CLayeringAnalyzer::PairGroupText(theItem.m_emGroup))
            << ((ClassRoad == theItem.m_emClass) ? QString::fromUtf8("路面") : QString::fromUtf8("建筑立面"))
            << QString::number(theItem.m_i4CellCount)
            << QString::fromUtf8("%1 (%2%)").arg(theItem.m_i4OverThresholdCount)
                .arg(QString::fromStdString(STTextOp::Number(f8Pct, 1)))
            << QString::fromStdString(STTextOp::Number(theItem.m_f8P50Gap * 100.0, 2))
            << QString::fromStdString(STTextOp::Number(theItem.m_f8P90Gap * 100.0, 2))
            << QString::fromStdString(STTextOp::Number(theItem.m_f8MaxGap * 100.0, 2))
            << QString::fromStdString(CPipeline::SignedNumber(theItem.m_f8SignedMedian * 100.0, 2)));
    }
    fnFillTable(m_pPairDiagTable, vecPairRows, 3);

    std::vector<QStringList> vecSourceRows;
    for (const STSourceDiag& theItem : theSummary.m_vecSources)
    {
        if (static_cast<i4>(theItem.m_u1Source) >= i4SourceCount)
        {
            continue;
        }
        vecSourceRows.push_back(QStringList()
            << QString::fromStdString(theResult.m_vecSources[static_cast<size_t>(theItem.m_u1Source)].m_strLabel)
            << ((ClassRoad == theItem.m_emClass) ? QString::fromUtf8("路面") : QString::fromUtf8("建筑立面"))
            << QString::number(theItem.m_i4CellCount)
            << QString::fromStdString(STTextOp::Number(theItem.m_f8P50Thick * 100.0, 2))
            << QString::fromStdString(STTextOp::Number(theItem.m_f8P90Thick * 100.0, 2))
            << QString::fromStdString(STTextOp::Number(theItem.m_f8MaxThick * 100.0, 2)));
    }
    fnFillTable(m_pSourceDiagTable, vecSourceRows, 2);
}

void CMainWindow::RebuildScene()
{
    // 入口检查：场景拼装对象与时间窗结果都已就绪
    if ((NULL == m_pSceneBuilder) || (NULL == m_pPipeline) || (NULL == m_pWindow))
    {
        return;
    }
    m_pSceneBuilder->SetOptions(m_pRoadCheck->isChecked(), m_pFacadeCheck->isChecked(),
        m_pGapSpin->value() / 100.0, static_cast<f8>(m_pPointSizeSlider->value()));
    STRenderScene theScene;
    m_pSceneBuilder->Build(*m_pWindow, (m_bHasSelection && m_pFeatureQuery) ? m_pFeatureQuery.get() : NULL,
        m_bHasSelection ? &m_theSelectedFeature : NULL, theScene);
    m_pView->SetScene(std::move(theScene));
}

void CMainWindow::OnFeatureSelected(const QModelIndex& theIndex)
{
    // 入口检查：索引有效、工作区已打开
    if ((NULL == m_pPipeline) || !theIndex.isValid())
    {
        return;
    }
    const QModelIndex theSourceIndex = m_pSortModel->mapToSource(theIndex);
    const STFeature* pFeature = m_pFeatureModel->FeatureOf(theSourceIndex.row());
    if (NULL == pFeature)
    {
        return;
    }

    // 先记下地物、显示详情并画出参考平面，再在后台取它的点
    m_theSelectedFeature = *pFeature;
    m_bHasSelection = true;
    m_pFeatureQuery.reset();
    m_pDetailTable->setRowCount(0);
    ShowDetail(*pFeature);
    m_pLocateButton->setEnabled(true);
    m_pLocateMaxCellButton->setEnabled(true);
    m_pSectionButton->setEnabled(true);
    m_pJumpButton->setEnabled(false);
    LocateSelected();
    RebuildScene();
    RequestFeature(*pFeature);
}

void CMainWindow::RequestFeature(const STFeature& theFeature)
{
    ++m_u4FeatureGeneration;
    std::shared_ptr<CPipeline> pPipeline = m_pPipeline;
    const STFeature theCopy = theFeature;
    statusBar()->showMessage(QString::fromUtf8("正在取地物 %1 的点…").arg(theFeature.m_i4Id));
    m_pFeatureWatcher->future().cancel();
    QFuture<std::shared_ptr<STFeatureQuery>> theFuture = QtConcurrent::run([pPipeline, theCopy]()
        -> std::shared_ptr<STFeatureQuery>
    {
        std::shared_ptr<STFeatureQuery> pQuery(new STFeatureQuery());
        pQuery->m_i4Code = pPipeline->QueryFeature(theCopy, *pQuery);
        return pQuery;
    });
    m_u4FeatureWatcherGeneration = m_u4FeatureGeneration;
    m_pFeatureWatcher->setFuture(theFuture);
}

void CMainWindow::OnFeatureReady()
{
    // 已有更新的请求，或已取消选中：丢弃
    if ((m_u4FeatureWatcherGeneration != m_u4FeatureGeneration) || !m_bHasSelection)
    {
        return;
    }
    const std::shared_ptr<STFeatureQuery> pQuery = m_pFeatureWatcher->result();
    if (NULL == pQuery)
    {
        return;
    }
    if (LV_OK != pQuery->m_i4Code)
    {
        std::string strText;
        CLvError::Text(pQuery->m_i4Code, strText);
        statusBar()->showMessage(QString::fromUtf8("取地物的点失败：") + QString::fromUtf8(strText.c_str()), 10000);
        return;
    }
    m_pFeatureQuery = pQuery;
    ShowDetail(m_theSelectedFeature);
    RebuildScene();
    QString strMsg = QString::fromUtf8("地物 %1：%2").arg(m_theSelectedFeature.m_i4Id)
        .arg(QString::fromUtf8(SourceCountText(pQuery->m_vecCounts).c_str()));
    if (pQuery->m_bHasExact)
    {
        strMsg += QString::fromUtf8("  |  全分辨率精算错位 %1 cm（带符号 %2 cm，抽样评估 %3 cm）")
            .arg(QString::fromStdString(STTextOp::Number(pQuery->m_theExactGap.m_f8Gap * 100.0, 2)))
            .arg(QString::fromStdString(CPipeline::SignedNumber(pQuery->m_theExactGap.m_f8Signed * 100.0, 2)))
            .arg(QString::fromStdString(STTextOp::Number(m_theSelectedFeature.m_theGap.m_f8Gap * 100.0, 2)));
    }
    statusBar()->showMessage(strMsg, 15000);
}

void CMainWindow::OnLocateClicked()
{
    LocateSelected();
}

void CMainWindow::OnLocateMaxCellClicked()
{
    if (!m_bHasSelection || (NULL == m_pPipeline))
    {
        return;
    }
    const vec3d vec3dFocus = SelectedMaxGapCenter();
    const f8 f8CellM = m_pPipeline->Result().m_f8CellM;
    const f8 f8Distance = (std::max<f8>)(4.0, 3.0 * f8CellM);
    if (ClassRoad == m_theSelectedFeature.m_emClass)
    {
        m_pView->SetTopView();
    }
    else
    {
        m_pView->SetNormalView(vec3dFocus, m_theSelectedFeature.m_vec3dNormal);
    }
    m_pView->LookAt(vec3dFocus, f8Distance);
    if (m_pView->IsSliceClipEnabled())
    {
        m_pView->SetSliceOrigin(vec3dFocus);
    }
}

void CMainWindow::OnJumpClicked()
{
    // 详情表中选中一行的来源：取它的轨迹点序号，保持该地物为选中状态
    const i4 i4Source = SelectedDetailSource();
    if ((i4Source < 0) || !m_bHasSelection)
    {
        return;
    }
    for (const STFeatureSource& theSource : m_theSelectedFeature.m_vecSources)
    {
        if ((i4Source == static_cast<i4>(theSource.m_u1Source)) && (theSource.m_i4EpochIndex >= 0))
        {
            SetEpoch(theSource.m_i4EpochIndex);
            return;
        }
    }
    statusBar()->showMessage(QString::fromUtf8("该来源的采集时刻超出 POS 范围，无法跳转"), 10000);
}

void CMainWindow::OnDetailRowClicked(int i4Row, int i4Column)
{
    (void)i4Column;
    m_pJumpButton->setEnabled(m_bHasSelection && (i4Row >= 0));
}

void CMainWindow::OnFitClicked()
{
    m_pView->FitView();
}

void CMainWindow::OnTopClicked()
{
    m_pView->SetTopView();
}

void CMainWindow::OnOrthoToggled(bool bChecked)
{
    m_pView->SetOrtho(bChecked);
    UpdateViewBanner();
}

void CMainWindow::OnSliceToggled(bool bChecked)
{
    m_pView->SetSliceClip(bChecked, 0.5 * m_pSliceThickSpin->value());
    UpdateViewBanner();
}

void CMainWindow::OnSliceThickChanged(double f8ThicknessM)
{
    m_pView->SetSliceHalfThickness(0.5 * static_cast<f8>(f8ThicknessM));
    UpdateViewBanner();
}

void CMainWindow::OnSectionClicked()
{
    if (!m_bHasSelection || (NULL == m_pPipeline))
    {
        return;
    }
    const vec3d vec3dFocus = SelectedMaxGapCenter();
    const f8 f8CellM = m_pPipeline->Result().m_f8CellM;
    const f8 f8Distance = (std::max<f8>)(4.0, 2.5 * f8CellM);
    const f8 f8HalfThick = 0.5 * m_pSliceThickSpin->value();
    m_pView->SetCrossSectionView(vec3dFocus, m_theSelectedFeature.m_vec3dNormal, f8Distance, f8HalfThick);

    m_pOrthoCheck->blockSignals(true);
    m_pOrthoCheck->setChecked(true);
    m_pOrthoCheck->blockSignals(false);
    m_pSliceCheck->blockSignals(true);
    m_pSliceCheck->setChecked(true);
    m_pSliceCheck->blockSignals(false);
    UpdateViewBanner();
}

void CMainWindow::OnJumpActiveEpochClicked()
{
    if ((NULL == m_pPipeline) || m_bBusy)
    {
        return;
    }
    i4 i4TargetEpoch = -1;
    if (m_pPipeline->FindNearestActiveEpoch(m_pEpochSpin->value(), i4TargetEpoch))
    {
        ClearFeature();
        SetEpoch(i4TargetEpoch);
    }
    else
    {
        statusBar()->showMessage(QString::fromUtf8("当前 POS 时间范围内未找到任何雷达点云"), 10000);
    }
}

void CMainWindow::ClearFeature()
{
    ++m_u4FeatureGeneration;
    m_bHasSelection = false;
    m_pFeatureQuery.reset();
    m_pDetailTable->setRowCount(0);
    m_pLocateButton->setEnabled(false);
    m_pLocateMaxCellButton->setEnabled(false);
    m_pSectionButton->setEnabled(false);
    m_pJumpButton->setEnabled(false);
    if (NULL != m_pSceneBuilder)
    {
        RebuildScene();
    }
    UpdateViewBanner();
}

vec3d CMainWindow::SelectedMaxGapCenter() const
{
    if ((NULL != m_pPipeline) && (m_theSelectedFeature.m_i4MaxGapCellIndex >= 0)
        && (m_theSelectedFeature.m_i4MaxGapCellIndex < static_cast<i4>(m_pPipeline->Result().m_vecCells.size())))
    {
        return m_pPipeline->Result().m_vecCells[static_cast<size_t>(m_theSelectedFeature.m_i4MaxGapCellIndex)].m_vec3dCenter;
    }
    return m_theSelectedFeature.m_vec3dCenter;
}

void CMainWindow::UpdateViewBanner()
{
    if (NULL == m_pViewBannerBar)
    {
        return;
    }
    const bool bZeroWindow = (NULL != m_pPipeline) && (NULL != m_pWindow) && m_pWindow->m_vecPoints.empty()
        && !m_bHasSelection;
    const bool bOrtho = (NULL != m_pView) && m_pView->IsOrtho();
    const bool bSlice = (NULL != m_pView) && m_pView->IsSliceClipEnabled();

    QStringList vecParts;
    if (bZeroWindow)
    {
        vecParts << QString::fromUtf8("当前时间窗 [%1, %2] 内无点云（0 点）— POS 该时段可能未开始/已结束激光采集")
            .arg(QString::fromStdString(STTextOp::Number(m_pWindow->m_f8Begin, 3)))
            .arg(QString::fromStdString(STTextOp::Number(m_pWindow->m_f8End, 3)));
    }
    if (bOrtho || bSlice)
    {
        QStringList vecModes;
        if (bOrtho)
        {
            vecModes << QString::fromUtf8("正交投影");
        }
        if (bSlice)
        {
            vecModes << QString::fromUtf8("剖面薄片裁剪（厚度 %1 m）")
                .arg(QString::fromStdString(STTextOp::Number(2.0 * m_pView->SliceHalfThickness(), 2)));
        }
        vecParts << (QString::fromUtf8("视图模式：") + vecModes.join(QString::fromUtf8(" + ")));
    }

    if (vecParts.isEmpty())
    {
        m_pViewBannerBar->setVisible(false);
        return;
    }
    m_pViewBannerLabel->setText(vecParts.join(QString::fromUtf8("   |   ")));
    m_pJumpActiveButton->setVisible(bZeroWindow);
    m_pViewBannerBar->setStyleSheet(bZeroWindow
        ? QString::fromUtf8("QWidget { background-color: #FFF4CE; color: #5C3C00; border: 1px solid #E0C46C; border-radius: 3px; }"
            " QPushButton { background-color: #FFFFFF; padding: 2px 8px; }")
        : QString::fromUtf8("QWidget { background-color: #E8F4FD; color: #0D3C61; border: 1px solid #90CAF9; border-radius: 3px; }"));
    m_pViewBannerBar->setVisible(true);
}

void CMainWindow::LocateSelected()
{
    // 入口检查：有选中的地物
    if (!m_bHasSelection)
    {
        return;
    }
    const STFeature& theFeature = m_theSelectedFeature;
    const vec3d vec3dExtent(theFeature.m_f8MaxE - theFeature.m_f8MinE, theFeature.m_f8MaxN - theFeature.m_f8MinN,
        theFeature.m_f8MaxZ - theFeature.m_f8MinZ);
    const f8 f8Distance = (std::max<f8>)(10.0, 1.2 * vec3dExtent.norm());
    const vec3d vec3dCenter = theFeature.m_vec3dCenter;

    // 路面：俯视；立面：沿参考平面的法向看
    if (ClassRoad == theFeature.m_emClass)
    {
        m_pView->SetTopView();
    }
    else
    {
        m_pView->SetNormalView(vec3dCenter, theFeature.m_vec3dNormal);
    }
    m_pView->LookAt(vec3dCenter, f8Distance);
}

void CMainWindow::ShowDetail(const STFeature& theFeature)
{
    // 各来源一行：点带位置、厚度、采集时刻、北京时间、轨迹点、传感器位置
    const i4 i4Count = static_cast<i4>(theFeature.m_vecSources.size());
    m_pDetailTable->setRowCount(i4Count);
    for (i4 i = 0; i < i4Count; ++i)
    {
        const STFeatureSource& theSource = theFeature.m_vecSources[static_cast<size_t>(i)];
        const f8 f8Ratio = (theSource.m_i4SampleCount > 0)
            ? 100.0 * static_cast<f8>(theSource.m_i4InlierCount) / static_cast<f8>(theSource.m_i4SampleCount) : 0.0;
        std::string strBeijing;
        if (NULL != m_pPipeline)
        {
            m_pPipeline->Trajectory().ToBeijing(m_pPipeline->Result().m_i4GpsWeek, theSource.m_f8TMed, strBeijing);
        }
        QString strExactInliers = QString::fromUtf8("-");
        QString strExactBand = QString::fromUtf8("-");
        QString strExactThick = QString::fromUtf8("-");
        if ((NULL != m_pFeatureQuery) && (m_pFeatureQuery->m_i4Id == theFeature.m_i4Id))
        {
            const size_t u4Src = static_cast<size_t>(theSource.m_u1Source);
            if (u4Src < m_pFeatureQuery->m_vecInlierCounts.size())
            {
                strExactInliers = QString::number(m_pFeatureQuery->m_vecInlierCounts[u4Src]);
            }
            if ((u4Src < m_pFeatureQuery->m_vecExactBandPos.size())
                && std::isfinite(m_pFeatureQuery->m_vecExactBandPos[u4Src]))
            {
                strExactBand = QString::fromStdString(
                    STTextOp::Number(m_pFeatureQuery->m_vecExactBandPos[u4Src] * 100.0, 2));
            }
            if ((u4Src < m_pFeatureQuery->m_vecExactThick.size())
                && std::isfinite(m_pFeatureQuery->m_vecExactThick[u4Src]))
            {
                strExactThick = QString::fromStdString(
                    STTextOp::Number(m_pFeatureQuery->m_vecExactThick[u4Src] * 100.0, 2));
            }
        }
        const QStringList vecRow = QStringList()
            << QString::fromStdString(theSource.m_strLabel)
            << QString::number(theSource.m_i4SampleCount)
            << QString::number(theSource.m_i4InlierCount)
            << QString::fromStdString(STTextOp::Number(f8Ratio, 1))
            << QString::fromStdString(STTextOp::Number(theSource.m_f8BandPos * 100.0, 2))
            << QString::fromStdString(STTextOp::Number(theSource.m_f8Thick * 100.0, 2))
            << strExactInliers
            << strExactBand
            << strExactThick
            << QString::fromStdString(STTextOp::Number(theSource.m_f8TMin, 3))
            << QString::fromStdString(STTextOp::Number(theSource.m_f8TMed, 3))
            << QString::fromStdString(STTextOp::Number(theSource.m_f8TMax, 3))
            << QString::fromStdString(strBeijing)
            << ((theSource.m_i4EpochIndex >= 0) ? QString::number(theSource.m_i4EpochIndex)
                : QString::fromUtf8("超出范围"))
            << QString::fromStdString(STTextOp::Number(theSource.m_vec3dSensor.x(), 3))
            << QString::fromStdString(STTextOp::Number(theSource.m_vec3dSensor.y(), 3))
            << QString::fromStdString(STTextOp::Number(theSource.m_vec3dSensor.z(), 3));
        for (i4 j = 0; j < 17; ++j)
        {
            QTableWidgetItem* pItem = new QTableWidgetItem(vecRow[j]);
            pItem->setTextAlignment(Qt::AlignRight | Qt::AlignVCenter);
            pItem->setData(Qt::UserRole, static_cast<int>(theSource.m_u1Source));   // 来源序号存在各单元里
            m_pDetailTable->setItem(i, j, pItem);
        }
    }
    m_pDetailTable->resizeColumnsToContents();
}

i4 CMainWindow::SelectedDetailSource() const
{
    const i4 i4Row = m_pDetailTable->currentRow();
    if (i4Row < 0)
    {
        return -1;
    }
    const QTableWidgetItem* pItem = m_pDetailTable->item(i4Row, 0);
    return (NULL == pItem) ? -1 : pItem->data(Qt::UserRole).toInt();
}

std::string CMainWindow::SourceCountText(const std::vector<i4>& vecCounts) const
{
    std::string strText;
    if (NULL == m_pPipeline)
    {
        return strText;
    }
    const STAnalysisResult& theResult = m_pPipeline->Result();
    for (i4 i = 0; i < static_cast<i4>(theResult.m_vecSources.size()); ++i)
    {
        if (i > 0)
        {
            strText += " / ";
        }
        strText += theResult.m_vecSources[static_cast<size_t>(i)].m_strLabel + " "
            + std::to_string((i < static_cast<i4>(vecCounts.size())) ? vecCounts[static_cast<size_t>(i)] : 0);
    }
    return strText;
}

void CMainWindow::SetBusy(bool bBusy)
{
    // 处理中，或尚未打开工作区时，操作入口不可用
    m_bBusy = bBusy;
    const bool bReady = !m_bBusy && (NULL != m_pPipeline);
    m_pOpenAction->setEnabled(!m_bBusy);
    m_pNewAction->setEnabled(!m_bBusy);
    m_pExportAction->setEnabled(bReady);
    m_pExportButton->setEnabled(bReady);
    m_pEpochSpin->setEnabled(bReady);
    m_pEpochSlider->setEnabled(bReady);
    m_pWindowNSpin->setEnabled(bReady);
    m_pGapSpin->setEnabled(bReady);
    m_pMinAreaSpin->setEnabled(bReady);
    m_pClassCombo->setEnabled(bReady);
    m_pRoadCheck->setEnabled(bReady);
    m_pFacadeCheck->setEnabled(bReady);
    m_pPointSizeSlider->setEnabled(bReady);
    m_pCancelButton->setEnabled(m_bBusy);
    if (!m_bHasSelection)
    {
        m_pLocateButton->setEnabled(false);
        m_pLocateMaxCellButton->setEnabled(false);
        m_pSectionButton->setEnabled(false);
        m_pJumpButton->setEnabled(false);
    }
    if (bReady)
    {
        m_pStageLabel->setText(QString::fromUtf8("轨迹点：%1 个；来源：%2 个。拖动滑条或用步进按钮查看时间窗内的点云")
            .arg(m_pPipeline->Trajectory().Count()).arg(m_pPipeline->Result().m_vecSources.size()));
    }
}
