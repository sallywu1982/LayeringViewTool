/*
* Copyright (c) 2026, 武汉际上导航科技有限公司
* All rights reserved.
*
* 文件名称：MainWindow.h
* 文件标识：见《分层可视化工具详细设计_2026-11-26.md》第 9 章
* 摘    要：主窗口。左侧「轨迹」面板、中间 3D 视图、右侧「分层」面板、状态栏（进度、阶段、取消）。
*           打开工作区在工作线程执行（CAnalysisWorker）；时间窗查询与地物取点在 QtConcurrent 线程池
*           执行，结果以“代次”判定是否过期。
*
* 当前版本：1.0
* 作    者：wusha
* 完成日期：2026年11月27日
*/

#ifndef MAIN_WINDOW_H
#define MAIN_WINDOW_H

#include <QFutureWatcher>
#include <QMainWindow>
#include <QString>
#include <memory>
#include <vector>
#include "AnalysisWorker.h"
#include "FeatureTableModel.h"
#include "Pipeline.h"
#include "PointCloudView.h"

class QCheckBox;
class QComboBox;
class QDragEnterEvent;
class QDropEvent;
class QLabel;
class QProgressBar;
class QPushButton;
class QSlider;
class QSpinBox;
class QDoubleSpinBox;
class QTabWidget;
class QTableWidget;
class QTableView;
class QThread;

// 由评估结果与查询结果拼出一帧的显示内容（详细设计 8.2）
class CSceneBuilder
{
public:
    /*
    功能介绍：构造：记下评估结果与轨迹（调用方保证它们在构建期间有效）
    函数输入参数：pResult     - 评估结果（热力图用）
                  pTrajectory - 轨迹（轨迹线与场景原点用）
    */
    CSceneBuilder(const STAnalysisResult* pResult, const CPosTrajectory* pTrajectory);

    /*
    功能介绍：设置显示选项：热力图开关、错位阈值（热力图色标）、点大小
    函数输入参数：bHeatRoad    - 是否画路面热力图
                  bHeatFacade  - 是否画立面热力图
                  f8GapM       - 层间错位阈值（m），色标为 0～2 倍阈值
                  f8PointSize  - 时间窗内的点的点大小（像素）
    */
    void SetOptions(bool bHeatRoad, bool bHeatFacade, f8 f8GapM, f8 f8PointSize);

    /*
    功能介绍：拼出一帧的显示内容
    函数输入参数：theWindow     - 时间窗内的点
                  pFeature      - 选中地物的点（未选中为空）
                  pFeatureInfo  - 选中地物（参考平面、传感器视线用；未选中为空）
    函数输出参数：theScene      - 显示内容
    */
    void Build(const STWindowQuery& theWindow, const STFeatureQuery* pFeature, const STFeature* pFeatureInfo,
               STRenderScene& theScene) const;

private:
    /*
    功能介绍：把一个点加进批次（坐标减去场景原点）
    函数输入参数：theBatch - 批次；vec3dPoint - 点（ENH）；vec3dOrigin - 场景原点
                  u1Red、u1Green、u1Blue、u1Alpha - 颜色
    */
    static void AddVertex(STRenderBatch& theBatch, const vec3d& vec3dPoint, const vec3d& vec3dOrigin,
                          u1 u1Red, u1 u1Green, u1 u1Blue, u1 u1Alpha);

    /*
    功能介绍：把点并入包围盒
    函数输出参数：vec3dMin、vec3dMax - 包围盒
    */
    static void Expand(vec3d& vec3dMin, vec3d& vec3dMax, const vec3d& vec3dPoint);

    /*
    功能介绍：坐标轴（带箭头），画在场景原点
    函数输出参数：theScene - 批次追加
    */
    void AddAxes(STRenderScene& theScene) const;

    /*
    功能介绍：轨迹线（全部历元），浅灰
    函数输出参数：theScene - 批次追加
    */
    void AddTrajectory(STRenderScene& theScene) const;

    /*
    功能介绍：热力图：每个可评估单元在参考点处画一点，按错位取色
    函数输入参数：emClass - 路面或立面
    函数输出参数：theScene - 批次追加
    */
    void AddHeatmap(STRenderScene& theScene, ENUM_CELL_CLASS emClass) const;

    /*
    功能介绍：判断单元是否有贴近单元边界的有效来源
    函数输入参数：theResult - 评估结果；theCell - 单元
    函数返回值：有则返回 true
    */
    static bool HasNearFace(const STAnalysisResult& theResult, const STCellResult& theCell);

    /*
    功能介绍：热力图的两个批次（按类别缓存，显示选项变化时重算）
    函数输出参数：theBatchRoad、theBatchFacade - 两个批次
    */
    void BuildHeatmap(STRenderBatch& theBatchRoad, STRenderBatch& theBatchFacade) const;

    /*
    功能介绍：选中地物的参考平面：以代表位置为中心的正方形，边长为地物包围盒对角线的 1.2 倍，
              贴合参考平面法向，浅黄半透明
    函数输入参数：theFeature - 地物
    函数输出参数：theScene   - 批次追加
    */
    void AddReferencePlane(STRenderScene& theScene, const STFeature& theFeature) const;

    /*
    功能介绍：传感器视线：从地物各来源采集时刻的轨迹点位置指向地物的代表位置，黄色
    函数输入参数：theFeature - 地物
    函数输出参数：theScene   - 批次追加
    */
    void AddSensorLines(STRenderScene& theScene, const STFeature& theFeature) const;

    const STAnalysisResult* m_pResult;             // 评估结果（不拥有）
    const CPosTrajectory* m_pTrajectory;           // 轨迹（不拥有）
    vec3d m_vec3dOrigin = vec3d::Zero();           // 场景原点：轨迹包围盒的中心
    bool m_bHeatRoad = true;                       // 是否画路面热力图
    bool m_bHeatFacade = true;                     // 是否画立面热力图
    mutable bool m_bHeatDirty = true;              // 热力图批次是否需要重算（Build 为常值函数，故可变）
    f8 m_f8GapM = 0.10;                            // 层间错位阈值（m）
    f8 m_f8PointSize = 2.0;                        // 点大小（像素）
    mutable STRenderBatch m_theTrajectory;         // 轨迹线批次（相对场景原点）
    mutable STRenderBatch m_theHeatRoad;           // 路面热力图批次
    mutable STRenderBatch m_theHeatFacade;         // 立面热力图批次

    static constexpr f8 f8AxisLengthM = 5.0;               // 坐标轴长度（m）
    static constexpr f8 f8MarkerHalfHeightM = 0.5;         // 当前轨迹点竖短线的半长（m）
    static constexpr f8 f8EpochMarkerPointSize = 12.0;     // 当前轨迹点的点大小（像素）
    static constexpr f8 f8HeatPointSize = 3.0;             // 热力图的点大小（像素）
    static constexpr f8 f8FeaturePointSize = 4.0;          // 选中地物的点大小（像素）
    static constexpr f8 f8PlaneScale = 1.2;                // 参考平面边长 / 地物包围盒对角线
};

class CMainWindow : public QMainWindow
{
    Q_OBJECT

public:
    explicit CMainWindow(QWidget* pParent = NULL);
    ~CMainWindow();

    /*
    功能介绍：打开工作区（程序启动时由命令行带入，或把 ini 拖进窗口）
    函数输入参数：strIniPath - 工作区 ini 文件路径（UTF-8 字节）
    */
    void OpenWorkspace(const std::string& strIniPath);

protected:
    /*
    功能介绍：Qt 的虚函数：接受拖入的 ini 文件
    函数输入参数：pEvent - 事件
    */
    void dragEnterEvent(QDragEnterEvent* pEvent) override;

    /*
    功能介绍：Qt 的虚函数：放下 ini 文件即打开它
    函数输入参数：pEvent - 事件
    */
    void dropEvent(QDropEvent* pEvent) override;

    /*
    功能介绍：Qt 的虚函数：关闭窗口前停掉后台线程
    函数输入参数：pEvent - 事件
    */
    void closeEvent(QCloseEvent* pEvent) override;

private slots:
    // 菜单
    void OnOpenClicked();               // 「打开工作区…」：选 ini 并打开
    void OnNewWorkspaceClicked();       // 「新建工作区…」：对话框里建 ini 并打开
    void OnExportClicked();             // 「导出 CSV…」：把当前列表写出

    // 后台任务
    void OnProgress(int i4Percent, const QString& strStage);
    void OnOpenFinished(int i4Code, const QString& strMessage);

    // 轨迹面板
    void OnEpochSlider(int i4Value);    // 拖动滑条
    void OnEpochSpin();                 // 轨迹点序号的输入框
    void OnStepClicked();               // 步进按钮（发信号的按钮带步长）
    void OnWindowNSpin();               // 前后各 N 点
    void OnWindowReady();               // 时间窗查询完成

    // 分层面板
    void OnHeatOptionChanged();         // 热力图开关、点大小
    void OnFilterChanged();             // 阈值、最小面积
    void OnClassChanged(int i4Index);   // 类别筛选
    void OnFeatureSelected(const QModelIndex& theIndex);
    void OnFeatureReady();              // 地物取点完成
    void OnLocateClicked();             // 「定位」
    void OnLocateMaxCellClicked();      // 「定位最大单元」
    void OnJumpClicked();               // 「跳转到该来源轨迹点」
    void OnDetailRowClicked(int i4Row, int i4Column);

    // 视图按钮与剖面控件
    void OnFitClicked();                // 「适配视图」
    void OnTopClicked();                // 「俯视」
    void OnOrthoToggled(bool bChecked); // 「正交投影」
    void OnSliceToggled(bool bChecked); // 「剖面裁剪」
    void OnSliceThickChanged(double f8ThicknessM); // 剖面总厚度（m）
    void OnSectionClicked();            // 「剖面侧视」
    void OnJumpActiveEpochClicked();    // 「跳至有点历元」

private:
    /*
    功能介绍：建菜单、轨迹面板、分层面板、状态栏，并连接信号与槽
    */
    void BuildUi();

    /*
    功能介绍：建左侧「轨迹」面板
    函数返回值：面板
    */
    QWidget* CreateTrajectoryPanel();

    /*
    功能介绍：建右侧「分层」面板
    函数返回值：面板
    */
    QWidget* CreateLayeringPanel();

    /*
    功能介绍：建分层面板的「显示」组：热力图开关、点大小
    函数输入参数：pParent - 父窗口
    函数返回值：组框
    */
    QWidget* CreateShowGroup(QWidget* pParent);

    /*
    功能介绍：建分层面板的「筛选」组：层间错位阈值、立面最小面积、类别
    函数输入参数：pParent - 父窗口
    函数返回值：组框
    */
    QWidget* CreateFilterGroup(QWidget* pParent);

    /*
    功能介绍：建地物列表的表格视图（模型、排序筛选模型）
    函数输入参数：pParent - 父窗口
    */
    void CreateFeatureTable(QWidget* pParent);

    /*
    功能介绍：建逐来源详情表
    函数输入参数：pParent - 父窗口
    */
    void CreateDetailTable(QWidget* pParent);

    /*
    功能介绍：建「标定诊断」标签页（按分组、来源对、单来源厚度汇总表）
    函数输入参数：pParent - 父窗口
    函数返回值：标签页控件
    */
    QWidget* CreateDiagnosticTab(QWidget* pParent);

    /*
    功能介绍：按当前层间错位阈值刷新「标定诊断」汇总表
    函数输入参数：f8GapM - 层间错位阈值（m）
    */
    void UpdateDiagnostics(f8 f8GapM);

    /*
    功能介绍：建一个步进按钮
    函数输入参数：strText    - 按钮文字
                  i4Step     - 步长（轨迹点数）
                  pParent    - 父窗口
    函数返回值：按钮
    */
    QPushButton* CreateStepButton(const QString& strText, i4 i4Step, QWidget* pParent);

    /*
    功能介绍：建状态栏：进度条、阶段文字、取消按钮
    */
    void CreateStatusBar();

    /*
    功能介绍：连接信号与槽
    */
    void ConnectSignals();

    /*
    功能介绍：启动后台线程，并把“开始打开”接到工作对象
    */
    void StartWorker();

    /*
    功能介绍：把轨迹点序号改到 i4Index（夹到范围内），并发起时间窗查询
    函数输入参数：i4Index - 轨迹点序号
    */
    void SetEpoch(i4 i4Index);

    /*
    功能介绍：发起时间窗查询（新请求到来时代次加 1，旧结果作废）
    */
    void RequestWindow();

    /*
    功能介绍：发起选中地物的取点
    函数输入参数：theFeature - 地物
    */
    void RequestFeature(const STFeature& theFeature);

    /*
    功能介绍：按阈值、最小面积重新生成地物列表并刷新表格
    */
    void RebuildFeatures();

    /*
    功能介绍：重新拼出 3D 视图的显示内容
    */
    void RebuildScene();

    /*
    功能介绍：更新左侧的轨迹信息（GPS 时间、北京时间、位置、时间窗）
    */
    void UpdateEpochLabels();

    /*
    功能介绍：更新左侧的各来源点数表
    函数输入参数：vecCounts - 各来源的点数
    */
    void UpdateCountTable(const std::vector<i4>& vecCounts);

    /*
    功能介绍：显示时间窗查询的结果
    函数输入参数：theQuery - 时间窗内的点
    */
    void ShowWindow(const STWindowQuery& theQuery);

    /*
    功能介绍：显示选中地物的取点结果，并把相机对准它
    函数输入参数：theQuery - 地物的点
    */
    void ShowFeature(const STFeatureQuery& theQuery);

    /*
    功能介绍：清除选中的地物
    */
    void ClearFeature();

    /*
    功能介绍：把相机对准选中的地物：路面俯视，立面沿参考平面的法向看；距离为地物包围盒对角线的 1.2 倍
    */
    void LocateSelected();

    /*
    功能介绍：取当前选中地物中最大错位成员单元的参考中心（无有效单元序号时回退到地物代表位置）
    函数返回值：ENH 坐标
    */
    vec3d SelectedMaxGapCenter() const;

    /*
    功能介绍：刷新 3D 视图顶部的信息提示条（时间窗 0 点提醒及快捷跳转按钮、正交/剖面模式提示）
    */
    void UpdateViewBanner();

    /*
    功能介绍：右侧逐来源详情表：显示选中地物的各来源
    函数输入参数：theFeature - 地物
    */
    void ShowDetail(const STFeature& theFeature);

    /*
    功能介绍：取详情表中当前选中的来源序号
    函数返回值：来源序号；没有选中行时为 -1
    */
    i4 SelectedDetailSource() const;

    /*
    功能介绍：把各来源的点数拼成一句话（状态栏提示用），如 "L1-go 123 / L1-back 456"
    函数输入参数：vecCounts - 各来源的点数
    函数返回值：文字
    */
    std::string SourceCountText(const std::vector<i4>& vecCounts) const;

    /*
    功能介绍：设置“正在处理”状态：面板可用与否、取消按钮可用与否
    函数输入参数：bBusy - 是否正在处理
    */
    void SetBusy(bool bBusy);

    QThread* m_pWorkerThread = NULL;                    // 后台线程
    CAnalysisWorker* m_pWorker = NULL;                  // 后台任务对象（在工作线程里）
    std::shared_ptr<CPipeline> m_pPipeline;             // 打开成功后的流程对象
    std::vector<STFeature> m_vecFeatures;               // 当前的地物列表
    CFeatureTableModel* m_pFeatureModel = NULL;         // 地物列表模型
    CFeatureSortModel* m_pSortModel = NULL;             // 排序、筛选模型
    QFutureWatcher<std::shared_ptr<STWindowQuery>>* m_pWindowWatcher = NULL;     // 时间窗查询
    QFutureWatcher<std::shared_ptr<STFeatureQuery>>* m_pFeatureWatcher = NULL;   // 地物取点
    u4 m_u4WindowGeneration = 0;                        // 时间窗查询的代次（每发一次请求加 1）
    u4 m_u4FeatureGeneration = 0;                       // 地物取点的代次
    u4 m_u4WindowWatcherGeneration = 0;                 // 时间窗查询的监视对象所对应的代次
    u4 m_u4FeatureWatcherGeneration = 0;                // 地物取点的监视对象所对应的代次
    bool m_bEpochSync = false;                          // 输入框与滑条互相同步时为 true（避免循环触发）
    CSceneBuilder* m_pSceneBuilder = NULL;              // 拼 3D 显示内容的对象（打开成功后创建）
    std::shared_ptr<STWindowQuery> m_pWindow;           // 最近一次显示的时间窗查询结果
    std::shared_ptr<STFeatureQuery> m_pFeatureQuery;    // 最近一次显示的地物点
    STFeature m_theSelectedFeature;                     // 选中的地物
    bool m_bHasSelection = false;                       // 是否有选中的地物
    bool m_bBusy = false;                               // 是否正在处理

    // 轨迹面板
    QSpinBox* m_pEpochSpin = NULL;                      // 轨迹点序号
    QSlider* m_pEpochSlider = NULL;                     // 轨迹点滑条
    QSpinBox* m_pWindowNSpin = NULL;                    // 前后各 N 点
    QLabel* m_pGpsLabel = NULL;                         // GPS 时间
    QLabel* m_pBeijingLabel = NULL;                     // 北京时间
    QLabel* m_pPosLabel = NULL;                         // 位置
    QLabel* m_pWindowLabel = NULL;                      // 时间窗
    QTableWidget* m_pCountTable = NULL;                 // 各来源点数

    // 分层面板
    QCheckBox* m_pRoadCheck = NULL;                     // 路面热力图
    QCheckBox* m_pFacadeCheck = NULL;                   // 立面热力图
    QSlider* m_pPointSizeSlider = NULL;                 // 点大小
    QLabel* m_pPointSizeLabel = NULL;                   // 点大小的数值
    QDoubleSpinBox* m_pGapSpin = NULL;                  // 层间错位阈值（cm）
    QDoubleSpinBox* m_pMinAreaSpin = NULL;              // 立面最小面积（m2）
    QComboBox* m_pClassCombo = NULL;                    // 类别筛选
    QTableView* m_pFeatureTable = NULL;                 // 地物列表
    QLabel* m_pFeatureCountLabel = NULL;                // 地物个数
    QTableWidget* m_pDetailTable = NULL;                // 逐来源详情
    QTabWidget* m_pRightTabs = NULL;                    // 右栏标签页（地物列表 / 标定诊断）
    QLabel* m_pDiagSummaryLabel = NULL;                 // 标定诊断阈值说明
    QTableWidget* m_pGroupDiagTable = NULL;             // 按分组诊断汇总表
    QTableWidget* m_pPairDiagTable = NULL;              // 按来源对诊断汇总表
    QTableWidget* m_pSourceDiagTable = NULL;            // 按单来源厚度汇总表
    QPushButton* m_pLocateButton = NULL;                // 「定位」
    QPushButton* m_pLocateMaxCellButton = NULL;         // 「定位最大单元」
    QPushButton* m_pJumpButton = NULL;                  // 「跳转到该来源轨迹点」
    QPushButton* m_pExportButton = NULL;                // 「导出 CSV…」

    // 视图、菜单、状态栏
    QWidget* m_pViewBannerBar = NULL;                   // 3D 视图顶部提示栏（0 点提示 / 正交剖面状态）
    QLabel* m_pViewBannerLabel = NULL;                  // 顶部提示文字
    QPushButton* m_pJumpActiveButton = NULL;            // 「跳至有点历元」
    CPointCloudView* m_pView = NULL;                    // 3D 视图
    QCheckBox* m_pOrthoCheck = NULL;                    // 「正交投影」
    QCheckBox* m_pSliceCheck = NULL;                    // 「剖面裁剪」
    QDoubleSpinBox* m_pSliceThickSpin = NULL;           // 剖面总厚度（m）
    QPushButton* m_pSectionButton = NULL;               // 「剖面侧视」
    QAction* m_pOpenAction = NULL;                      // 「打开工作区…」
    QAction* m_pNewAction = NULL;                       // 「新建工作区…」
    QAction* m_pExportAction = NULL;                    // 「导出 CSV…」
    QProgressBar* m_pProgressBar = NULL;                // 进度条
    QLabel* m_pStageLabel = NULL;                       // 阶段文字
    QPushButton* m_pCancelButton = NULL;                // 取消按钮
    QString m_strIniPath;                               // 当前工作区 ini
};

#endif // MAIN_WINDOW_H
