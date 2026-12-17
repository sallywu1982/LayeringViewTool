/*
* Copyright (c) 2026, 武汉际上导航科技有限公司
* All rights reserved.
*
* 文件名称：FeatureTableModel.h
* 文件标识：见《分层可视化工具详细设计_2026-11-26.md》第 9.4 节
* 摘    要：地物列表的数据模型（QAbstractTableModel）与排序、筛选模型（QSortFilterProxyModel）。
*           列表只显示取到最大错位的那一对来源的采集时刻、北京时间与轨迹点；
*           数值列以数值排序（RoleSortKey）。
*
* 当前版本：1.0
* 作    者：wusha
* 完成日期：2026年11月27日
*/

#ifndef FEATURE_TABLE_MODEL_H
#define FEATURE_TABLE_MODEL_H

#include <QAbstractTableModel>
#include <QSortFilterProxyModel>
#include <QStringList>
#include <vector>
#include "AnalysisResult.h"
#include "PosTrajectory.h"

// 自定义的数据角色
enum ENUM_FEATURE_ROLE
{
    RoleSortKey = Qt::UserRole + 1,         // 排序用的数值（数值列返回 QVariant 里的 double）
};

class CFeatureTableModel : public QAbstractTableModel
{
    Q_OBJECT

public:
    static const i4 i4ColumnCount = 16;     // 列数

    explicit CFeatureTableModel(QObject* pParent = NULL);

    /*
    功能介绍：设置轨迹与 GPS 周（北京时间换算用），须在 SetFeatures 之前
    函数输入参数：pTrajectory - 轨迹（调用方保证它在列表使用期间有效）
                  i4GpsWeek   - GPS 周
    */
    void SetTrajectory(const CPosTrajectory* pTrajectory, i4 i4GpsWeek);

    /*
    功能介绍：设置评估结果（来源标签与来源对分组用），须在 SetFeatures 之前
    函数输入参数：pResult - 评估结果（调用方保证它在列表使用期间有效）
    */
    void SetResult(const STAnalysisResult* pResult);

    /*
    功能介绍：设置当前层间错位阈值（用于标注“片级整体错位未超限、因局部最大单元超限入表”的建筑立面）
    函数输入参数：f8GapM - 层间错位阈值（m）
    */
    void SetGapThreshold(f8 f8GapM);

    /*
    功能介绍：替换地物列表并刷新视图
    函数输入参数：vecFeatures - 地物列表（复制一份保存）
    */
    void SetFeatures(const std::vector<STFeature>& vecFeatures);

    /*
    功能介绍：取某一行的地物
    函数输入参数：i4Row - 行号
    函数返回值：地物的常指针；行号越界时为 NULL
    */
    const STFeature* FeatureOf(i4 i4Row) const;

    /*
    功能介绍：按地物编号找行号
    函数输入参数：i4Id - 地物编号
    函数返回值：行号；找不到返回 -1
    */
    i4 RowOfId(i4 i4Id) const;

    // Qt 的虚函数：模型的行数、列数、单元格内容、表头
    int rowCount(const QModelIndex& theParent = QModelIndex()) const override;
    int columnCount(const QModelIndex& theParent = QModelIndex()) const override;
    QVariant data(const QModelIndex& theIndex, int i4Role = Qt::DisplayRole) const override;
    QVariant headerData(int i4Section, Qt::Orientation emOrientation, int i4Role = Qt::DisplayRole) const override;

private:
    /*
    功能介绍：把一个地物写成一行各列的文字（来源对、分组、采集时刻、北京时间、轨迹点）
    函数输入参数：theFeature - 地物
    函数输出参数：vecText   - 各列文字
    */
    void MakeText(const STFeature& theFeature, QStringList& vecText) const;

    const CPosTrajectory* m_pTrajectory = NULL;      // 轨迹（不拥有）
    const STAnalysisResult* m_pResult = NULL;        // 评估结果（不拥有）
    std::vector<STFeature> m_vecFeatures;            // 地物列表
    std::vector<QStringList> m_vecTexts;             // 各行的各列文字
    QStringList m_vecHeader;                         // 表头
    i4 m_i4GpsWeek = 0;                              // GPS 周
    f8 m_f8GapThresholdM = 0.10;                     // 当前筛选的层间错位阈值（m）
};

// 地物列表的排序与筛选：数值列按数值排序，按类别筛选
class CFeatureSortModel : public QSortFilterProxyModel
{
    Q_OBJECT

public:
    explicit CFeatureSortModel(QObject* pParent = NULL);

    /*
    功能介绍：设置类别筛选并刷新
    函数输入参数：i4Class - 0 全部，1 路面，2 建筑立面
    */
    void SetClassFilter(i4 i4Class);

protected:
    // Qt 的虚函数：排序比较、筛选判定
    bool lessThan(const QModelIndex& theLeft, const QModelIndex& theRight) const override;
    bool filterAcceptsRow(int i4SourceRow, const QModelIndex& theParent) const override;

private:
    i4 m_i4ClassFilter = 0;                          // 类别筛选
};

#endif // FEATURE_TABLE_MODEL_H
