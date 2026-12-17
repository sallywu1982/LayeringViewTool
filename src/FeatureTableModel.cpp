/*
* Copyright (c) 2026, 武汉际上导航科技有限公司
* All rights reserved.
*
* 文件名称：FeatureTableModel.cpp
* 文件标识：见 FeatureTableModel.h
* 摘    要：地物列表模型的实现。
*
* 当前版本：1.0
* 作    者：wusha
* 完成日期：2026年11月27日
*/

#include "FeatureTableModel.h"
#include "LayeringAnalyzer.h"
#include "Pipeline.h"

CFeatureTableModel::CFeatureTableModel(QObject* pParent)
    : QAbstractTableModel(pParent)
{
    m_vecHeader << "编号" << "类别" << "层间错位(cm)" << "带符号错位(cm)" << "最大单元错位(cm)" << "最大厚度(cm)"
        << "来源对" << "分组" << "面积(m²)" << "单元数" << "E(m)" << "N(m)" << "H(m)" << "采集时刻"
        << "北京时间" << "轨迹点";
}

void CFeatureTableModel::SetTrajectory(const CPosTrajectory* pTrajectory, i4 i4GpsWeek)
{
    m_pTrajectory = pTrajectory;
    m_i4GpsWeek = i4GpsWeek;
}

void CFeatureTableModel::SetResult(const STAnalysisResult* pResult)
{
    m_pResult = pResult;
}

void CFeatureTableModel::SetGapThreshold(f8 f8GapM)
{
    m_f8GapThresholdM = f8GapM;
}

void CFeatureTableModel::SetFeatures(const std::vector<STFeature>& vecFeatures)
{
    beginResetModel();
    m_vecFeatures = vecFeatures;
    m_vecTexts.clear();
    m_vecTexts.reserve(m_vecFeatures.size());
    for (const STFeature& theFeature : m_vecFeatures)
    {
        QStringList vecText;
        MakeText(theFeature, vecText);
        m_vecTexts.push_back(vecText);
    }
    endResetModel();
}

const STFeature* CFeatureTableModel::FeatureOf(i4 i4Row) const
{
    if ((i4Row < 0) || (i4Row >= static_cast<i4>(m_vecFeatures.size())))
    {
        return NULL;
    }
    return &m_vecFeatures[static_cast<size_t>(i4Row)];
}

i4 CFeatureTableModel::RowOfId(i4 i4Id) const
{
    for (i4 i = 0; i < static_cast<i4>(m_vecFeatures.size()); ++i)
    {
        if (i4Id == m_vecFeatures[static_cast<size_t>(i)].m_i4Id)
        {
            return i;
        }
    }
    return -1;
}

int CFeatureTableModel::rowCount(const QModelIndex& theParent) const
{
    return theParent.isValid() ? 0 : static_cast<int>(m_vecFeatures.size());
}

int CFeatureTableModel::columnCount(const QModelIndex& theParent) const
{
    return theParent.isValid() ? 0 : i4ColumnCount;
}

QVariant CFeatureTableModel::data(const QModelIndex& theIndex, int i4Role) const
{
    // 入口检查：索引在范围内
    if (!theIndex.isValid() || (theIndex.row() < 0) || (theIndex.row() >= static_cast<int>(m_vecFeatures.size()))
        || (theIndex.column() < 0) || (theIndex.column() >= i4ColumnCount))
    {
        return QVariant();
    }
    const size_t u4Row = static_cast<size_t>(theIndex.row());
    const STFeature& theFeature = m_vecFeatures[u4Row];
    const i4 i4Column = theIndex.column();

    // 排序用的数值
    if (RoleSortKey == i4Role)
    {
        switch (i4Column)
        {
        case 0:
            return theFeature.m_i4Id;
        case 2:
            return theFeature.m_theGap.m_f8Gap;
        case 3:
            return theFeature.m_theGap.m_f8Signed;
        case 4:
            return theFeature.m_f8MaxCellGap;
        case 5:
            return theFeature.m_f8MaxThick;
        case 8:
            return theFeature.m_f8Area;
        case 9:
            return theFeature.m_i4CellCount;
        case 10:
            return theFeature.m_vec3dCenter.x();
        case 11:
            return theFeature.m_vec3dCenter.y();
        case 12:
            return theFeature.m_vec3dCenter.z();
        case 13:
            for (const STFeatureSource& theSource : theFeature.m_vecSources)
            {
                if (static_cast<i4>(theSource.m_u1Source) == theFeature.m_theGap.m_i4SourceA)
                {
                    return theSource.m_f8TMed;
                }
            }
            return m_vecTexts[u4Row][13];
        case 14:
            return m_vecTexts[u4Row][14];
        case 15:
            for (const STFeatureSource& theSource : theFeature.m_vecSources)
            {
                if (static_cast<i4>(theSource.m_u1Source) == theFeature.m_theGap.m_i4SourceA)
                {
                    return theSource.m_i4EpochIndex;
                }
            }
            return m_vecTexts[u4Row][15];
        default:
            return m_vecTexts[u4Row][i4Column];
        }
    }

    // 显示文字、对齐、提示
    if (Qt::DisplayRole == i4Role)
    {
        return m_vecTexts[u4Row][i4Column];
    }
    if (Qt::TextAlignmentRole == i4Role)
    {
        return (i4Column <= 1) ? QVariant(Qt::AlignLeft | Qt::AlignVCenter) : QVariant(Qt::AlignRight | Qt::AlignVCenter);
    }
    if (Qt::ToolTipRole == i4Role)
    {
        QStringList vecTip;
        if (ClassRoad == theFeature.m_emClass)
        {
            vecTip << QString::fromUtf8("【路面簇】层间错位取簇内最大单元错位（%1 cm）")
                .arg(QString::fromStdString(STTextOp::Number(theFeature.m_theGap.m_f8Gap * 100.0, 2)));
        }
        else
        {
            const bool bLocalOnly = (theFeature.m_theGap.m_f8Gap + 1.0e-6 < m_f8GapThresholdM)
                && (theFeature.m_f8MaxCellGap >= m_f8GapThresholdM);
            if (bLocalOnly)
            {
                vecTip << QString::fromUtf8("【局部单元超限入表】立面片统一平面重算错位 %1 cm（低于当前阈值），"
                    "因局部最大单元错位 %2 cm 达标而入表；可点击「定位最大单元」或「剖面侧视」核查")
                    .arg(QString::fromStdString(STTextOp::Number(theFeature.m_theGap.m_f8Gap * 100.0, 2)))
                    .arg(QString::fromStdString(STTextOp::Number(theFeature.m_f8MaxCellGap * 100.0, 2)));
            }
            else
            {
                vecTip << QString::fromUtf8("【建筑立面】片级统一平面重算错位 %1 cm，片内最大单格错位 %2 cm")
                    .arg(QString::fromStdString(STTextOp::Number(theFeature.m_theGap.m_f8Gap * 100.0, 2)))
                    .arg(QString::fromStdString(STTextOp::Number(theFeature.m_f8MaxCellGap * 100.0, 2)));
            }
        }
        for (const STFeatureSource& theSource : theFeature.m_vecSources)
        {
            vecTip << QString::fromStdString(theSource.m_strLabel) + QString::fromUtf8("：点带位置 ")
                + QString::fromStdString(STTextOp::Number(theSource.m_f8BandPos * 100.0, 2)) + QString::fromUtf8(" cm，厚度 ")
                + QString::fromStdString(STTextOp::Number(theSource.m_f8Thick * 100.0, 2)) + QString::fromUtf8(" cm，内点 ")
                + QString::number(theSource.m_i4InlierCount) + "/" + QString::number(theSource.m_i4SampleCount);
        }
        if (theFeature.m_i4NearFaceCount > 0)
        {
            vecTip << QString::fromUtf8("有 %1 处贴近单元边界，这些位置测到的错位可能偏小").arg(theFeature.m_i4NearFaceCount);
        }
        return vecTip.join("\n");
    }
    return QVariant();
}

QVariant CFeatureTableModel::headerData(int i4Section, Qt::Orientation emOrientation, int i4Role) const
{
    if ((Qt::Horizontal == emOrientation) && (i4Section >= 0) && (i4Section < i4ColumnCount))
    {
        if (Qt::DisplayRole == i4Role)
        {
            return m_vecHeader[i4Section];
        }
        if (Qt::ToolTipRole == i4Role)
        {
            switch (i4Section)
            {
            case 1:
                return QString::fromUtf8("路面或建筑立面；标注“建筑立面(局部)”表示片整体错位未超限，因局部单元超限入表");
            case 2:
                return QString::fromUtf8("主排序指标：路面簇取成员单元最大错位，建筑立面取统一片平面上重算的片级错位");
            case 3:
                return QString::fromUtf8("取到最大错位那对来源的带符号差（来源B − 来源A；路面法向向上，立面法向指向传感器侧）");
            case 4:
                return QString::fromUtf8("该地物所有成员单元中的最大单格层间错位（用于发现大墙面上的局部鼓包/畸变）");
            case 5:
                return QString::fromUtf8("各来源点带厚度（P90 − P10）的最大值：单源厚带常提示时间同步/运动畸变，薄带分离常提示外参偏角");
            default:
                break;
            }
        }
    }
    return QVariant();
}

void CFeatureTableModel::MakeText(const STFeature& theFeature, QStringList& vecText) const
{
    // 来源对与分组：先判定有效来源对，再填编号、类别、层间错位、带符号错位、最大单元错位、最大厚度
    const STFeatureSource* arrPair[2] = {NULL, NULL};
    const i4 arrSource[2] = {theFeature.m_theGap.m_i4SourceA, theFeature.m_theGap.m_i4SourceB};
    bool bHasPair = (NULL != m_pResult);
    for (i4 i = 0; i < 2; ++i)
    {
        bHasPair = bHasPair && (arrSource[i] >= 0) && (arrSource[i] < static_cast<i4>(m_pResult->m_vecSources.size()));
        for (const STFeatureSource& theSource : theFeature.m_vecSources)
        {
            if (static_cast<i4>(theSource.m_u1Source) == arrSource[i])
            {
                arrPair[i] = &theSource;
            }
        }
    }

    const bool bFacadeLocalOnly = (ClassFacade == theFeature.m_emClass)
        && (theFeature.m_theGap.m_f8Gap + 1.0e-6 < m_f8GapThresholdM)
        && (theFeature.m_f8MaxCellGap >= m_f8GapThresholdM);
    const QString strClassText = (ClassRoad == theFeature.m_emClass)
        ? QString::fromUtf8("路面")
        : (bFacadeLocalOnly ? QString::fromUtf8("建筑立面(局部)") : QString::fromUtf8("建筑立面"));

    vecText.clear();
    vecText << QString::number(theFeature.m_i4Id)
        << strClassText
        << QString::fromStdString(STTextOp::Number(theFeature.m_theGap.m_f8Gap * 100.0, 2))
        << (bHasPair ? QString::fromStdString(CPipeline::SignedNumber(theFeature.m_theGap.m_f8Signed * 100.0, 2))
            : QString())
        << QString::fromStdString(STTextOp::Number(theFeature.m_f8MaxCellGap * 100.0, 2))
        << QString::fromStdString(STTextOp::Number(theFeature.m_f8MaxThick * 100.0, 2));

    if (bHasPair)
    {
        const STSourceConfig& theSourceA = m_pResult->m_vecSources[static_cast<size_t>(arrSource[0])];
        const STSourceConfig& theSourceB = m_pResult->m_vecSources[static_cast<size_t>(arrSource[1])];
        vecText << QString::fromStdString(theSourceA.m_strLabel + " / " + theSourceB.m_strLabel)
            << QString::fromStdString(CLayeringAnalyzer::PairGroupText(CLayeringAnalyzer::PairGroup(theSourceA, theSourceB)));
    }
    else
    {
        vecText << QString() << QString();
    }

    // 面积、单元数、代表位置
    vecText << QString::fromStdString(STTextOp::Number(theFeature.m_f8Area, 1))
        << QString::number(theFeature.m_i4CellCount)
        << QString::fromStdString(STTextOp::Number(theFeature.m_vec3dCenter.x(), 1))
        << QString::fromStdString(STTextOp::Number(theFeature.m_vec3dCenter.y(), 1))
        << QString::fromStdString(STTextOp::Number(theFeature.m_vec3dCenter.z(), 1));

    // 采集时刻、北京时间（MM-DD HH:MM:SS）、轨迹点：同一对来源各自的中位时刻
    QStringList vecTime;
    QStringList vecBeijing;
    QStringList vecEpoch;
    for (i4 i = 0; i < 2; ++i)
    {
        const STFeatureSource* pSource = arrPair[i];
        if (NULL == pSource)
        {
            vecTime << QString();
            vecBeijing << QString();
            vecEpoch << QString();
            continue;
        }
        std::string strBeijing;
        if (NULL != m_pTrajectory)
        {
            m_pTrajectory->ToBeijing(m_i4GpsWeek, pSource->m_f8TMed, strBeijing);
        }
        vecTime << QString::fromStdString(STTextOp::Number(pSource->m_f8TMed, 3));
        vecBeijing << QString::fromStdString((strBeijing.size() >= 19) ? strBeijing.substr(5, 14) : std::string());
        vecEpoch << ((pSource->m_i4EpochIndex >= 0) ? QString::number(pSource->m_i4EpochIndex) : QString::fromUtf8("超出范围"));
    }
    vecText << vecTime.join(" / ") << vecBeijing.join(" / ") << vecEpoch.join(" / ");
}

CFeatureSortModel::CFeatureSortModel(QObject* pParent)
    : QSortFilterProxyModel(pParent)
{
    setDynamicSortFilter(true);
    setSortRole(RoleSortKey);
}

void CFeatureSortModel::SetClassFilter(i4 i4Class)
{
    m_i4ClassFilter = i4Class;
    invalidateFilter();
}

bool CFeatureSortModel::lessThan(const QModelIndex& theLeft, const QModelIndex& theRight) const
{
    // 数值列按数值比较；并列时编号小者在前
    const QVariant theLeftKey = sourceModel()->data(theLeft, RoleSortKey);
    const QVariant theRightKey = sourceModel()->data(theRight, RoleSortKey);
    if (theLeftKey.isValid() && theRightKey.isValid() && (QVariant::Double == theLeftKey.type())
        && (QVariant::Double == theRightKey.type()))
    {
        if (!qFuzzyCompare(theLeftKey.toDouble(), theRightKey.toDouble()))
        {
            return theLeftKey.toDouble() < theRightKey.toDouble();
        }
    }
    return QSortFilterProxyModel::lessThan(theLeft, theRight);
}

bool CFeatureSortModel::filterAcceptsRow(int i4SourceRow, const QModelIndex& theParent) const
{
    if (0 == m_i4ClassFilter)
    {
        return true;
    }
    const CFeatureTableModel* pModel = qobject_cast<const CFeatureTableModel*>(sourceModel());
    if (NULL == pModel)
    {
        return true;
    }
    const STFeature* pFeature = pModel->FeatureOf(i4SourceRow);
    return (NULL != pFeature) && (pFeature->m_emClass == static_cast<ENUM_CELL_CLASS>(m_i4ClassFilter));
}
