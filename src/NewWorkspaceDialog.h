/*
* Copyright (c) 2026, 武汉际上导航科技有限公司
* All rights reserved.
*
* 文件名称：NewWorkspaceDialog.h
* 文件标识：见 readme.md“新建工作区”
* 摘    要：「新建工作区」对话框：选 POS、逐条添加 LAS 并起标签、设阈值（先显示缺省值，
*           可直接改），保存成工作区 ini（UTF-8 带 BOM）。保存成功后主窗口用它打开工作区。
*
* 当前版本：1.0
* 作    者：wusha
* 完成日期：2026年11月30日
*/

#ifndef NEW_WORKSPACE_DIALOG_H
#define NEW_WORKSPACE_DIALOG_H

#include <QDialog>
#include <QString>

class QComboBox;
class QDoubleSpinBox;
class QLineEdit;
class QSpinBox;
class QTableWidget;

// 「新建工作区」对话框
class CNewWorkspaceDialog : public QDialog
{
    Q_OBJECT

public:
    explicit CNewWorkspaceDialog(QWidget* pParent = NULL);

    /*
    功能介绍：ini 是否已保存成功
    函数返回值：保存成功返回 true
    */
    bool IsSaved() const;

    /*
    功能介绍：取保存成功的 ini 路径
    函数返回值：ini 路径（UTF-16 的 QString）
    */
    QString IniPath() const;

private slots:
    void OnBrowseIni();          // 「浏览…」：选 ini 保存位置
    void OnBrowsePos();          // 「浏览…」：选 POS 文件
    void OnAddLas();             // 「添加 LAS…」：可多选，逐条加入列表并按文件名建议标签
    void OnRemoveLas();          // 「删除选中」：删掉选中的 LAS 行
    void OnSaveClicked();        // 「保存」：校验并写出 ini

private:
    /*
    功能介绍：建界面：ini 路径、POS、缓存目录、LAS 列表（标签 | 路径）、参数区（带缺省值）、按钮
    */
    void BuildUi();

    /*
    功能介绍：按 LAS 文件名建议来源标签：文件主干含 go/back 与数字时建议 L<数字>-go/back，
              否则用文件主干
    函数输入参数：strLasPath - LAS 路径
    函数返回值：建议的标签
    */
    QString SuggestLabel(const QString& strLasPath) const;

    /*
    功能介绍：校验各输入：ini、POS、缓存目录非空且 POS 与各 LAS 存在；标签非空、互不相同、
              条数 1～16；校验失败弹窗提示并返回 false
    函数返回值：全部通过返回 true
    */
    bool CheckInputs();

    /*
    功能介绍：把各输入写成工作区 ini（UTF-8 带 BOM；相对路径按 ini 所在目录解析）
    函数输入参数：strIniPath - ini 保存路径（QString）
    函数返回值：写出成功返回 true；失败弹窗提示
    */
    bool WriteIni(const QString& strIniPath);

    QLineEdit* m_pIniEdit = NULL;            // ini 保存路径
    QLineEdit* m_pPosEdit = NULL;            // POS 文件
    QLineEdit* m_pCacheEdit = NULL;          // 缓存目录（缺省 cache）
    QTableWidget* m_pLasTable = NULL;        // LAS 列表：第 0 列标签（可编辑），第 1 列路径
    QDoubleSpinBox* m_pGapSpin = NULL;       // 层间错位阈值（cm）
    QDoubleSpinBox* m_pTolSpin = NULL;       // RANSAC 内点距离（cm）
    QDoubleSpinBox* m_pAreaSpin = NULL;      // 立面最小面积（m2）
    QComboBox* m_pCellCombo = NULL;          // 单元边长（m）：1、2、4、8
    QComboBox* m_pSamplesCombo = NULL;       // 每格抽样点数：32、64、128
    QSpinBox* m_pWindowSpin = NULL;          // 前后各 N 点
    QDoubleSpinBox* m_pMeridianSpin = NULL;  // 投影中央经线（度）
    QDoubleSpinBox* m_pFalseEastSpin = NULL; // 投影东向加常数（m）
    bool m_bSaved = false;                   // 是否已保存成功
};

#endif // NEW_WORKSPACE_DIALOG_H
