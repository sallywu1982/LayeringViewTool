/*
* Copyright (c) 2026, 武汉际上导航科技有限公司
* All rights reserved.
*
* 文件名称：PointCloudView.h
* 文件标识：见《分层可视化工具详细设计_2026-11-26.md》第 8 章
* 摘    要：3D 视图。继承 QOpenGLWidget 自绘点、线：顶点为“相对场景原点的单精度坐标 + 颜色”，
*           着色器用 GLSL 120。相机为轨迹球式（注视点 + 方位角、俯仰角、距离），
*           左键拖动旋转、右键拖动平移、滚轮缩放、双击把注视点移到点到的位置。
*
* 当前版本：1.0
* 作    者：wusha
* 完成日期：2026年11月27日
*/

#ifndef POINT_CLOUD_VIEW_H
#define POINT_CLOUD_VIEW_H

#include <memory>
#include <vector>
#include <QOpenGLBuffer>
#include <QOpenGLFunctions>
#include <QOpenGLShaderProgram>
#include <QOpenGLWidget>
#include <QPoint>
#include "LayeringTypes.h"
#include "RenderTypes.h"

class QMouseEvent;
class QWheelEvent;

class CPointCloudView : public QOpenGLWidget, protected QOpenGLFunctions
{
    Q_OBJECT

private:
    // 轨迹球式相机
    struct STCamera
    {
        vec3d m_vec3dTarget = vec3d::Zero();      // 注视点（相对场景原点）
        f8 m_f8Yaw = 0.785398163397448;           // 方位角（rad）：相机在注视点的哪个水平方向
        f8 m_f8Pitch = 0.6;                       // 俯仰角（rad）：π/2 为正上方俯视
        f8 m_f8Distance = 40.0;                   // 相机到注视点的距离（m）
    };

public:
    explicit CPointCloudView(QWidget* pParent = NULL);
    ~CPointCloudView();

    /*
    功能介绍：替换显示内容（主线程调用，下一次绘制时生效）
    函数输入参数：theScene - 一帧的显示内容（右值，内容被移走）
    */
    void SetScene(STRenderScene&& theScene);

    /*
    功能介绍：适配视图：相机对准显示范围的中心，距离取能看全范围的最小值
    */
    void FitView();

    /*
    功能介绍：俯视：相机从正上方看当前注视点，上方向为北
    */
    void SetTopView();

    /*
    功能介绍：正对平面：相机沿平面的法向看平面上的指定点
    函数输入参数：vec3dTarget - 注视点（ENH 坐标）
                  vec3dNormal - 平面法向（指向相机一侧）
    */
    void SetNormalView(const vec3d& vec3dTarget, const vec3d& vec3dNormal);

    /*
    功能介绍：剖面侧视：相机沿参考平面的水平切向侧视指定点（使路面呈水平线、立面呈竖直线），
              并自动开启正交投影与沿视线方向的薄片剖面裁剪
    函数输入参数：vec3dTarget        - 注视点（ENH 坐标）
                  vec3dPlaneNormal   - 参考平面法向
                  f8Distance         - 相机距离（m）；不大于 0 时保持当前距离
                  f8HalfThicknessM   - 剖面薄片半厚度（m）
    */
    void SetCrossSectionView(const vec3d& vec3dTarget, const vec3d& vec3dPlaneNormal,
                             f8 f8Distance, f8 f8HalfThicknessM);

    /*
    功能介绍：切换正交投影与透视投影（两种模式下注视点处的视野尺度一致）
    函数输入参数：bOrtho - true 正交投影，false 透视投影
    */
    void SetOrtho(bool bOrtho);

    /*
    功能介绍：当前是否为正交投影
    函数返回值：正交投影返回 true
    */
    bool IsOrtho() const;

    /*
    功能介绍：开启或关闭薄片剖面裁剪（开启时以当前注视点为基准面中心、当前视线方向为法向截取薄片）
    函数输入参数：bEnabled         - 是否开启
                  f8HalfThicknessM - 薄片半厚度（m，保留到基准面距离 ≤ 半厚度的图元）
    */
    void SetSliceClip(bool bEnabled, f8 f8HalfThicknessM);

    /*
    功能介绍：只更新薄片剖面裁剪的半厚度（不改变已锁定的剖面基准点与法向）
    函数输入参数：f8HalfThicknessM - 薄片半厚度（m）
    */
    void SetSliceHalfThickness(f8 f8HalfThicknessM);

    /*
    功能介绍：移动薄片剖面的基准中心（ENH 坐标），法向保持不变
    函数输入参数：vec3dOriginEnh - 新的剖面中心（ENH 坐标）
    */
    void SetSliceOrigin(const vec3d& vec3dOriginEnh);

    /*
    功能介绍：当前是否开启了薄片剖面裁剪
    函数返回值：开启返回 true
    */
    bool IsSliceClipEnabled() const;

    /*
    功能介绍：取薄片剖面半厚度（m）
    */
    f8 SliceHalfThickness() const;

    /*
    功能介绍：把注视点移到指定位置，朝向不变
    函数输入参数：vec3dTarget - 注视点（ENH 坐标）
                  f8Distance  - 相机到注视点的距离（m）；不大于 0 时保持当前距离
    */
    void LookAt(const vec3d& vec3dTarget, f8 f8Distance);

    /*
    功能介绍：拾取：在拾取批次（时间窗内的点）里找离屏幕坐标最近的点
    函数输入参数：i4X、i4Y - 控件内的像素坐标
    函数输出参数：vec3dPoint - 拾取到的点（ENH 坐标）
    函数返回值：6 像素范围内有点返回 true
    */
    bool Pick(int i4X, int i4Y, vec3d& vec3dPoint) const;

    /*
    功能介绍：取当前注视点
    函数返回值：注视点（ENH 坐标）
    */
    vec3d Target() const;

    /*
    功能介绍：取相机到注视点的距离
    函数返回值：距离（m）
    */
    f8 Distance() const;

protected:
    /*
    功能介绍：Qt 的虚函数：OpenGL 环境初始化（编译着色器、设置深度测试）
    */
    void initializeGL() override;

    /*
    功能介绍：Qt 的虚函数：控件尺寸变化（更新视口与投影）
    函数输入参数：i4Width、i4Height - 控件的宽、高（像素）
    */
    void resizeGL(int i4Width, int i4Height) override;

    /*
    功能介绍：Qt 的虚函数：绘制一帧
    */
    void paintGL() override;

    /*
    功能介绍：Qt 的虚函数：鼠标按下（记录按键与位置）
    函数输入参数：pEvent - 事件
    */
    void mousePressEvent(QMouseEvent* pEvent) override;

    /*
    功能介绍：Qt 的虚函数：鼠标拖动（左键旋转、右键平移）
    函数输入参数：pEvent - 事件
    */
    void mouseMoveEvent(QMouseEvent* pEvent) override;

    /*
    功能介绍：Qt 的虚函数：鼠标松开
    函数输入参数：pEvent - 事件
    */
    void mouseReleaseEvent(QMouseEvent* pEvent) override;

    /*
    功能介绍：Qt 的虚函数：滚轮（缩放，注视点不动）
    函数输入参数：pEvent - 事件
    */
    void wheelEvent(QWheelEvent* pEvent) override;

    /*
    功能介绍：Qt 的虚函数：双击（把注视点移到点到的位置）
    函数输入参数：pEvent - 事件
    */
    void mouseDoubleClickEvent(QMouseEvent* pEvent) override;

private:
    /*
    功能介绍：编译、连接着色器（属性 0 为坐标，属性 1 为颜色）
    函数返回值：成功返回 true
    */
    bool CreateProgram();

    /*
    功能介绍：把场景各批次的顶点写入缓冲对象（须在 OpenGL 上下文有效时调用）
    */
    void UploadScene();

    /*
    功能介绍：绘制一个批次
    函数输入参数：theBatch  - 批次
                  theBuffer - 已写入顶点的缓冲对象
    */
    void DrawBatch(const STRenderBatch& theBatch, QOpenGLBuffer& theBuffer);

    /*
    功能介绍：求视图投影矩阵（透视投影为无限远平面，近平面 0.05 m，视场角 45°）
    */
    void UpdateMatrices();

    /*
    功能介绍：求视图矩阵（正上方俯视时上方向取北，其余取天顶方向）
    函数返回值：视图矩阵
    */
    Eigen::Matrix4d MakeView() const;

    /*
    功能介绍：求相机位置（相对场景原点）
    函数返回值：相机位置
    */
    vec3d EyePosition() const;

    /*
    功能介绍：绕注视点旋转（方位角、俯仰角随拖动量变化）
    函数输入参数：f8DeltaX、f8DeltaY - 鼠标横向、纵向位移（像素，向下为正）
    */
    void Rotate(f8 f8DeltaX, f8 f8DeltaY);

    /*
    功能介绍：在视线平面内平移注视点
    函数输入参数：f8DeltaX、f8DeltaY - 鼠标横向、纵向位移（像素，向下为正）
    */
    void Pan(f8 f8DeltaX, f8 f8DeltaY);

    /*
    功能介绍：缩放：距离按 0.9 的滚轮格数次方变化，限制在 0.5 m～20 km
    函数输入参数：f8Steps - 滚轮格数（向上为正）
    */
    void Zoom(f8 f8Steps);

    QOpenGLShaderProgram m_theProgram;                 // 着色器程序
    std::vector<std::unique_ptr<QOpenGLBuffer>> m_vecBuffers;   // 各批次的顶点缓冲
    STRenderScene m_theScene;                          // 当前场景
    STCamera m_theCamera;                              // 相机
    Eigen::Matrix4d m_theViewProjection = Eigen::Matrix4d::Identity();   // 视图投影矩阵
    bool m_bProgramOk = false;                         // 着色器程序是否可用
    bool m_bMatrixDirty = true;                        // 视图投影矩阵是否需要重算
    bool m_bSceneDirty = false;                        // 顶点是否需要重新上传
    bool m_bLeftDown = false;                          // 左键是否按下
    bool m_bRightDown = false;                         // 右键是否按下
    QPoint m_theLastPos;                               // 上次鼠标位置
    bool m_bOrtho = false;                             // 是否使用正交投影
    bool m_bSliceEnabled = false;                      // 是否开启薄片剖面裁剪
    vec3d m_vec3dSliceOriginEnh = vec3d::Zero();       // 剖面中心（世界 ENH 坐标）
    vec3d m_vec3dSliceNormal = vec3d(1.0, 0.0, 0.0);   // 剖面单位法向
    f8 m_f8SliceHalfWidthM = 0.20;                     // 剖面半厚度（m，缺省总厚 0.40 m）

    static constexpr f8 f8FieldOfViewRad = 0.785398163397448;   // 视场角 45°
    static constexpr f8 f8NearPlaneM = 0.05;                     // 近平面（m）
    static constexpr f8 f8MinDistanceM = 0.5;                    // 相机距离下限（m）
    static constexpr f8 f8MaxDistanceM = 20000.0;                // 相机距离上限（m）
    static constexpr f8 f8RotateRadPerPixel = 0.006;             // 拖动旋转的灵敏度（rad/像素）
    static constexpr f8 f8PickRadiusPx = 6.0;                    // 拾取半径（像素）
};

#endif // POINT_CLOUD_VIEW_H
