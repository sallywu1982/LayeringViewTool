/*
* Copyright (c) 2026, 武汉际上导航科技有限公司
* All rights reserved.
*
* 文件名称：PointCloudView.cpp
* 文件标识：见 PointCloudView.h
* 摘    要：3D 视图的实现。
*
* 当前版本：1.0
* 作    者：wusha
* 完成日期：2026年11月27日
*/

#include "PointCloudView.h"
#include <QMouseEvent>
#include <QWheelEvent>
#include <cmath>
#include <cstddef>
#include <limits>
#include "Logger.h"

CPointCloudView::CPointCloudView(QWidget* pParent)
    : QOpenGLWidget(pParent)
{
    setMinimumSize(320, 240);
}

CPointCloudView::~CPointCloudView()
{
    // 缓冲对象须在上下文有效时销毁
    makeCurrent();
    m_vecBuffers.clear();
    doneCurrent();
}

void CPointCloudView::SetScene(STRenderScene&& theScene)
{
    m_theScene = std::move(theScene);
    m_bSceneDirty = true;
    update();
}

void CPointCloudView::FitView()
{
    // 入口检查：显示范围有效
    if (!m_theScene.m_bHasBounds)
    {
        return;
    }
    const vec3d vec3dCenter = 0.5 * (m_theScene.m_vec3dMin + m_theScene.m_vec3dMax) - m_theScene.m_vec3dOrigin;
    const f8 f8Radius = 0.5 * (m_theScene.m_vec3dMax - m_theScene.m_vec3dMin).norm();
    m_theCamera.m_vec3dTarget = vec3dCenter;
    m_theCamera.m_f8Distance = (std::max<f8>)(1.0, 1.1 * f8Radius / std::sin(0.5 * f8FieldOfViewRad));
    m_bMatrixDirty = true;
    update();
}

void CPointCloudView::SetTopView()
{
    m_theCamera.m_f8Pitch = 0.5 * 3.141592653589793;
    m_bMatrixDirty = true;
    update();
}

void CPointCloudView::SetNormalView(const vec3d& vec3dTarget, const vec3d& vec3dNormal)
{
    // 入口检查：法向不是零向量
    const f8 f8Length = vec3dNormal.norm();
    if (f8Length <= 0.0)
    {
        return;
    }

    // 相机在法向所指的一侧；法向接近水平时上方向取天顶
    const vec3d vec3dNormalUnit = vec3dNormal / f8Length;
    m_theCamera.m_f8Yaw = std::atan2(vec3dNormalUnit.y(), vec3dNormalUnit.x());
    const f8 f8SinPitch = (std::max<f8>)(-1.0, (std::min<f8>)(1.0, vec3dNormalUnit.z()));
    m_theCamera.m_f8Pitch = std::asin(f8SinPitch);
    m_theCamera.m_vec3dTarget = vec3dTarget - m_theScene.m_vec3dOrigin;
    if (m_theCamera.m_f8Distance < 1.0)
    {
        m_theCamera.m_f8Distance = 30.0;
    }
    m_bMatrixDirty = true;
    update();
}

void CPointCloudView::SetCrossSectionView(const vec3d& vec3dTarget, const vec3d& vec3dPlaneNormal,
                                          f8 f8Distance, f8 f8HalfThicknessM)
{
    vec3d vec3dNormalUnit = vec3d(0.0, 0.0, 1.0);
    const f8 f8Norm = vec3dPlaneNormal.norm();
    if (f8Norm > 1.0e-9)
    {
        vec3dNormalUnit = vec3dPlaneNormal / f8Norm;
    }

    // 取参考平面的水平切向作为相机视线反方向：
    //   立面（|nz| < 0.7）：z × n 为沿墙面走向的水平切向，侧视时墙面在屏幕中央呈竖直剖面线；
    //   路面（|nz| ≥ 0.7）：取与法向正交的水平方向，侧视时路面在屏幕中央呈水平剖面线。
    vec3d vec3dEdgeDir = vec3d(0.0, 0.0, 1.0).cross(vec3dNormalUnit);
    if (vec3dEdgeDir.norm() < 0.3)
    {
        vec3dEdgeDir = vec3d(0.0, 1.0, 0.0).cross(vec3dNormalUnit);
        if (vec3dEdgeDir.norm() < 1.0e-6)
        {
            vec3dEdgeDir = vec3d(1.0, 0.0, 0.0);
        }
    }
    vec3dEdgeDir.normalize();

    m_theCamera.m_f8Yaw = std::atan2(vec3dEdgeDir.y(), vec3dEdgeDir.x());
    m_theCamera.m_f8Pitch = 0.0;
    m_theCamera.m_vec3dTarget = vec3dTarget - m_theScene.m_vec3dOrigin;
    if (f8Distance > 0.0)
    {
        m_theCamera.m_f8Distance = (std::max<f8>)(f8MinDistanceM, (std::min<f8>)(f8MaxDistanceM, f8Distance));
    }
    m_bOrtho = true;
    m_bSliceEnabled = true;
    m_vec3dSliceOriginEnh = vec3dTarget;
    m_vec3dSliceNormal = vec3dEdgeDir;
    m_f8SliceHalfWidthM = (std::max<f8>)(0.02, f8HalfThicknessM);
    m_bMatrixDirty = true;
    update();
}

void CPointCloudView::SetOrtho(bool bOrtho)
{
    if (m_bOrtho != bOrtho)
    {
        m_bOrtho = bOrtho;
        m_bMatrixDirty = true;
        update();
    }
}

bool CPointCloudView::IsOrtho() const
{
    return m_bOrtho;
}

void CPointCloudView::SetSliceClip(bool bEnabled, f8 f8HalfThicknessM)
{
    m_f8SliceHalfWidthM = (std::max<f8>)(0.02, f8HalfThicknessM);
    if (bEnabled && !m_bSliceEnabled)
    {
        // 开启瞬间锁定当前注视点与视线方向为剖面基准，之后可微旋相机从不同角度观察该薄片
        m_vec3dSliceOriginEnh = Target();
        const vec3d vec3dRay = EyePosition() - m_theCamera.m_vec3dTarget;
        m_vec3dSliceNormal = (vec3dRay.norm() > 1.0e-9) ? vec3dRay.normalized() : vec3d(1.0, 0.0, 0.0);
    }
    m_bSliceEnabled = bEnabled;
    update();
}

void CPointCloudView::SetSliceHalfThickness(f8 f8HalfThicknessM)
{
    m_f8SliceHalfWidthM = (std::max<f8>)(0.02, f8HalfThicknessM);
    if (m_bSliceEnabled)
    {
        update();
    }
}

void CPointCloudView::SetSliceOrigin(const vec3d& vec3dOriginEnh)
{
    m_vec3dSliceOriginEnh = vec3dOriginEnh;
    if (m_bSliceEnabled)
    {
        update();
    }
}

bool CPointCloudView::IsSliceClipEnabled() const
{
    return m_bSliceEnabled;
}

f8 CPointCloudView::SliceHalfThickness() const
{
    return m_f8SliceHalfWidthM;
}

void CPointCloudView::LookAt(const vec3d& vec3dTarget, f8 f8Distance)
{
    m_theCamera.m_vec3dTarget = vec3dTarget - m_theScene.m_vec3dOrigin;
    if (f8Distance > 0.0)
    {
        m_theCamera.m_f8Distance = (std::max<f8>)(f8MinDistanceM, (std::min<f8>)(f8MaxDistanceM, f8Distance));
    }
    m_bMatrixDirty = true;
    update();
}

bool CPointCloudView::Pick(int i4X, int i4Y, vec3d& vec3dPoint) const
{
    // 入口检查：拾取批次有效
    vec3dPoint = vec3d::Zero();
    const i4 i4Batch = m_theScene.m_i4PickBatch;
    if ((i4Batch < 0) || (i4Batch >= static_cast<i4>(m_theScene.m_vecBatches.size()))
        || (width() <= 0) || (height() <= 0))
    {
        return false;
    }

    // 把各点投到屏幕，找离给定像素最近的一个（并列时取更近的）
    const STRenderBatch& theBatch = m_theScene.m_vecBatches[static_cast<size_t>(i4Batch)];
    const vec3d vec3dSliceRel = m_vec3dSliceOriginEnh - m_theScene.m_vec3dOrigin;
    f8 f8BestSquare = f8PickRadiusPx * f8PickRadiusPx;
    f8 f8BestDepth = (std::numeric_limits<f8>::infinity)();
    vec3d vec3dBest = vec3d::Zero();
    bool bFound = false;
    for (const STRenderVertex& theVertex : theBatch.m_vecVertices)
    {
        const vec3d vec3dPos(theVertex.m_f4X, theVertex.m_f4Y, theVertex.m_f4Z);
        if (m_bSliceEnabled
            && (std::fabs((vec3dPos - vec3dSliceRel).dot(m_vec3dSliceNormal)) > m_f8SliceHalfWidthM))
        {
            continue;
        }
        const Eigen::Vector4d theClip = m_theViewProjection * Eigen::Vector4d(theVertex.m_f4X, theVertex.m_f4Y,
            theVertex.m_f4Z, 1.0);
        if (theClip.w() <= 0.0)
        {
            continue;
        }
        const f8 f8NdcX = theClip.x() / theClip.w();
        const f8 f8NdcY = theClip.y() / theClip.w();
        const f8 f8NdcZ = theClip.z() / theClip.w();
        if (std::fabs(f8NdcZ) > 1.0)
        {
            continue;
        }
        const f8 f8PixelX = (f8NdcX + 1.0) * 0.5 * static_cast<f8>(width());
        const f8 f8PixelY = (1.0 - f8NdcY) * 0.5 * static_cast<f8>(height());
        const f8 f8DeltaX = f8PixelX - static_cast<f8>(i4X);
        const f8 f8DeltaY = f8PixelY - static_cast<f8>(i4Y);
        const f8 f8Square = f8DeltaX * f8DeltaX + f8DeltaY * f8DeltaY;
        if ((f8Square < f8BestSquare) || ((f8Square <= f8BestSquare) && (f8NdcZ < f8BestDepth)))
        {
            f8BestSquare = f8Square;
            f8BestDepth = f8NdcZ;
            vec3dBest = vec3d(theVertex.m_f4X, theVertex.m_f4Y, theVertex.m_f4Z);
            bFound = true;
        }
    }
    vec3dPoint = m_theScene.m_vec3dOrigin + vec3dBest;
    return bFound;
}

vec3d CPointCloudView::Target() const
{
    return m_theScene.m_vec3dOrigin + m_theCamera.m_vec3dTarget;
}

f8 CPointCloudView::Distance() const
{
    return m_theCamera.m_f8Distance;
}

void CPointCloudView::initializeGL()
{
    initializeOpenGLFunctions();
    m_bProgramOk = CreateProgram();
    glClearColor(0.12F, 0.12F, 0.14F, 1.0F);
    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LEQUAL);
    glEnable(0x8642); // GL_PROGRAM_POINT_SIZE：允许顶点着色器设置 gl_PointSize
    m_bMatrixDirty = true;
    m_bSceneDirty = true;
    if (!m_bProgramOk)
    {
        CLogger::Write("3D 视图：着色器程序创建失败，无法显示点云");
    }
}

void CPointCloudView::resizeGL(int i4Width, int i4Height)
{
    glViewport(0, 0, i4Width, i4Height);
    m_bMatrixDirty = true;
}

void CPointCloudView::paintGL()
{
    if (m_bMatrixDirty)
    {
        UpdateMatrices();
    }
    if (m_bSceneDirty)
    {
        UploadScene();
    }
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    if (!m_bProgramOk)
    {
        return;
    }

    // 各批次依次绘制（场景已把半透明的排在后面）
    m_theProgram.bind();
    const Eigen::Matrix4f theFloatMatrix = m_theViewProjection.cast<f4>();
    glUniformMatrix4fv(m_theProgram.uniformLocation("u_viewProjection"), 1, GL_FALSE, theFloatMatrix.data());
    const vec3d vec3dSliceRel = m_vec3dSliceOriginEnh - m_theScene.m_vec3dOrigin;
    glUniform1i(m_theProgram.uniformLocation("u_clipEnabled"), m_bSliceEnabled ? 1 : 0);
    glUniform3f(m_theProgram.uniformLocation("u_clipOrigin"), static_cast<GLfloat>(vec3dSliceRel.x()),
        static_cast<GLfloat>(vec3dSliceRel.y()), static_cast<GLfloat>(vec3dSliceRel.z()));
    glUniform3f(m_theProgram.uniformLocation("u_clipNormal"), static_cast<GLfloat>(m_vec3dSliceNormal.x()),
        static_cast<GLfloat>(m_vec3dSliceNormal.y()), static_cast<GLfloat>(m_vec3dSliceNormal.z()));
    glUniform1f(m_theProgram.uniformLocation("u_clipHalfWidth"), static_cast<GLfloat>(m_f8SliceHalfWidthM));
    for (i4 i = 0; i < static_cast<i4>(m_vecBuffers.size()); ++i)
    {
        if (NULL != m_vecBuffers[static_cast<size_t>(i)])
        {
            DrawBatch(m_theScene.m_vecBatches[static_cast<size_t>(i)], *m_vecBuffers[static_cast<size_t>(i)]);
        }
    }
    m_theProgram.release();
}

void CPointCloudView::mousePressEvent(QMouseEvent* pEvent)
{
    if (Qt::LeftButton == pEvent->button())
    {
        m_bLeftDown = true;
    }
    if (Qt::RightButton == pEvent->button())
    {
        m_bRightDown = true;
    }
    m_theLastPos = pEvent->pos();
    pEvent->accept();
}

void CPointCloudView::mouseMoveEvent(QMouseEvent* pEvent)
{
    const QPoint thePos = pEvent->pos();
    const f8 f8DeltaX = static_cast<f8>(thePos.x() - m_theLastPos.x());
    const f8 f8DeltaY = static_cast<f8>(thePos.y() - m_theLastPos.y());
    if (m_bLeftDown)
    {
        Rotate(f8DeltaX, f8DeltaY);
    }
    if (m_bRightDown)
    {
        Pan(f8DeltaX, f8DeltaY);
    }
    m_theLastPos = thePos;
    pEvent->accept();
}

void CPointCloudView::mouseReleaseEvent(QMouseEvent* pEvent)
{
    if (Qt::LeftButton == pEvent->button())
    {
        m_bLeftDown = false;
    }
    if (Qt::RightButton == pEvent->button())
    {
        m_bRightDown = false;
    }
    pEvent->accept();
}

void CPointCloudView::wheelEvent(QWheelEvent* pEvent)
{
    const QPoint theDelta = pEvent->angleDelta();
    Zoom(static_cast<f8>(theDelta.y()) / 120.0);
    pEvent->accept();
}

void CPointCloudView::mouseDoubleClickEvent(QMouseEvent* pEvent)
{
    if (Qt::LeftButton == pEvent->button())
    {
        vec3d vec3dPoint = vec3d::Zero();
        if (Pick(pEvent->pos().x(), pEvent->pos().y(), vec3dPoint))
        {
            LookAt(vec3dPoint, 0.0);
        }
    }
    pEvent->accept();
}

bool CPointCloudView::CreateProgram()
{
    // GLSL 120：属性 0 为相对场景原点的坐标，属性 1 为颜色；支持 GPU 零拷贝薄片剖面裁剪
    const char* pVertexShader =
        "attribute vec3 a_position;\n"
        "attribute vec4 a_color;\n"
        "uniform mat4 u_viewProjection;\n"
        "uniform float u_pointSize;\n"
        "uniform vec3 u_clipOrigin;\n"
        "uniform vec3 u_clipNormal;\n"
        "varying vec4 v_color;\n"
        "varying float v_clipDist;\n"
        "void main()\n"
        "{\n"
        "    gl_Position = u_viewProjection * vec4(a_position, 1.0);\n"
        "    gl_PointSize = u_pointSize;\n"
        "    v_color = a_color;\n"
        "    v_clipDist = dot(a_position - u_clipOrigin, u_clipNormal);\n"
        "}\n";
    const char* pFragmentShader =
        "#ifdef GL_FRAGMENT_PRECISION_HIGH\n"
        "precision highp float;\n"
        "#else\n"
        "precision mediump float;\n"
        "#endif\n"
        "uniform int u_clipEnabled;\n"
        "uniform float u_clipHalfWidth;\n"
        "varying vec4 v_color;\n"
        "varying float v_clipDist;\n"
        "void main()\n"
        "{\n"
        "    if ((u_clipEnabled != 0) && (abs(v_clipDist) > u_clipHalfWidth))\n"
        "    {\n"
        "        discard;\n"
        "    }\n"
        "    gl_FragColor = v_color;\n"
        "}\n";
    if (!m_theProgram.addShaderFromSourceCode(QOpenGLShader::Vertex, pVertexShader)
        || !m_theProgram.addShaderFromSourceCode(QOpenGLShader::Fragment, pFragmentShader))
    {
        CLogger::Write(std::string("着色器编译失败：") + m_theProgram.log().toUtf8().constData());
        return false;
    }
    m_theProgram.bindAttributeLocation("a_position", 0);
    m_theProgram.bindAttributeLocation("a_color", 1);
    if (!m_theProgram.link())
    {
        CLogger::Write(std::string("着色器连接失败：") + m_theProgram.log().toUtf8().constData());
        return false;
    }
    return true;
}

void CPointCloudView::UploadScene()
{
    m_vecBuffers.clear();
    m_vecBuffers.resize(m_theScene.m_vecBatches.size());
    for (i4 i = 0; i < static_cast<i4>(m_vecBuffers.size()); ++i)
    {
        const STRenderBatch& theBatch = m_theScene.m_vecBatches[static_cast<size_t>(i)];
        if (theBatch.m_vecVertices.empty())
        {
            continue;
        }
        std::unique_ptr<QOpenGLBuffer> pBuffer(new QOpenGLBuffer(QOpenGLBuffer::VertexBuffer));
        if (pBuffer->create() && pBuffer->bind())
        {
            pBuffer->allocate(theBatch.m_vecVertices.data(),
                static_cast<i4>(theBatch.m_vecVertices.size() * sizeof(STRenderVertex)));
            pBuffer->release();
            m_vecBuffers[static_cast<size_t>(i)] = std::move(pBuffer);
        }
    }
    m_bSceneDirty = false;
}

void CPointCloudView::DrawBatch(const STRenderBatch& theBatch, QOpenGLBuffer& theBuffer)
{
    theBuffer.bind();

    // 属性 0：3 个 float 的坐标；属性 1：4 个归一化的 unsigned char 颜色
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(STRenderVertex), NULL);
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 4, GL_UNSIGNED_BYTE, GL_TRUE, sizeof(STRenderVertex),
        reinterpret_cast<const void*>(offsetof(STRenderVertex, m_u1Red)));
    glUniform1f(m_theProgram.uniformLocation("u_pointSize"), static_cast<GLfloat>(theBatch.m_f8PointSize));

    // 半透明批次：颜色混合，且不写深度
    if (theBatch.m_bBlend)
    {
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        glDepthMask(GL_FALSE);
    }
    glDrawArrays(static_cast<GLenum>(theBatch.m_emMode), 0, static_cast<GLsizei>(theBatch.m_vecVertices.size()));
    if (theBatch.m_bBlend)
    {
        glDepthMask(GL_TRUE);
        glDisable(GL_BLEND);
    }
    glDisableVertexAttribArray(0);
    glDisableVertexAttribArray(1);
    theBuffer.release();
}

void CPointCloudView::UpdateMatrices()
{
    const f8 f8Aspect = (height() > 0) ? static_cast<f8>(width()) / static_cast<f8>(height()) : 1.0;
    Eigen::Matrix4d theProjection = Eigen::Matrix4d::Zero();
    if (m_bOrtho)
    {
        // 正交投影：半高与当前距离下的透视视场半高一致，切换时画面尺度无缝衔接
        const f8 f8HalfH = (std::max<f8>)(0.05, m_theCamera.m_f8Distance * std::tan(0.5 * f8FieldOfViewRad));
        const f8 f8HalfW = (std::max<f8>)(0.05, f8HalfH * f8Aspect);
        const f8 f8DepthHalf = (std::max<f8>)(2000.0, 4.0 * m_theCamera.m_f8Distance);
        const f8 f8Near = m_theCamera.m_f8Distance - f8DepthHalf;
        const f8 f8Far = m_theCamera.m_f8Distance + f8DepthHalf;
        theProjection(0, 0) = 1.0 / f8HalfW;
        theProjection(1, 1) = 1.0 / f8HalfH;
        theProjection(2, 2) = -2.0 / (f8Far - f8Near);
        theProjection(2, 3) = -(f8Far + f8Near) / (f8Far - f8Near);
        theProjection(3, 3) = 1.0;
    }
    else
    {
        // 无限远平面的透视投影：近平面 0.05 m，视场角 45°
        const f8 f8Focal = 1.0 / std::tan(0.5 * f8FieldOfViewRad);
        theProjection(0, 0) = f8Focal / f8Aspect;
        theProjection(1, 1) = f8Focal;
        theProjection(2, 2) = -1.0;
        theProjection(2, 3) = -2.0 * f8NearPlaneM;
        theProjection(3, 2) = -1.0;
    }
    m_theViewProjection = theProjection * MakeView();
    m_bMatrixDirty = false;
}

Eigen::Matrix4d CPointCloudView::MakeView() const
{
    const vec3d vec3dEye = EyePosition();

    // 正上方俯视（或接近正上方）时上方向取北，其余取天顶方向
    vec3d vec3dUp(0.0, 0.0, 1.0);
    const vec3d vec3dForward = (m_theCamera.m_vec3dTarget - vec3dEye).normalized();
    if ((std::fabs(m_theCamera.m_f8Pitch) >= 0.5 * 3.141592653589793)
        || (vec3dForward.cross(vec3dUp).norm() < 1.0e-6))
    {
        vec3dUp = vec3d(0.0, 1.0, 0.0);
    }
    const vec3d vec3dRight = vec3dForward.cross(vec3dUp).normalized();
    const vec3d vec3dUp2 = vec3dRight.cross(vec3dForward);

    // 视图空间的三个轴依次为右、上、后
    Eigen::Matrix4d theView = Eigen::Matrix4d::Identity();
    theView.row(0) << vec3dRight.x(), vec3dRight.y(), vec3dRight.z(), -vec3dRight.dot(vec3dEye);
    theView.row(1) << vec3dUp2.x(), vec3dUp2.y(), vec3dUp2.z(), -vec3dUp2.dot(vec3dEye);
    theView.row(2) << -vec3dForward.x(), -vec3dForward.y(), -vec3dForward.z(), vec3dForward.dot(vec3dEye);
    return theView;
}

vec3d CPointCloudView::EyePosition() const
{
    const f8 f8CosPitch = std::cos(m_theCamera.m_f8Pitch);
    return m_theCamera.m_vec3dTarget + m_theCamera.m_f8Distance
        * vec3d(f8CosPitch * std::cos(m_theCamera.m_f8Yaw), f8CosPitch * std::sin(m_theCamera.m_f8Yaw),
            std::sin(m_theCamera.m_f8Pitch));
}

void CPointCloudView::Rotate(f8 f8DeltaX, f8 f8DeltaY)
{
    const f8 f8HalfPi = 0.5 * 3.141592653589793;
    m_theCamera.m_f8Yaw = std::fmod(m_theCamera.m_f8Yaw + f8DeltaX * f8RotateRadPerPixel, 4.0 * f8HalfPi);
    m_theCamera.m_f8Pitch = (std::max<f8>)(-f8HalfPi,
        (std::min<f8>)(f8HalfPi, m_theCamera.m_f8Pitch + f8DeltaY * f8RotateRadPerPixel));
    m_bMatrixDirty = true;
    update();
}

void CPointCloudView::Pan(f8 f8DeltaX, f8 f8DeltaY)
{
    // 每像素对应的视线平面内位移
    const f8 f8Scale = 2.0 * m_theCamera.m_f8Distance * std::tan(0.5 * f8FieldOfViewRad)
        / static_cast<f8>((height() > 0) ? height() : 1);
    const Eigen::Matrix4d theView = MakeView();
    const vec3d vec3dRight = theView.row(0).head(3);
    const vec3d vec3dUp = theView.row(1).head(3);

    // 场景随鼠标移动：注视点反向移动
    m_theCamera.m_vec3dTarget += -f8DeltaX * f8Scale * vec3dRight + f8DeltaY * f8Scale * vec3dUp;
    m_bMatrixDirty = true;
    update();
}

void CPointCloudView::Zoom(f8 f8Steps)
{
    m_theCamera.m_f8Distance = (std::max<f8>)(f8MinDistanceM,
        (std::min<f8>)(f8MaxDistanceM, m_theCamera.m_f8Distance * std::pow(0.9, f8Steps)));
    m_bMatrixDirty = true;
    update();
}
