# 分层可视化工具（LayeringViewTool）
# 用法见 readme.md 与 Docs/分层可视化工具详细设计_2026-11-26.md 第 15 章。
cmake_minimum_required(VERSION 3.16)

project(LayeringViewTool VERSION 1.0.0 LANGUAGES CXX)

# ---------------------------------------------------------------- 基本设置
# C++17；源码 UTF-8；各配置统一 /MD（概要设计 D-9）
# _WINDOWS：Base 头文件在 Windows 上须有此宏才按 dllimport 引用，并避免它自带一份 SYSTEMTIME 定义；
# NOMINMAX、WIN32_LEAN_AND_MEAN 不在命令行定义，由 third_party/PathCodec.h 在包含 <windows.h> 前定义
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(MSVC)
    set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreadedDLL")
    add_compile_options(/utf-8 /W3)
    add_compile_definitions(_WINDOWS)
endif()

# ---------------------------------------------------------------- 第三方库
# 第三方库根目录；可用 -DDEP_ROOT=<目录> 覆盖
set(DEP_ROOT "E:/dependency" CACHE PATH "第三方库根目录")
set(QT5_INSTALL "${DEP_ROOT}/qt/Qt5.14.2/5.14.2/msvc2017_64")
set(Qt5_DIR "${QT5_INSTALL}/lib/cmake/Qt5" CACHE PATH "Qt5 的 CMake 配置目录")
set(Eigen3_DIR "${DEP_ROOT}/Eigen3/share/eigen3/cmake" CACHE PATH "Eigen3 的 CMake 配置目录")
set(BASE_DIR "${DEP_ROOT}/Base" CACHE PATH "Base（GEOSUN 数学库）根目录")

find_package(Qt5 COMPONENTS Core Gui Widgets OpenGL Concurrent REQUIRED)
find_package(Eigen3 REQUIRED NO_MODULE)

# ---------------------------------------------------------------- 源文件
set(PROJECT_SOURCES
    src/main.cpp
    src/Program.cpp
    src/SelfTest.cpp
    src/LayeringError.cpp
    src/Logger.cpp
    src/WorkspaceConfig.cpp
    src/LasTimeIndex.cpp
    src/PosTrajectory.cpp
    src/RansacPlane.cpp
    src/CellAccumulator.cpp
    src/LayeringAnalyzer.cpp
    src/AnalysisCache.cpp
    src/Pipeline.cpp
    src/AnalysisWorker.cpp
    src/RenderTypes.cpp
    src/PointCloudView.cpp
    src/FeatureTableModel.cpp
    src/MainWindow.cpp
    src/NewWorkspaceDialog.cpp
)

set(PROJECT_HEADERS
    src/LayeringTypes.h
    src/LayeringError.h
    src/Logger.h
    src/BinaryIo.h
    src/WorkspaceConfig.h
    src/LasTimeIndex.h
    src/PosTrajectory.h
    src/RansacPlane.h
    src/CellAccumulator.h
    src/AnalysisResult.h
    src/LayeringAnalyzer.h
    src/AnalysisCache.h
    src/Pipeline.h
    src/AnalysisWorker.h
    src/Program.h
    src/SelfTest.h
    src/RenderTypes.h
    src/PointCloudView.h
    src/FeatureTableModel.h
    src/MainWindow.h
    src/NewWorkspaceDialog.h
)

set(CMAKE_AUTOMOC ON)

add_executable(LayeringViewer
    ${PROJECT_SOURCES}
    ${PROJECT_HEADERS}
)

target_include_directories(LayeringViewer PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/src"
    "${CMAKE_CURRENT_SOURCE_DIR}/third_party"
    "${BASE_DIR}/include"
)

target_link_libraries(LayeringViewer PRIVATE
    Qt5::Core
    Qt5::Gui
    Qt5::Widgets
    Qt5::OpenGL
    Qt5::Concurrent
    Eigen3::Eigen
    # Debug 链接调试版 Base，其余配置链接发布版（概要设计 D-9）
    "$<IF:$<CONFIG:Debug>,${BASE_DIR}/lib/BaseD.lib,${BASE_DIR}/lib/Base.lib>"
)

# VS 里 F5 调试时工作目录设为 exe 所在目录
set_target_properties(LayeringViewer PROPERTIES
    VS_DEBUGGER_WORKING_DIRECTORY "$<TARGET_FILE_DIR:LayeringViewer>"
)

# ---------------------------------------------------------------- 运行库部署
# 构建后把运行库拷到 exe 同目录。不用 windeployqt：本机 Qt 5.14.2 的 windeployqt 在 Debug 下
# 找的是 Qt5Coredd.dll，而调试库名为 Qt5Cored.dll。Debug 配置的 Qt 库与插件都带 d 后缀；
# 调试版 Qt 另依赖 VS 自带的调试版 C 运行库（ucrtbased.dll 等），不随本工程部署。
set(QT_SUFFIX "$<IF:$<CONFIG:Debug>,d,>")              # Qt 库与插件的调试后缀
set(QT_OUT_DIR "$<TARGET_FILE_DIR:LayeringViewer>")
add_custom_command(TARGET LayeringViewer POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "${QT5_INSTALL}/bin/Qt5Core${QT_SUFFIX}.dll"
            "${QT5_INSTALL}/bin/Qt5Gui${QT_SUFFIX}.dll"
            "${QT5_INSTALL}/bin/Qt5Widgets${QT_SUFFIX}.dll"
            "${QT5_INSTALL}/bin/Qt5OpenGL${QT_SUFFIX}.dll"
            "${QT5_INSTALL}/bin/opengl32sw.dll"         # 软件实现的 OpenGL（远程桌面、无显卡时的回退）
            "$<IF:$<CONFIG:Debug>,${BASE_DIR}/bin/BaseD.dll,${BASE_DIR}/bin/Base.dll>"
            "${QT_OUT_DIR}"
    COMMAND ${CMAKE_COMMAND} -E make_directory "${QT_OUT_DIR}/platforms" "${QT_OUT_DIR}/styles"
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "${QT5_INSTALL}/plugins/platforms/qwindows${QT_SUFFIX}.dll" "${QT_OUT_DIR}/platforms"
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "${QT5_INSTALL}/plugins/styles/qwindowsvistastyle${QT_SUFFIX}.dll" "${QT_OUT_DIR}/styles"
    # 示例工作区配置：只在 exe 目录没有时才拷贝
    COMMAND ${CMAKE_COMMAND}
            -DCFG_SRC=${CMAKE_CURRENT_SOURCE_DIR}/config/workspace_example.ini
            -DCFG_DST=${QT_OUT_DIR}/workspace_example.ini
            -P ${CMAKE_CURRENT_SOURCE_DIR}/cmake/CopyIfAbsent.cmake
    COMMENT "部署 Qt、Base 运行库与示例配置"
    VERBATIM
)

# Windows 目标上才部署运行库（便于将来移植时查阅）
if(NOT WIN32)
    message(WARNING "本工具的界面与运行库部署只针对 Windows + VS 2022 配置")
endif()
