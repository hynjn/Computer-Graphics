cmake_minimum_required(VERSION 3.20)

project(VirtualCabinReview LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTORCC ON)

if (MSVC)
  add_compile_options(/utf-8 /bigobj)
endif()

find_package(Qt6 REQUIRED COMPONENTS Widgets OpenGL OpenGLWidgets)
find_package(VTK REQUIRED COMPONENTS
    CommonCore
    CommonDataModel
    CommonTransforms
    FiltersCore
    FiltersSources
    GUISupportQt
    InteractionStyle
    RenderingCore
    RenderingOpenGL2
)

add_executable(VirtualCabinReview WIN32
    src/main.cpp
    src/Math3.h
    src/Geom.h          src/Geom.cpp
    src/CabinScene.h    src/Scene.cpp
    src/Sedan.cpp
    src/Avatar.cpp
    src/Ergo.cpp
    src/Vision.cpp
    src/Assembly.cpp
    src/CabinView.h     src/CabinView.cpp
    src/MainWindow.h    src/MainWindow.cpp
    res/resources.qrc   # 인체 모델(GLB) · 스타일시트를 실행 파일에 내장
)

target_link_libraries(VirtualCabinReview PRIVATE
    Qt6::Widgets
    Qt6::OpenGL
    Qt6::OpenGLWidgets
    ${VTK_LIBRARIES}
)

vtk_module_autoinit(
    TARGETS VirtualCabinReview
    MODULES ${VTK_LIBRARIES}
)
