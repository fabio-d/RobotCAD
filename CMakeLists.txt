cmake_minimum_required(VERSION 3.24)
project(RobotCAD VERSION 0.1.0 LANGUAGES CXX)

# RobotCAD is licensed under the GNU GPL, version 3 (see LICENSE).

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTORCC ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()

find_package(Qt6 6.5 REQUIRED COMPONENTS Core Gui Widgets Qml HttpServer Concurrent OpenGL OpenGLWidgets Test)
find_package(OpenCASCADE REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(BISON 3.8 REQUIRED)
find_package(FLEX 2.6 REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(LIB3MF REQUIRED IMPORTED_TARGET lib3mf)   # [PLAN-5] 3MF export
pkg_check_modules(LIBZIP REQUIRED IMPORTED_TARGET libzip)   # [PLAN-5] reading a template 3MF's settings

# ---------------------------------------------------------------------------
# Expression language: flex + bison (C++ skeleton)
# ---------------------------------------------------------------------------
set(GEN_DIR ${CMAKE_CURRENT_BINARY_DIR}/generated)
file(MAKE_DIRECTORY ${GEN_DIR}/expr)
bison_target(ExprParser src/expr/Parser.yy ${GEN_DIR}/expr/Parser.cpp
             DEFINES_FILE ${GEN_DIR}/expr/Parser.hpp
             COMPILE_FLAGS "-Wall -Wno-other")
flex_target(ExprLexer src/expr/Lexer.l ${GEN_DIR}/expr/Lexer.cpp)
add_flex_bison_dependency(ExprLexer ExprParser)

# ---------------------------------------------------------------------------
# Engine: everything that is not the GUI. Tests link against it.
# ---------------------------------------------------------------------------
file(GLOB ENGINE_SOURCES CONFIGURE_DEPENDS
  src/core/*.cpp src/core/*.h
  src/io/*.cpp src/io/*.h
  src/slicer/*.cpp src/slicer/*.h
  src/expr/*.cpp src/expr/*.h
  src/solver/*.cpp src/solver/*.h
  src/eval/*.cpp src/eval/*.h
  src/geom/*.cpp src/geom/*.h
  src/script/*.cpp src/script/*.h
  src/api/*.cpp src/api/*.h
  src/render/*.cpp src/render/*.h
  src/mcp/*.cpp src/mcp/*.h)

# Thin static archives (GNU ar): the libraries only point at the object files already in the build
# instead of copying them (the engine's would be ~370 MB of debug info, written again on every change).
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
  set(CMAKE_CXX_ARCHIVE_CREATE "<CMAKE_AR> qcT <TARGET> <LINK_FLAGS> <OBJECTS>")
  set(CMAKE_CXX_ARCHIVE_APPEND "<CMAKE_AR> qT <TARGET> <LINK_FLAGS> <OBJECTS>")
endif()

add_library(robotcad_engine STATIC
  ${ENGINE_SOURCES}
  ${BISON_ExprParser_OUTPUTS}
  ${FLEX_ExprLexer_OUTPUTS}
  src/docs/docs.qrc
  src/export/webgl/webgl.qrc
  src/icons/icons.qrc)
target_include_directories(robotcad_engine PUBLIC src ${GEN_DIR})
target_include_directories(robotcad_engine SYSTEM PUBLIC ${OpenCASCADE_INCLUDE_DIR})
target_link_libraries(robotcad_engine PUBLIC
  Qt6::Core Qt6::Gui Qt6::OpenGL Qt6::Qml Qt6::HttpServer Qt6::Concurrent
  Eigen3::Eigen PkgConfig::LIB3MF PkgConfig::LIBZIP
  TKernel TKMath TKG2d TKG3d TKGeomBase TKBRep TKGeomAlgo TKTopAlgo TKPrim TKBO TKMesh TKShHealing TKFillet TKOffset)
target_compile_options(robotcad_engine PRIVATE -Wall -Wextra -Wno-unused-parameter -Wno-missing-field-initializers)
set_source_files_properties(${FLEX_ExprLexer_OUTPUTS} PROPERTIES COMPILE_OPTIONS "-Wno-sign-compare;-Wno-unused-function")

# Tests render 3D views with OpenGL, which needs an X display (no window is shown).
if(DEFINED ENV{DISPLAY} AND NOT "$ENV{DISPLAY}" STREQUAL "")
  set(ROBOTCAD_TEST_DISPLAY "$ENV{DISPLAY}" CACHE STRING "X display used by the tests for OpenGL")
else()
  set(ROBOTCAD_TEST_DISPLAY ":0" CACHE STRING "X display used by the tests for OpenGL")
endif()

# ---------------------------------------------------------------------------
# [API-3] The build fails if any registered function lacks a description or
# an example. api_lint walks the registry and returns non-zero on a gap.
# ---------------------------------------------------------------------------
add_executable(api_lint tools/api_lint.cpp)
target_link_libraries(api_lint PRIVATE robotcad_engine)
add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/api_lint.stamp
  COMMAND api_lint
  COMMAND ${CMAKE_COMMAND} -E touch ${CMAKE_CURRENT_BINARY_DIR}/api_lint.stamp
  DEPENDS api_lint
  COMMENT "Checking that every API function has a description and an example")
add_custom_target(api_lint_check ALL DEPENDS ${CMAKE_CURRENT_BINARY_DIR}/api_lint.stamp)

# ---------------------------------------------------------------------------
# The GUI application. The MCP server lives inside it ([MCP-1]).
# ---------------------------------------------------------------------------
# The window's code is a library too, so that tests can drive the views (tests/ui).
file(GLOB APP_SOURCES CONFIGURE_DEPENDS src/app/*.cpp src/app/*.h)
list(FILTER APP_SOURCES EXCLUDE REGEX "/main\\.cpp$")
add_library(robotcad_ui STATIC ${APP_SOURCES})
target_link_libraries(robotcad_ui PUBLIC robotcad_engine Qt6::Widgets Qt6::OpenGL Qt6::OpenGLWidgets)
target_compile_options(robotcad_ui PRIVATE -Wall -Wextra -Wno-unused-parameter -Wno-missing-field-initializers)
add_executable(robotcad src/app/main.cpp)
target_link_libraries(robotcad PRIVATE robotcad_ui)
# robotcad_compare: are two versions of a design the same in results (bodies, anchors, mechanism)?
add_executable(robotcad_compare tools/compare_designs.cpp)
target_link_libraries(robotcad_compare PRIVATE robotcad_engine)
add_dependencies(robotcad api_lint_check)

# ---------------------------------------------------------------------------
# Tests
# ---------------------------------------------------------------------------
enable_testing()
file(GLOB TEST_SOURCES CONFIGURE_DEPENDS tests/*/*.cpp)
foreach(src ${TEST_SOURCES})
  get_filename_component(name ${src} NAME_WE)
  add_executable(${name} ${src})
  target_link_libraries(${name} PRIVATE robotcad_engine Qt6::Test)
  if(src MATCHES "/tests/ui/")
    target_link_libraries(${name} PRIVATE robotcad_ui)
  endif()
  target_compile_definitions(${name} PRIVATE ROBOTCAD_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
  add_test(NAME ${name} COMMAND ${name})
  # Offscreen windows, but a real display for OpenGL (render_view draws with it).
  # Every build-cache hit is checked against a fresh build [BLD-C4].
  set_tests_properties(${name} PROPERTIES ENVIRONMENT "QT_QPA_PLATFORM=offscreen;DISPLAY=${ROBOTCAD_TEST_DISPLAY};ROBOTCAD_BUILD_CACHE=verify;ROBOTCAD_ANALYSIS_CACHE=verify;ROBOTCAD_POSE_CACHE=verify")
endforeach()
