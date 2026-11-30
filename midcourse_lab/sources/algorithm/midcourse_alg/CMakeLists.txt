# midcourse_alg 中制导算法库：CMake 构建。
#
# 对外集成面（唯一权威契约头在 Aeroarx common 仓库）：
#   common_include/functional/midcourse_types.h  契约数据类型
#   common_include/algorithm/midcourse.h         Pimpl 集成门面
#     （TargetEstimator + MidcoursePlanner，与本库 libmidcourse_alg.so 配对）
#
# 产出:
#   libmidcourse_alg.so   — 算法动态库（无版本后缀/软链接，按"头+库"引用）
#   midcourse_alg_cpp*.so — pybind 扩展（interceptor_sim 仿真调参/诊断用，
#                           不属于对外集成面）
#
# 构建（WSL，与机载一致工具链）:
#   cmake -S . -B build && cmake --build build -j$(nproc)
#
cmake_minimum_required(VERSION 3.16)
project(midcourse_alg LANGUAGES CXX)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

option(MIDCOURSE_BUILD_PYTHON "构建 Python 对拍扩展（仅仿真/开发环境）" ON)
option(MIDCOURSE_WITH_SPDLOG
  "算法库私有链接 spdlog（机载可选后端；默认关闭以保持零三方依赖）" OFF)

# ---- 契约头（Aeroarx common 仓库为唯一权威；可用缓存变量覆盖路径）----
set(MIDCOURSE_COMMON_INCLUDE "" CACHE PATH
    "common 仓库 common_include 根目录（含 algorithm/ 与 geo_types.h）")
if(NOT MIDCOURSE_COMMON_INCLUDE)
  # 兼容当前 anti-uav 单仓布局与历史 WSL 多仓布局。只引用 common 中的
  # 权威契约头，不在本仓库保存副本。
  set(_common_candidates
      "${CMAKE_CURRENT_SOURCE_DIR}/../../common/common_include"
      "${CMAKE_CURRENT_SOURCE_DIR}/../../Aeroarx/projects/anti-uav/common/common_include")
  foreach(_common_candidate IN LISTS _common_candidates)
    if(EXISTS "${_common_candidate}/algorithm/midcourse_alg.h")
      get_filename_component(MIDCOURSE_COMMON_INCLUDE
        "${_common_candidate}" ABSOLUTE)
      break()
    endif()
  endforeach()
endif()
if(NOT EXISTS "${MIDCOURSE_COMMON_INCLUDE}/algorithm/midcourse_alg.h")
  message(FATAL_ERROR
    "未找到公共接口头（algorithm/midcourse_alg.h）："
    "${MIDCOURSE_COMMON_INCLUDE}。"
    "请用 -DMIDCOURSE_COMMON_INCLUDE=<common_include 根目录> 显式指定")
endif()
message(STATUS "common include root: ${MIDCOURSE_COMMON_INCLUDE}")

# ---- 算法动态库 ----
add_library(midcourse_alg SHARED
  src/estimator/imm.cpp
  src/estimator/estimator.cpp
  src/planner/basket.cpp
  src/planner/planner.cpp
  src/planner/attitude.cpp
  src/planner/guidance.cpp
  src/facade/target_estimator.cpp
  src/facade/midcourse_planner.cpp
  src/facade/mc_log.cpp
  src/diag_log.cpp)

target_include_directories(midcourse_alg PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${MIDCOURSE_COMMON_INCLUDE}>)
# 不打版本号：产物即 libmidcourse_alg.so 单文件，无 .so.0 / .so.0.1.0 软链。
set_target_properties(midcourse_alg PROPERTIES
  OUTPUT_NAME midcourse_alg)

if(MIDCOURSE_WITH_SPDLOG)
  find_package(spdlog CONFIG REQUIRED)
  target_link_libraries(midcourse_alg PRIVATE spdlog::spdlog)
  target_compile_definitions(midcourse_alg PRIVATE MIDCOURSE_HAVE_SPDLOG=1)
  message(STATUS "midcourse_alg: spdlog backend enabled")
else()
  message(STATUS
    "midcourse_alg: spdlog backend disabled (use -DMIDCOURSE_WITH_SPDLOG=ON)")
endif()

include(GNUInstallDirs)
install(TARGETS midcourse_alg
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
  RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
# 安装对外集成面所需的公共头（门面自包含，仅依赖 geo_types.h）。
install(FILES
  "${MIDCOURSE_COMMON_INCLUDE}/algorithm/midcourse_alg.h"
  "${MIDCOURSE_COMMON_INCLUDE}/geo_types.h"
  DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})

if(MIDCOURSE_BUILD_PYTHON)
  # pybind 扩展（WSL python3 环境），仅仿真/开发需要。软探测：找不到
  # pybind11（机载板卡原生编译常见）自动跳过并提示，不阻断库构建；
  # 部署/打包请显式 -DMIDCOURSE_BUILD_PYTHON=OFF。
  execute_process(
    COMMAND python3 -m pybind11 --cmakedir
    OUTPUT_VARIABLE PYBIND11_CMAKE_DIR
    OUTPUT_STRIP_TRAILING_WHITESPACE
    ERROR_QUIET)
  find_package(pybind11 CONFIG QUIET HINTS "${PYBIND11_CMAKE_DIR}")
  if(pybind11_FOUND)
    pybind11_add_module(midcourse_alg_cpp bindings/midcourse_alg_cpp.cpp)
    target_link_libraries(midcourse_alg_cpp PRIVATE midcourse_alg)
  else()
    message(STATUS
      "未找到 pybind11，跳过 midcourse_alg_cpp 扩展（仅仿真对拍需要；"
      "机载/部署构建建议显式 -DMIDCOURSE_BUILD_PYTHON=OFF）")
  endif()
endif()

# ---- 门面契约回归测试 ----
include(CTest)
if(BUILD_TESTING)
  # 机载侧 C++ 调用方式冒烟：只含对外契约头，走 估计->制导 完整链路
  add_executable(test_onboard_cpp_smoke test/test_onboard_cpp_smoke.cpp)
  target_link_libraries(test_onboard_cpp_smoke PRIVATE midcourse_alg)
  add_test(NAME onboard_cpp_smoke COMMAND test_onboard_cpp_smoke)

  # 诊断日志契约回归：信封字段 + sink 注入 + 1 Hz 快照产出
  add_executable(test_diag_log test/test_diag_log.cpp)
  target_link_libraries(test_diag_log PRIVATE midcourse_alg)
  add_test(NAME diag_log COMMAND test_diag_log)
endif()
