cmake_minimum_required(VERSION 3.22)
project(cj_g3_probe LANGUAGES CXX)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
execute_process(
  COMMAND "${Python3_EXECUTABLE}" -B "${CMAKE_CURRENT_SOURCE_DIR}/../check_workspace.py"
  RESULT_VARIABLE WORKSPACE_CHECK_RESULT
  OUTPUT_VARIABLE WORKSPACE_CHECK_OUTPUT
  ERROR_VARIABLE WORKSPACE_CHECK_ERROR)
if(NOT WORKSPACE_CHECK_RESULT EQUAL 0)
  message(FATAL_ERROR "工作区分支检查失败：\n${WORKSPACE_CHECK_OUTPUT}${WORKSPACE_CHECK_ERROR}")
endif()
message(STATUS "${WORKSPACE_CHECK_OUTPUT}")
set(CMAKE_CXX_STANDARD 17)
find_package(gz-sim8 REQUIRED)
find_package(gz-plugin2 REQUIRED)
add_library(cj-g3-probe SHARED probe.cc)
target_link_libraries(cj-g3-probe PRIVATE gz-sim8::core gz-plugin2::core)
set_target_properties(cj-g3-probe PROPERTIES LIBRARY_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/lib")
