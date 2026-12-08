cmake_minimum_required(VERSION 3.20)
project(cj_g2_validation LANGUAGES C)

find_package(Python3 REQUIRED COMPONENTS Interpreter)
execute_process(COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/../check_workspace.py"
    RESULT_VARIABLE CJ_WORKSPACE_STATUS OUTPUT_VARIABLE CJ_WORKSPACE_INFO ERROR_VARIABLE CJ_WORKSPACE_ERROR)
if(NOT CJ_WORKSPACE_STATUS EQUAL 0)
    message(FATAL_ERROR "${CJ_WORKSPACE_ERROR}")
endif()

# 生成文件只作为输入；适配层与构建产物均位于独立验证目录。
set(CJ_GENERATED_DIR "${CMAKE_CURRENT_SOURCE_DIR}/wind_code" CACHE PATH "CJ 生成代码目录")
option(CJ_G2_SPLIT "使用分离 output/update 的主步快照接口" ON)
option(CJ_G2_WIND "启用 wind_ned[3] 的动态库验证接口" ON)
if(CJ_G2_WIND AND NOT CJ_G2_SPLIT)
    message(FATAL_ERROR "带风接口要求使用分离 output/update 的主步快照")
endif()
add_library(cj_g2_plant SHARED
    ${CJ_GENERATED_DIR}/G2_CJ_Plant_Export.c
    ${CJ_GENERATED_DIR}/G2_CJ_Plant_Export_data.c
    ${CJ_GENERATED_DIR}/rtGetInf.c
    ${CJ_GENERATED_DIR}/rtGetNaN.c
    ${CJ_GENERATED_DIR}/rt_nonfinite.c
    cj_g2_adapter.c)
target_include_directories(cj_g2_plant PUBLIC ${CJ_GENERATED_DIR})
if(CJ_G2_SPLIT)
    target_compile_definitions(cj_g2_plant PRIVATE CJ_G2_SPLIT_OUTPUTS=1)
endif()
if(CJ_G2_WIND)
    target_compile_definitions(cj_g2_plant PRIVATE CJ_G2_WIND_INPUT=1)
endif()
target_compile_features(cj_g2_plant PRIVATE c_std_11)
target_compile_options(cj_g2_plant PRIVATE -Wall -Wextra -fno-fast-math -ffp-contract=off)
target_link_options(cj_g2_plant PRIVATE -Wl,-z,defs -Wl,-Bsymbolic)
target_link_libraries(cj_g2_plant PRIVATE m)
add_executable(cj_g2_stress cj_g2_stress.c)
target_link_libraries(cj_g2_stress PRIVATE cj_g2_plant)
option(CJ_G2_SANITIZE "启用独立进程的地址和未定义行为检查" OFF)
if(CJ_G2_SANITIZE)
    target_compile_options(cj_g2_plant PRIVATE -fsanitize=address,undefined -fno-omit-frame-pointer)
    target_link_options(cj_g2_plant PRIVATE -fsanitize=address,undefined)
    target_compile_options(cj_g2_stress PRIVATE -fsanitize=address,undefined -fno-omit-frame-pointer)
    target_link_options(cj_g2_stress PRIVATE -fsanitize=address,undefined)
endif()
