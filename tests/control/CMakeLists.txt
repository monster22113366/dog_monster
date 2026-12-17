cmake_minimum_required(VERSION 3.22)
project(next_host C)
enable_testing()
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
set(ROOT ../..)
add_subdirectory(${ROOT}/USER_FILE/Componnet/control control)
add_executable(next_tests core.c fault_host.c)
target_link_libraries(next_tests PRIVATE dog_ctrl_next)
target_link_options(next_tests PRIVATE -Wl,--wrap=osqp_update_data_vec -Wl,--wrap=osqp_update_data_mat)
add_library(next_replay SHARED fault_host.c)
target_link_libraries(next_replay PRIVATE dog_ctrl_next)
target_link_options(next_replay PRIVATE -Wl,--wrap=osqp_update_data_vec -Wl,--wrap=osqp_update_data_mat
    -Wl,--undefined=ctrl_osqp_solve)
target_include_directories(next_replay PRIVATE ${ROOT}/USER_FILE/Componnet/control/third_party/osqp/inc/public
    ${ROOT}/USER_FILE/Componnet/control/third_party/osqp)
target_include_directories(next_tests PRIVATE ${ROOT}/USER_FILE/Componnet/control/third_party/osqp/inc/public
    ${ROOT}/USER_FILE/Componnet/control/third_party/osqp)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
add_test(NAME core COMMAND next_tests)
add_test(NAME corpus COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/replay.py
    $<TARGET_FILE:next_replay> ${CMAKE_CURRENT_BINARY_DIR}/qp-results.csv)
add_executable(next_app_test app.c
    ${ROOT}/USER_FILE/App/app_legs_next.c
    ${ROOT}/USER_FILE/Componnet/sbus/sbus.c)
target_include_directories(next_app_test PRIVATE ${ROOT}/USER_FILE/App ${ROOT}/USER_FILE/Bsp
    ${ROOT}/USER_FILE/Componnet/sbus ${ROOT}/USER_FILE/Componnet/motor_Communication_Protocol)
target_link_libraries(next_app_test PRIVATE dog_ctrl_next)
add_test(NAME mcu_adapter_interlocks COMMAND next_app_test)
add_executable(next_app_preparation app.c
    ${ROOT}/USER_FILE/App/app_legs_next.c
    ${ROOT}/USER_FILE/Componnet/sbus/sbus.c)
target_include_directories(next_app_preparation PRIVATE ${ROOT}/USER_FILE/App ${ROOT}/USER_FILE/Bsp
    ${ROOT}/USER_FILE/Componnet/sbus ${ROOT}/USER_FILE/Componnet/motor_Communication_Protocol)
target_compile_definitions(next_app_preparation PRIVATE CTRL_TEST_CALIBRATED=1 MWSHS_OBSERVE_IQ=1)
target_link_libraries(next_app_preparation PRIVATE dog_ctrl_next)
add_test(NAME mcu_adapter_preparation COMMAND next_app_preparation)
add_executable(next_history history.c)
target_link_libraries(next_history PRIVATE dog_ctrl_next)
add_executable(next_fixes fixes.c)
target_link_libraries(next_fixes PRIVATE dog_ctrl_next)
add_test(NAME af_startup_estimate_adaptation COMMAND next_fixes)

add_executable(next_recheck recheck.c
    ${ROOT}/USER_FILE/App/app_rc.c
    ${ROOT}/USER_FILE/Componnet/sbus/sbus.c)
target_include_directories(next_recheck PRIVATE ${ROOT}/USER_FILE/App ${ROOT}/USER_FILE/Bsp
    ${ROOT}/USER_FILE/Componnet/sbus ${ROOT}/USER_FILE/Componnet/motor_Communication_Protocol)
target_compile_definitions(next_recheck PRIVATE APP_WHEEL_ENABLE=0)
target_link_libraries(next_recheck PRIVATE dog_ctrl_next)
add_test(NAME af_r1_async_velocity COMMAND next_recheck velocity)
add_test(NAME af_r2_rc_exchange COMMAND next_recheck radio)

add_executable(next_imu_test imu.c
    ${ROOT}/USER_FILE/App/app_imu.c
    ${ROOT}/USER_FILE/Componnet/att/att_est.c)
target_include_directories(next_imu_test PRIVATE ${ROOT}/USER_FILE/App ${ROOT}/USER_FILE/Bsp
    ${ROOT}/USER_FILE/Componnet/att)
target_link_libraries(next_imu_test PRIVATE m)
add_test(NAME imu_sample_timebase COMMAND next_imu_test)

add_executable(next_heading heading.c)
target_link_libraries(next_heading PRIVATE dog_ctrl_next)
add_test(NAME heading_wrench_coordinates COMMAND next_heading)

add_executable(next_gait_review gait_review.c)
target_link_libraries(next_gait_review PRIVATE dog_ctrl_next)
add_test(NAME gate3_capacity_and_loading_witness COMMAND next_gait_review)
