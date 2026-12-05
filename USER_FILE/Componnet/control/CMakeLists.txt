# Shared C11 target. Include this directory with the host or MCU compiler.
set(CTRL_OPT "-O2" CACHE STRING "Local NEXT algorithm and OSQP optimization")
if(NOT CTRL_OPT MATCHES "^-(Og|O2|Os)$")
    message(FATAL_ERROR "CTRL_OPT must be -Og, -O2 or -Os")
endif()
set(OSQP third_party/osqp)
add_library(dog_ctrl_next STATIC
    ctrl_core.c ctrl_math.c ctrl_qp.c ctrl_support.c ctrl_estimate.c ctrl_gait.c ctrl_trial_config.c ctrl_posture.c ctrl_adapt.c
    ../leg/leg_kin.c
    ${OSQP}/trial_workspace.c
    ${OSQP}/src/algebra_libs.c ${OSQP}/src/auxil.c ${OSQP}/src/csc_math.c
    ${OSQP}/src/csc_utils.c ${OSQP}/src/error.c ${OSQP}/src/kkt.c ${OSQP}/src/matrix.c
    ${OSQP}/src/osqp_api.c ${OSQP}/src/qdldl.c ${OSQP}/src/qdldl_interface.c
    ${OSQP}/src/scaling.c ${OSQP}/src/util.c ${OSQP}/src/vector.c)
target_include_directories(dog_ctrl_next PUBLIC . ../leg
    PRIVATE ${OSQP} ${OSQP}/inc/public ${OSQP}/inc/private)
target_compile_features(dog_ctrl_next PUBLIC c_std_11)
target_compile_options(dog_ctrl_next PRIVATE ${CTRL_OPT} -fno-fast-math -fstack-usage
    -ffunction-sections -fdata-sections)
target_link_libraries(dog_ctrl_next PUBLIC m)
