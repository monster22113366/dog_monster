#ifndef CTRL_QP_H
#define CTRL_QP_H
#include "ctrl_core.h"
enum { CTRL_QP_TICK_ITERATIONS = 240 };
typedef struct {
    unsigned max_iterations;
    uint8_t cold_required;
} CtrlOsqp;
CtrlQpProvider ctrl_osqp_init(CtrlOsqp *, unsigned max_iterations);
int ctrl_osqp_solve(void *, const CtrlQpInput *, const float *, CtrlQpSolveResult *);
int ctrl_qp_check(const CtrlQpInput *, const float *, float *, float *);
#endif
