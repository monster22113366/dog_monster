#ifndef CTRL_MATH_H
#define CTRL_MATH_H
#include "ctrl_core.h"
#include "leg_kin.h"
#include <math.h>

static inline float ctrl_clamp(float x, float lo, float hi) {
    return fminf(hi, fmaxf(lo, x));
}
static inline float ctrl_dot3(const float a[3], const float b[3]) {
    return a[0]*b[0] + a[1]*b[1] + a[2]*b[2];
}
static inline void ctrl_cross(const float a[3], const float b[3], float r[3]) {
    r[0]=a[1]*b[2]-a[2]*b[1]; r[1]=a[2]*b[0]-a[0]*b[2]; r[2]=a[0]*b[1]-a[1]*b[0];
}
static inline void ctrl_rotate(const float R[3][3], const float x[3], float y[3]) {
    for (unsigned i=0; i<3; ++i) y[i]=ctrl_dot3(R[i],x);
}
static inline int ctrl_finite(const float *x, unsigned n) {
    for (unsigned i=0; i<n; ++i) if (!isfinite(x[i])) return 0;
    return 1;
}
int ctrl_age(const CtrlObs *, ctrl_time_us_t now, uint32_t maximum);
int ctrl_config_valid(const CtrlConfig *);
leg_geom_t ctrl_geometry(const CtrlConfig *, unsigned leg);
int ctrl_joints(const CtrlConfig *, const CtrlTickInput *, CtrlFrameWorkspace *);
int ctrl_swing(const CtrlConfig *, unsigned leg, float dt, const CtrlJointState *,
               const CtrlSwingRef *, CtrlSwingJointRef *, float tau[2]);
#endif
