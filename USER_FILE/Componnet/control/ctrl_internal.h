#ifndef CTRL_INTERNAL_H
#define CTRL_INTERNAL_H
#include "ctrl_math.h"

float ctrl_smooth(float x);
int ctrl_posture_begin(CtrlState *,const CtrlFrameWorkspace *,uint64_t,float,int);
int ctrl_posture_ref(const CtrlState *,const CtrlTickInput *,CtrlFrameWorkspace *);
int ctrl_posture_rest_reached(const CtrlState *,const CtrlFrameWorkspace *);
int ctrl_estimate(CtrlState *, const CtrlTickInput *, CtrlFrameWorkspace *, float dt);
int ctrl_allocate(const CtrlState *, const CtrlTickInput *, const CtrlTaskCommand *, CtrlFrameWorkspace *, float dt);
int ctrl_support_capacity(const CtrlState *, const CtrlTickInput *, const CtrlTaskCommand *, const CtrlFrameWorkspace *, uint8_t mask);
void ctrl_adapt(CtrlState *,const CtrlTickInput *,const CtrlFrameWorkspace *,uint8_t);
int ctrl_gait(CtrlState *, const CtrlTickInput *, const CtrlTaskCommand *, CtrlFrameWorkspace *, float dt);
int ctrl_wrench_ok(const CtrlConfig *, const CtrlSupportOutput *, float reserve);
#endif
