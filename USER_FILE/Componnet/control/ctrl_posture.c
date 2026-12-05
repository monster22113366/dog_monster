#include "ctrl_internal.h"
#include <string.h>

float ctrl_smooth(float x) {
    x=ctrl_clamp(x,0,1);
    return x*x*x*(10+x*(-15+6*x));
}

int ctrl_posture_begin(CtrlState *s,const CtrlFrameWorkspace *f,uint64_t now,float height,int lower) {
    const CtrlConfig *p=s->params;
    float duration=(lower ? p->passive_lower_us : p->rise_min_us)*1e-6f;
    for (unsigned l=0;l<4;++l) {
        const leg_geom_t geometry=ctrl_geometry(p,l);
        float target[2]={0,height},q[2];
        for (unsigned j=0;j<2;++j) q[j]=p->fold_q_rad[2*l+j];
        if (!lower && leg_ik(&geometry,target,&q[0],&q[1])) return 0;
        for (unsigned j=0;j<2;++j) {
            unsigned k=2*l+j;
            float from=f->joint.q_rad[k],v=f->joint.dq_rad_s[k];
            if (from<p->q_lim_lo_rad[k] || from>p->q_lim_hi_rad[k] ||
                q[j]<p->q_lim_lo_rad[k] || q[j]>p->q_lim_hi_rad[k] ||
                fabsf(v)>.25f*p->dq_max_rad_s[k]) return 0;
            s->posture_from[k]=from;
            s->posture_to[k]=q[j];
            s->posture_dq[k]=v;
            duration=fmaxf(duration,2.0f*fabsf(from-q[j])/p->dq_max_rad_s[k]);
        }
    }
    if (!isfinite(duration) || duration>5) return 0;
    /* Bernstein control points certify that the measured initial slope
     * neither exits the configured box nor disturbs the folded measurement. */
    for (unsigned k=0;k<8;++k) {
        float control=s->posture_from[k]+s->posture_dq[k]*duration/5;
        if (control<p->q_lim_lo_rad[k] || control>p->q_lim_hi_rad[k]) return 0;
    }
    s->posture_since_us=now;
    s->posture_duration_us=(uint32_t)ceilf(duration*1e6f);
    s->stage=lower ? CTRL_STAGE_LOWER : CTRL_STAGE_RISE;
    return 1;
}

int ctrl_posture_ref(const CtrlState *s,const CtrlTickInput *in,CtrlFrameWorkspace *f) {
    const CtrlConfig *p=s->params;
    float seconds=s->posture_duration_us*1e-6f;
    float u=ctrl_clamp((float)(in->time.entry_us-s->posture_since_us)/s->posture_duration_us,0,1);
    float v=1-u, smooth=ctrl_smooth(u), slope=30*u*u*v*v/seconds;
    for (unsigned k=0;k<8;++k) {
        float diff=s->posture_to[k]-s->posture_from[k], initial=s->posture_dq[k];
        float q=s->posture_from[k]+smooth*diff+seconds*initial*u*v*v*v*v;
        float dq=slope*diff+initial*v*v*v*(1-5*u);
        if (!isfinite(q) || !isfinite(dq) || fabsf(dq)>p->dq_max_rad_s[k] ||
            q<p->q_lim_lo_rad[k] || q>p->q_lim_hi_rad[k]) return 0;
        f->swing_q[k/2].q_ref_rad[k%2]=q;
        f->swing_q[k/2].dq_ref_rad_s[k%2]=dq;
        f->swing_q[k/2].admitted=f->swing_q[k/2].q_valid=f->swing_q[k/2].dq_valid=1;
        f->posture_tau[k]=p->swing_kp_nm_per_rad[k]*(q-f->joint.q_rad[k])+
                         p->swing_kd_nm_s_per_rad[k]*(dq-f->joint.dq_rad_s[k]);
        if (!isfinite(f->posture_tau[k])) return 0;
        f->posture_tau[k]=ctrl_clamp(f->posture_tau[k],in->effort_q.tau_lo_q_nm[k],in->effort_q.tau_hi_q_nm[k]);
    }
    f->posture_active=1;
    return 1;
}
