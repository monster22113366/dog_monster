#include "ctrl_internal.h"

static const float lower_crouch_end=.38f;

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
        if (lower) {
            const int forward=p->leg_x_sign[l]>0;
            q[0]=forward ? p->lower_rest_q_rad[0] : -p->lower_rest_q_rad[1];
            q[1]=forward ? p->lower_rest_q_rad[1] : -p->lower_rest_q_rad[0];
        }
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
            if (lower) {
                const float middle=p->leg_x_sign[l]>0 ? p->lower_transfer_q_rad[j] : -p->lower_transfer_q_rad[1-j];
                if (middle<p->q_lim_lo_rad[k] || middle>p->q_lim_hi_rad[k]) return 0;
            } else duration=fmaxf(duration,2.0f*fabsf(from-q[j])/p->dq_max_rad_s[k]);
        }
    }
    if (!isfinite(duration) || duration>(lower ? 7 : 5)) return 0;
    /* Bernstein control points certify that the measured initial slope
     * neither exits the configured box nor disturbs the folded measurement. */
    for (unsigned k=0;k<8;++k) {
        float control=s->posture_from[k]+s->posture_dq[k]*duration*(lower ? lower_crouch_end : 1)/5;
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
    const int lowering=s->stage==CTRL_STAGE_LOWER;
    const float kp_posture=lowering ? p->lower_kp_nm_per_rad : p->rise_kp_nm_per_rad;
    const float kd_posture=lowering ? p->lower_kd_nm_s_per_rad : p->rise_kd_nm_s_per_rad;
    const float vertical=.25f*p->mass_kg*p->gravity_m_s2;
    /* After the VMC height ramp, move through foot-to-link support.
     * Hold the seated posture briefly before withdrawing torque. */
    const float fade=lowering ? 1-ctrl_smooth((u-.91f)/.09f) : 1;
    const float pitch_load=lowering ? ctrl_clamp(95*in->imu.baseline_roll_pitch_rad[1]+
                                     23*in->imu.gyro_b_rad_s.v[1],-23,23) : 0;
    const float split=lower_crouch_end;
    const int first=lowering && u<split;
    const float segment_s=seconds*(lowering ? (first ? split : .92f-split) : 1);
    const float leg_u=lowering ? (first ? u/split : ctrl_clamp((u-split)/(.92f-split),0,1)) : u;
    const float v=1-leg_u, smooth=ctrl_smooth(leg_u), slope=30*leg_u*leg_u*v*v/segment_s;
    for (unsigned k=0;k<8;++k) {
        const unsigned leg=k/2, axis=k%2;
        const int direction=p->leg_x_sign[leg], link_axis=direction>0 ? 0 : 1;
        const float mid=direction>0 ? p->lower_transfer_q_rad[axis] : -p->lower_transfer_q_rad[1-axis];
        const float from=lowering && !first ? mid : s->posture_from[k];
        const float to=first ? mid : s->posture_to[k];
        const float diff=to-from,initial=lowering && !first ? 0 : s->posture_dq[k];
        float q=from+smooth*diff+segment_s*initial*leg_u*v*v*v*v;
        float dq=slope*diff+initial*v*v*v*(1-5*leg_u);
        if (lowering && !first && axis==link_axis) {
            /* Schedule link-supported descent in vertical distance.
             * For a link of length L, dz/dq=-L sin(q). */
            const float travel=cosf(from)-cosf(to);
            const float split_height=.42f;
            const int approach=leg_u<.47f;
            const float span=approach ? .47f : .46f;
            const float z_u=ctrl_clamp((leg_u-(approach ? 0 : .54f))/span,0,1);
            const float share=approach ? split_height : 1-split_height;
            const float progress=(approach ? 0 : split_height)+share*ctrl_smooth(z_u);
            const float rate=share*30*z_u*z_u*(1-z_u)*(1-z_u)/(span*segment_s);
            q=direction*acosf(ctrl_clamp(cosf(from)-travel*progress,-1,1));
            dq=fabsf(q)>1e-4f ? travel*rate/sinf(q) : 0;
        }
        if (lowering) {
            const float pitch=in->imu.baseline_roll_pitch_rad[1];
            const float rate=in->imu.gyro_b_rad_s.v[1];
            if (first) {
                /* With the pad carrying load, both columns of the foot
                 * Jacobian contribute to the pitch correction. */
                const float (*J)[2]=f->foot[leg].j_l_m_per_rad;
                const float leverage=J[1][axis];
                const float height_change=p->hip_b_m[leg][0]*(.95f*pitch+.17f*rate);
                const float trim=height_change*leverage/(J[1][0]*J[1][0]+J[1][1]*J[1][1]+.012f);
                q+=ctrl_smooth(leg_u/.24f)*(1-ctrl_smooth((leg_u-.72f)/.28f))*
                   ctrl_clamp(trim,-.23f,.23f);
            } else if (axis==link_axis) {
                const float trim=ctrl_clamp(-2.05f*pitch-.15f*rate,-.24f,.24f);
                q+=direction*fade*ctrl_smooth(leg_u/.12f)*(leg<2 ? trim : -trim);
            }
        }
        if (!isfinite(q) || !isfinite(dq) || fabsf(dq)>p->dq_max_rad_s[k] ||
            q<p->q_lim_lo_rad[k] || q>p->q_lim_hi_rad[k]) return 0;
        f->swing_q[k/2].q_ref_rad[k%2]=q;
        f->swing_q[k/2].dq_ref_rad_s[k%2]=dq;
        f->swing_q[k/2].admitted=f->swing_q[k/2].q_valid=f->swing_q[k/2].dq_valid=1;
        const float kp=kp_posture>0 ? kp_posture : p->swing_kp_nm_per_rad[k];
        const float kd=kp_posture>0 ? kd_posture : p->swing_kd_nm_s_per_rad[k];
        f->posture_tau[k]=kp*(q-f->joint.q_rad[k])+kd*(dq-f->joint.dq_rad_s[k]);
        /* Translate the nominal ground reaction into commanded joint torque.
         * TRANSFER tapers this posture contribution as the QP takes over. */
        if (kp_posture>0 && f->foot[leg].r_w_valid) {
            const float (*jac)[2]=f->foot[leg].j_l_m_per_rad;
            const float forward=p->leg_x_sign[leg]*f->body.r_wb[2][0];
            const float up=f->body.r_wb[2][2];
            float force=vertical, tangent=0;
            float arm=up*jac[1][axis]-forward*jac[0][axis];
            if (lowering) {
                const float hip=f->joint.q_rad[2*leg+link_axis], length=p->link_l1_m[leg];
                const float depth=length*(up*cosf(hip)-forward*sinf(hip))+.008f;
                const float pad=up*f->foot[leg].p_l_xz_m[1]-forward*f->foot[leg].p_l_xz_m[0]+.025f;
                const float knee=ctrl_smooth((depth-pad+.004f)/.020f);
                const float knee_arm=axis!=link_axis ? 0 : -length*(up*sinf(hip)+forward*cosf(hip));
                arm+=(knee_arm-arm)*knee;
                force+=leg<2 ? pitch_load : -pitch_load;
                if (!first) {
                    const float pitch=in->imu.baseline_roll_pitch_rad[1];
                    const float spin=in->imu.gyro_b_rad_s.v[1];
                    const float dx=p->leg_x_sign[leg]*length*cosf(hip);
                    const float pad_v=p->leg_x_sign[leg]*f->foot[leg].v_l_xz_m_s[0];
                    const float vx=-(1-knee)*pad_v-knee*dx*f->joint.dq_rad_s[2*leg+link_axis]+spin*depth;
                    const float low=ctrl_smooth((depth-.045f)/.06f);
                    const float target=(.018f+fmaxf(0,-pitch)*.16f)*low;
                    const float fx=ctrl_clamp(90*(target-vx),-9,12);
                    const float arm_x=(1-knee)*p->leg_x_sign[leg]*jac[0][axis]+
                                      (axis!=link_axis ? 0 : knee*dx);
                    tangent=-fx*arm_x;
                }
                if (!first && axis==link_axis) {
                    const float knee_speed=knee_arm*f->joint.dq_rad_s[k];
                    const float reference_speed=-(length*sinf(q))*dq;
                    force+=knee*ctrl_clamp(700*(reference_speed-knee_speed),-20,35);
                }
            }
            f->posture_tau[k]+=force*arm+tangent;
        }
    }
    for (unsigned k=0;k<8;++k) {
        f->posture_tau[k]*=fade;
        if (!isfinite(f->posture_tau[k])) return 0;
        f->posture_tau[k]=ctrl_clamp(f->posture_tau[k],in->effort_q.tau_lo_q_nm[k],in->effort_q.tau_hi_q_nm[k]);
    }
    if (lowering) for (unsigned l=0;l<4;++l) {
        const float *ref=f->swing_q[l].q_ref_rad;
        const float spread=ref[1]-ref[0];
        if (spread<=0 || spread>=3.14159265f) return 0;
    }
    f->posture_active=1;
    return 1;
}

int ctrl_posture_rest_reached(const CtrlState *s,const CtrlFrameWorkspace *f) {
    for (unsigned k=0;k<8;++k)
        if (fabsf(f->joint.q_rad[k]-s->posture_to[k])>.23f ||
            fabsf(f->joint.dq_rad_s[k])>.55f) return 0;
    return ctrl_dot3(f->body.omega_w_rad_s,f->body.omega_w_rad_s)<=.04f;
}
