#include "ctrl_math.h"
#include <float.h>

_Static_assert(sizeof(float)==4 && FLT_RADIX==2 && FLT_MANT_DIG==24, "binary32 required");

int ctrl_age(const CtrlObs *s, ctrl_time_us_t now, uint32_t maximum) {
    const unsigned required=CTRL_OBS_VALID|CTRL_OBS_LOCAL_OBS_TIME_VALID|CTRL_OBS_EPOCH_MATCH;
    return (s->flags & required)==required && now>=s->obs_us && now-s->obs_us<=maximum;
}

leg_geom_t ctrl_geometry(const CtrlConfig *p, unsigned leg) {
    return (leg_geom_t){p->link_l1_m[leg],p->link_l2_m[leg],
                        p->leg_length_min_m[leg],p->leg_length_max_m[leg]};
}

int ctrl_config_valid(const CtrlConfig *p) {
    if (!p || !(p->mass_kg>0 && p->gravity_m_s2>0 && p->nominal_dt_s>0 &&
                p->qp_force_penalty>0 && p->qp_delta_penalty>=0 && p->dls_lambda_m_per_rad>0) ||
        !isfinite(p->mass_kg) || !isfinite(p->gravity_m_s2) ||
        !ctrl_finite(p->com_from_b_m,3) || !ctrl_finite(p->kp_lin_n_per_m,3) ||
        !ctrl_finite(p->kd_lin_n_s_per_m,3) || !ctrl_finite(p->kp_rot_nm_per_rad,3) ||
        !ctrl_finite(p->kd_rot_nm_s_per_rad,3)) return 0;
    const float posture_gains[]={p->rise_kp_nm_per_rad,p->rise_kd_nm_s_per_rad,
        p->lower_kp_nm_per_rad,p->lower_kd_nm_s_per_rad,
        p->stand_center_kp_n_per_m,p->stand_height_kp_n_per_m,p->stand_height_kd_n_s_per_m,
        p->stand_roll_kp_nm_per_rad,p->stand_roll_kd_nm_s_per_rad};
    for (unsigned j=0;j<sizeof posture_gains/sizeof posture_gains[0];++j)
        if (!isfinite(posture_gains[j]) || posture_gains[j]<0) return 0;
    const float rest_spread=p->lower_rest_q_rad[1]-p->lower_rest_q_rad[0];
    const float transfer_spread=p->lower_transfer_q_rad[1]-p->lower_transfer_q_rad[0];
    if (!(p->lower_height_ramp_us && p->lower_height_m>0 && p->lower_height_m<=p->rise_height_max_m &&
          transfer_spread>0 && transfer_spread<3.14159265f && ctrl_finite(p->lower_transfer_q_rad,2) &&
          rest_spread>0 && rest_spread<3.14159265f && ctrl_finite(p->lower_rest_q_rad,2))) return 0;
    const CtrlGaitConfig *g=&p->gait;
    const CtrlContactConfig *c=&p->contact;
    if (!(isfinite(p->nominal_dt_s) && p->nominal_dt_s<=.01f &&
          isfinite(p->qp_force_penalty) && isfinite(p->qp_delta_penalty) &&
          isfinite(p->dls_lambda_m_per_rad) &&
          isfinite(g->cadence_hi_hz) && g->cadence_hi_hz>=g->cadence_lo_hz &&
          g->cadence_lo_hz>0 && g->duty_lo01>.5f && g->duty_hi01>=g->duty_lo01 && g->duty_hi01<1 &&
          isfinite(g->speed_max_m_s) && g->speed_max_m_s>0 &&
          isfinite(g->speed_slew_m_s2) && g->speed_slew_m_s2>0 &&
          isfinite(g->step_max_m) && g->step_max_m>=0 &&
          isfinite(g->swing_height_hi_m) && g->swing_height_hi_m>=g->swing_height_lo_m &&
          g->swing_height_lo_m>=0 && isfinite(g->search_drop_max_m) && g->search_drop_max_m>=0 &&
          !(g->adapt_mask&~CTRL_ADAPT_ALL) &&
          (g->fixed_cadence_hz>0 && g->fixed_duty01>.5f &&
            (1-g->fixed_duty01)/g->fixed_cadence_hz>=.16f &&
            g->fixed_lift_m>0 && g->flight_drop_m>0 && isfinite(g->transfer_shear_n) && g->transfer_shear_n>0 &&
            g->swing_kp_nm_per_rad>0 && g->swing_kd_nm_s_per_rad>=0 &&
            g->trot_forward_max_m_s>0 && g->trot_forward_max_m_s<=g->speed_max_m_s &&
            g->trot_reverse_max_m_s>0 && g->trot_reverse_max_m_s<=g->speed_max_m_s &&
            g->trot_yaw_max_rad_s>0 && g->adapt_speed_scale_m_s>0 &&
            isfinite(g->adapt_speed_scale_m_s) && g->trot_low_speed_feed_n>=0 &&
            isfinite(g->trot_low_speed_feed_n) && isfinite(g->trot_support_relief_n) &&
            g->trot_support_relief_n>=0 && g->trot_support_relief_n<=.20f*p->mass_kg*p->gravity_m_s2 &&
            g->trot_forward_kd_n_s_per_m>0 && g->trot_center_kp_n_per_m>=0 &&
            g->trot_pitch_kp_nm_per_rad>0 && g->trot_pitch_kd_nm_s_per_rad>0 &&
            g->trot_yaw_kd_nm_s_per_rad>0 && g->stride_time_s>0 &&
            isfinite(g->placement_bias_m) && g->placement_feedback_s>=0 && g->retreat_placement_limit_m>=0 &&
            g->retreat_placement_limit_m<=g->step_max_m) &&
          g->unload_us && g->load_us && g->search_max_us && p->max_tick_gap_us &&
          isfinite(p->support_fz_error_n) && p->support_fz_error_n>0 &&
          isfinite(p->support_roll_pitch_error_nm) && p->support_roll_pitch_error_nm>0 &&
          p->fallback_us<=p->degrade_exit_us && p->passive_lower_us && p->prepare_us &&
          p->rise_min_us && p->transfer_us && p->load_wait_us &&
          p->rise_height_min_m>0 && isfinite(p->rise_height_max_m) &&
          p->rise_height_min_m<=p->rise_height_max_m &&
          c->iq_pair_skew_us && c->iq_pair_gap_us &&
          isfinite(c->iq_kt_nm_a) && c->iq_kt_nm_a>=0 && isfinite(c->proxy_damping_m_rad) &&
          c->proxy_damping_m_rad>0 && c->proxy_max_dq_rad_s>0 &&
          c->proxy_normal_fraction>=0 && c->proxy_normal_fraction<=1 &&
          isfinite(c->near_ground_m) && c->near_ground_m>0 &&
          isfinite(c->load_min_n) && c->load_min_n>0 &&
          isfinite(c->slip_gate_m_s) && c->slip_gate_m_s>0 &&
          c->touch_on_conf>0 && c->touch_on_conf<=1 && c->evidence_max_us)) return 0;
    for (unsigned i=0;i<6;++i)
        if (!(isfinite(p->wrench_scale[i]) && p->wrench_scale[i]>0 &&
              isfinite(p->wrench_weight_diag[i]) && p->wrench_weight_diag[i]>=0)) return 0;
    for (unsigned i=0;i<4;++i)
        if (!(ctrl_finite(p->hip_b_m[i],3) && p->link_l1_m[i]>0 &&
              p->link_l2_m[i]>0 && p->leg_length_min_m[i]>0 &&
              p->leg_length_min_m[i]>=fabsf(p->link_l2_m[i]-p->link_l1_m[i]) &&
              p->leg_length_max_m[i]>p->leg_length_min_m[i] &&
              p->leg_length_max_m[i]<=p->link_l1_m[i]+p->link_l2_m[i] &&
              isfinite(p->link_l2_m[i]) && isfinite(p->link_l1_m[i]) &&
              isfinite(p->friction_mu[i]) && p->friction_mu[i]>=0 &&
              isfinite(p->normal_cap_n[i]) && p->normal_cap_n[i]>0 &&
              (p->leg_x_sign[i]==1 || p->leg_x_sign[i]==-1))) return 0;
    for (unsigned i=0;i<8;++i)
        if (!(p->gear_ratio[i]>0 && isfinite(p->gear_ratio[i]) &&
              (p->rotor_to_joint_sign[i]==1 || p->rotor_to_joint_sign[i]==-1) &&
              isfinite(p->fold_q_rad[i]) && isfinite(p->q_lim_lo_rad[i]) &&
              isfinite(p->q_lim_hi_rad[i]) && p->q_lim_lo_rad[i]<p->q_lim_hi_rad[i] &&
              isfinite(p->dq_max_rad_s[i]) && p->dq_max_rad_s[i]>0 &&
              isfinite(p->swing_kp_nm_per_rad[i]) && isfinite(p->swing_kd_nm_s_per_rad[i]))) return 0;
    return 1;
}

int ctrl_joints(const CtrlConfig *p, const CtrlTickInput *in, CtrlFrameWorkspace *f) {
    for (unsigned i=0;i<8;++i) {
        const CtrlMotorInput *m=&in->motor[i];
        if (!(in->zero.known_mask & (1u<<i)) || !m->zero_source_qualified ||
            m->rotor_pos_rad.stamp.source != m->rotor_vel_rad_s.stamp.source ||
            !ctrl_age(&m->rotor_pos_rad.stamp,in->time.entry_us,p->max_motor_age_us) ||
            !ctrl_age(&m->rotor_vel_rad_s.stamp,in->time.entry_us,p->max_motor_age_us)) continue;
        const float scale=(float)p->rotor_to_joint_sign[i]/p->gear_ratio[i];
        const float q=p->fold_q_rad[i]+scale*(m->rotor_pos_rad.x-in->zero.theta_zero_rotor_rad[i]);
        const float dq=scale*m->rotor_vel_rad_s.x;
        if (!isfinite(q) || !isfinite(dq)) continue;
        f->joint.q_rad[i]=q;
        if (q>=p->q_lim_lo_rad[i] && q<=p->q_lim_hi_rad[i])
            f->joint.position_safe_mask|=(uint8_t)(1u<<i);
        f->joint.dq_rad_s[i]=dq;
        f->joint.q_valid_mask |= (uint8_t)(1u<<i);
        f->joint.dq_valid_mask |= (uint8_t)(1u<<i);
    }
    for (unsigned i=0;i<4;++i) {
        const unsigned k=2*i;
        if ((f->joint.q_valid_mask & (3u<<k))!=(3u<<k)) continue;
        float spread=f->joint.q_rad[k+1]-f->joint.q_rad[k];
        /* Keep the measurement and FK even outside the authorized branch. */
        if (spread>=0 && spread<=3.14159265f) f->joint.branch_safe_mask|=(uint8_t)(1u<<i);
        const leg_geom_t g=ctrl_geometry(p,i);
        CtrlFootState *foot=&f->foot[i];
        if (leg_fk(&g,f->joint.q_rad[k],f->joint.q_rad[k+1],foot->p_l_xz_m) ||
            !ctrl_finite(foot->p_l_xz_m,2)) continue;
        foot->fk_valid=1;
        leg_jacobian(&g,f->joint.q_rad[k],f->joint.q_rad[k+1],foot->j_l_m_per_rad);
        foot->j_valid=ctrl_finite(foot->j_l_m_per_rad[0],2) && ctrl_finite(foot->j_l_m_per_rad[1],2);
        foot->p_from_hip_b_m[0]=p->leg_x_sign[i]*foot->p_l_xz_m[0];
        foot->p_from_hip_b_m[2]=-foot->p_l_xz_m[1];
        for (unsigned j=0;j<2;++j)
            foot->v_l_xz_m_s[j]=foot->j_l_m_per_rad[j][0]*f->joint.dq_rad_s[k]+
                                foot->j_l_m_per_rad[j][1]*f->joint.dq_rad_s[k+1];
        foot->v_valid=foot->j_valid && ctrl_finite(foot->v_l_xz_m_s,2);
    }
    return f->joint.q_valid_mask==UINT8_MAX;
}

int ctrl_swing(const CtrlConfig *p, unsigned leg, float dt, const CtrlJointState *state,
               const CtrlSwingRef *ref, CtrlSwingJointRef *out, float tau[2]) {
    *out=(CtrlSwingJointRef){0};
    if (!(dt>0) || !isfinite(dt) || !ref->p_valid || !ref->v_valid || !ctrl_finite(ref->p_ref_l_xz_m,2) ||
        !ctrl_finite(ref->v_ref_l_xz_m_s,2)) return 0;
    const unsigned k=2*leg;
    const leg_geom_t g=ctrl_geometry(p,leg);
    float q[2], J[2][2];
    if (leg_ik(&g,ref->p_ref_l_xz_m,&q[0],&q[1]) || !ctrl_finite(q,2)) return 0;
    leg_jacobian(&g,q[0],q[1],J);
    const float det=J[0][0]*J[1][1]-J[0][1]*J[1][0];
    const float *v=ref->v_ref_l_xz_m_s;
    const float blend=ctrl_clamp((fabsf(det)-.0005f)/.0015f,0,1);
    float dq[2]={0};
    if (blend>0) {
        dq[0]=(J[1][1]*v[0]-J[0][1]*v[1])/det;
        dq[1]=(J[0][0]*v[1]-J[1][0]*v[0])/det;
    }
    if (blend<1) {
        const float l2=p->dls_lambda_m_per_rad*p->dls_lambda_m_per_rad;
        const float a=J[0][0]*J[0][0]+J[1][0]*J[1][0]+l2;
        const float b=J[0][0]*J[0][1]+J[1][0]*J[1][1];
        const float c=J[0][1]*J[0][1]+J[1][1]*J[1][1]+l2;
        const float x=J[0][0]*v[0]+J[1][0]*v[1], y=J[0][1]*v[0]+J[1][1]*v[1];
        dq[0]=blend*dq[0]+(1-blend)*(c*x-b*y)/(a*c-b*b);
        dq[1]=blend*dq[1]+(1-blend)*(a*y-b*x)/(a*c-b*b);
        out->dls_used=1;
    }
    if (!ctrl_finite(dq,2)) return 0;
    const float peak=fmaxf(fabsf(dq[0])/p->dq_max_rad_s[k],fabsf(dq[1])/p->dq_max_rad_s[k+1]);
    const float direct=blend/fmaxf(1,peak);
    out->limited=direct<1;
    for (unsigned j=0;j<2;++j) {
        const float lo=p->q_lim_lo_rad[k+j],hi=p->q_lim_hi_rad[k+j],current=state->q_rad[k+j];
        if (!(current>=lo && current<=hi && q[j]>=lo && q[j]<=hi)) return 0;
        if (out->limited) {
            float rate=p->dq_max_rad_s[k+j];
            dq[j]=ctrl_clamp(dq[j]/fmaxf(1,peak),fmaxf(-rate,(lo-current)/dt),fminf(rate,(hi-current)/dt));
            /* Blend to a measured-state tangent step as the IK velocity
             * loses conditioning. The fully damped endpoint is one step. */
            const float tangent=current+dt*dq[j];
            q[j]=tangent+direct*(q[j]-tangent);
        }
        if (fabsf(dq[j])>p->dq_max_rad_s[k+j]) return 0;
        out->q_ref_rad[j]=q[j];
        out->dq_ref_rad_s[j]=dq[j];
        tau[j]=p->swing_kp_nm_per_rad[k+j]*(q[j]-state->q_rad[k+j])+
               p->swing_kd_nm_s_per_rad[k+j]*(dq[j]-state->dq_rad_s[k+j]);
    }
    out->q_valid=out->dq_valid=out->admitted=ctrl_finite(tau,2);
    return out->admitted;
}
