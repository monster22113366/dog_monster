#include "ctrl_internal.h"
#include "ctrl_qp.h"
#include <string.h>

int ctrl_init(CtrlState *s,const CtrlConfig *p,const CtrlQpProvider *qp) {
    if (!s || !qp || !qp->reset || !qp->solve_current || !ctrl_config_valid(p)) return -1;
    memset(s,0,sizeof(*s));
    s->params=p;
    s->qp=*qp;
    return s->qp.reset(s->qp.ctx);
}
int ctrl_reset(CtrlState *s,uint32_t epoch) {
    if (!s || !s->params) return -1;
    CtrlQpProvider qp=s->qp;
    uint32_t (*clock)(void)=s->cycle_clock;
    int rc=ctrl_init(s,s->params,&qp);
    s->cycle_clock=clock;
    s->zero_epoch=epoch;
    return rc;
}
static uint32_t validate_tick(CtrlState *s,const CtrlTickInput *in) {
    const CtrlTickTime *t=&in->time;
    if ((t->flags&(CTRL_TIME_ENTRY_VALID|CTRL_TIME_DT_VALID|CTRL_TIME_DISCONTINUITY))!=
            (CTRL_TIME_ENTRY_VALID|CTRL_TIME_DT_VALID) ||
        t->dt_obs_us==0 || t->dt_obs_us>s->params->max_tick_gap_us ||
        (s->initialized && (t->tick_id-s->last_tick!=1 || t->entry_us<=s->last_us ||
                            t->entry_us-s->last_us!=t->dt_obs_us))) return CTRL_REASON_TIME;
    s->initialized=1; s->last_tick=t->tick_id; s->last_us=t->entry_us;
    return 0;
}
static int effort_valid(const CtrlEffortLimit *e) {
    if (e->valid_mask!=UINT8_MAX || !ctrl_finite(e->tau_lo_q_nm,8) ||
        !ctrl_finite(e->tau_hi_q_nm,8)) return 0;
    for (unsigned i=0;i<8;++i) if (e->tau_lo_q_nm[i]>e->tau_hi_q_nm[i]) return 0;
    return 1;
}
static int reconstruct(const CtrlConfig *p,CtrlFrameWorkspace *f,const float x[8]) {
    CtrlSupportOutput *o=&f->support;
    if (!ctrl_qp_check(&f->qp,x,&o->max_force_violation_n,&o->max_tau_violation_nm)) return 0;
    float metric=0;
    for (unsigned r=0;r<6;++r) {
        float w=0;
        for (unsigned a=0;a<8;++a) w+=f->wrench_map[r][a]*x[a];
        o->allocated.fm[r]=w;
        o->residual.fm[r]=o->desired.fm[r]-w;
        float norm=o->residual.fm[r]/p->wrench_scale[r];
        metric+=p->wrench_weight_diag[r]*norm*norm;
    }
    f->weighted_residual=sqrtf(metric);
    o->wrench_valid=ctrl_finite(o->residual.fm,6) && isfinite(f->weighted_residual);
    if (!o->wrench_valid) return 0;
    for (unsigned l=0;l<4;++l) {
        unsigned k=2*l;
        for (unsigned r=0;r<3;++r)
            o->force_w_n[l][r]=f->force_basis_w[l][r][0]*x[k]+f->force_basis_w[l][r][1]*x[k+1];
        for (unsigned j=0;j<2;++j) {
            o->tau_qp_q_nm[k+j]=f->qp.ax[6*k+4+j]*x[k]+f->qp.ax[6*(k+1)+4+j]*x[k+1];
            o->tau_candidate_q_nm[k+j]=o->tau0_q_nm[k+j]+o->tau_qp_q_nm[k+j];
        }
    }
    memcpy(o->force_axis,x,sizeof(o->force_axis));
    o->force_valid=1;
    f->wrench_within_tolerance=ctrl_wrench_ok(p,o,1);
    return ctrl_finite(o->tau_candidate_q_nm,8);
}

static void accept_history(CtrlState *s,const CtrlTickInput *in) {
    const CtrlActuatorFeedback *a=&in->previous_actuation;
    if (s->pending_support.valid && in->time.tick_id-a->requested_for_tick==1 &&
        a->requested_for_tick==s->pending_support.decision_tick &&
        ctrl_age(&a->stamp,in->time.entry_us,s->params->max_tick_gap_us)) {
        unsigned axes=0;
        for (unsigned j=0;j<8;++j)
            if ((a->axis_flags[j]&CTRL_ACT_ACCEPTED_BY_APP) &&
                a->tau_q_accepted_nm[j]==s->pending_tau[j]) axes|=1u<<j;
        if (axes==UINT8_MAX) {
            s->prev_support=s->pending_support;
            s->last_approved_us=s->prev_support.approved_us;
        }
    }
    s->pending_support.valid=0;
}

static int support_ready(const CtrlFrameWorkspace *f) {
    const unsigned required=CTRL_BODY_HEIGHT|CTRL_BODY_V|CTRL_BODY_GROUND_NORMAL;
    if ((f->body.valid&required)!=required) return 0;
    for (unsigned l=0;l<4;++l)
        if (!(f->contact[l].asserted_bits&CTRL_CONTACT_LOAD)) return 0;
    return 1;
}

static uint32_t stamp(const CtrlState *s) {
    return s->cycle_clock ? s->cycle_clock() : 0;
}
int ctrl_step(CtrlState *s,const CtrlTickInput *in,CtrlFrameWorkspace *f,CtrlTickOutput *out) {
    if (!s || !s->params || !in || !f || !out) return -1;
    const CtrlConfig *p=s->params;
    const uint64_t now=in->time.entry_us;
    memset(f,0,sizeof(*f));
    *out=(CtrlTickOutput){.tick_id=in->time.tick_id,.next_action=CTRL_ACTION_INHIBIT};
    if (s->zero_epoch!=in->zero.zero_epoch && ctrl_reset(s,in->zero.zero_epoch)) return -1;
    out->reason_bits=validate_tick(s,in);
    if (out->reason_bits || in->safety.emergency_stop || in->safety.fault_bits) goto inhibit;
    if (in->task.mode_request!=CTRL_MODE_PASSIVE && in->task.mode_request!=CTRL_MODE_STAND &&
        in->task.mode_request!=CTRL_MODE_TROT) {
        out->reason_bits=CTRL_REASON_MODE;goto inhibit;
    }
    const float dt=in->time.dt_obs_us*1e-6f;
    uint32_t start=stamp(s);
    const int joints=ctrl_joints(p,in,f);
    uint32_t end=stamp(s);
    f->stage_cycles[0]=end-start;
    const int body=ctrl_estimate(s,in,f,dt);
    f->stage_cycles[1]=stamp(s)-end;
    accept_history(s,in);
    if (!in->safety.output_permitted || !in->safety.zero_complete || !in->task.source_armed ||
        !joints || f->joint.position_safe_mask!=UINT8_MAX || f->joint.branch_safe_mask!=15 ||
        !body || !effort_valid(&in->effort_q) ||
        !isfinite(in->task.vx_ref_m_s) || !isfinite(in->task.yaw_rate_ref_rad_s) ||
        (in->task.height_valid && !isfinite(in->task.height_ref_m))) {
        if (s->stage!=CTRL_STAGE_PASSIVE || in->task.mode_request!=CTRL_MODE_PASSIVE) {
            out->reason_bits=CTRL_REASON_SENSOR;
            goto inhibit;
        }
        return 0;
    }
    if (s->stage==CTRL_STAGE_PASSIVE) {
        if (in->task.mode_request!=CTRL_MODE_STAND) return 0;
        s->stage=CTRL_STAGE_PREPARE;
        s->posture_since_us=now;
    }
    out->stage=s->stage;
    if (s->stage==CTRL_STAGE_PREPARE) {
        if (!in->safety.rc_fresh || in->task.mode_request!=CTRL_MODE_STAND ||
            now-s->posture_since_us>=p->prepare_us) {
            out->reason_bits=CTRL_REASON_MODE;
            goto inhibit;
        }
        for (unsigned k=0;k<8;++k)
            if (!in->motor[k].online || in->motor[k].fault_bits ||
                (!(in->safety.ready_mask&(1u<<k)) && !in->motor[k].drive_idle_or_preparing)) {
                out->reason_bits=CTRL_REASON_SENSOR;
                goto inhibit;
            }
        if (in->safety.ready_mask!=UINT8_MAX) {
            out->next_action=CTRL_ACTION_PREPARE;
            return 0;
        }
        float height=in->task.height_valid ? in->task.height_ref_m : p->rise_height_min_m;
        if (!ctrl_posture_begin(s,f,now,ctrl_clamp(height,p->rise_height_min_m,p->rise_height_max_m),0)) {
            out->reason_bits=CTRL_REASON_SWING;
            goto inhibit;
        }
    }
    if (in->safety.ready_mask!=UINT8_MAX) { out->reason_bits=CTRL_REASON_SENSOR;goto inhibit; }
    out->stage=s->stage;
    if (s->stage==CTRL_STAGE_RISE && (in->task.mode_request==CTRL_MODE_PASSIVE || !in->safety.rc_fresh))
        goto lower;
    if (s->stage==CTRL_STAGE_RISE || s->stage==CTRL_STAGE_LOWER) {
        const uint64_t elapsed=now-s->posture_since_us;
        if (!ctrl_posture_ref(s,in,f)) { out->reason_bits=CTRL_REASON_SWING;goto inhibit; }
        if (elapsed>=s->posture_duration_us) {
            if (s->stage==CTRL_STAGE_LOWER) {
                out->reason_bits=ctrl_posture_rest_reached(s,f) ? CTRL_REASON_STOP : CTRL_REASON_SWING;
                goto inhibit;
            }
            if (support_ready(f)) {
                s->stage=CTRL_STAGE_TRANSFER;
                s->stop_since_us=now;
            } else if (elapsed-s->posture_duration_us>=p->load_wait_us) goto lower;
        }
        memcpy(out->tau_candidate_q_nm,f->posture_tau,sizeof(f->posture_tau));
        out->torque_valid_mask=UINT8_MAX;
        out->quality=CTRL_OUTPUT_CANDIDATE;
        out->next_action=CTRL_ACTION_NORMAL;
        return 0;
    }
    CtrlTaskCommand task=in->task;
    task.yaw_rate_ref_rad_s=ctrl_clamp(task.yaw_rate_ref_rad_s,-p->gait.trot_yaw_max_rad_s,p->gait.trot_yaw_max_rad_s);
    if (s->stage!=CTRL_STAGE_TRANSFER && s->stage!=CTRL_STAGE_UNLOAD &&
        task.mode_request==CTRL_MODE_PASSIVE && s->active_mode==CTRL_MODE_STAND && !s->in_flight && !s->unloading) {
        if (!support_ready(f)) goto lower;
        s->lower_start_height_m=f->body.height_over_support_m;
        s->stage=CTRL_STAGE_UNLOAD;
        s->stop_since_us=now;
    }
    if (s->stage==CTRL_STAGE_UNLOAD) {
        const uint32_t ramp_us=p->lower_height_ramp_us;
        const uint64_t elapsed=now-s->stop_since_us;
        if (elapsed>=ramp_us || !support_ready(f)) goto lower;
        out->stage=CTRL_STAGE_UNLOAD;
        f->support_blend=1;
        f->plan.admitted_mask=f->plan.planned_mask=f->plan.trusted_mask=15;
        for (unsigned i=0;i<4;++i) f->plan.load_alpha[i]=1;
        const float start_height=s->lower_start_height_m;
        task.height_ref_m=start_height+(fminf(start_height,p->lower_height_m)-start_height)*
                            ctrl_smooth((float)elapsed/ramp_us);
        task.height_valid=1;
        task.mode_request=CTRL_MODE_STAND;
        task.yaw_rate_ref_rad_s=0;
    } else if (s->stage==CTRL_STAGE_TRANSFER) {
        if (!support_ready(f) || task.mode_request==CTRL_MODE_PASSIVE || !in->safety.rc_fresh) goto lower;
        if (!ctrl_posture_ref(s,in,f)) { out->reason_bits=CTRL_REASON_SWING;goto inhibit; }
        f->support_blend=ctrl_smooth((float)(now-s->stop_since_us)/p->transfer_us);
        f->plan.admitted_mask=f->plan.planned_mask=f->plan.trusted_mask=15;
        for (unsigned i=0;i<4;++i) f->plan.load_alpha[i]=f->support_blend;
        task.mode_request=CTRL_MODE_STAND;
    } else {
        const unsigned feedback=CTRL_BODY_HEIGHT|CTRL_BODY_V|CTRL_BODY_GROUND_NORMAL;
        if ((f->body.valid&feedback)!=feedback) {
            out->reason_bits=CTRL_REASON_SENSOR;
            goto lower;
        }
        start=stamp(s);
        const int planned=ctrl_gait(s,in,&task,f,dt);
        f->stage_cycles[2]=stamp(s)-start;
        if (!planned) {
            out->reason_bits=f->plan.liftoff_block_bits ? f->plan.liftoff_block_bits : CTRL_REASON_SUPPORT;
            goto inhibit;
        }
        task.mode_request=s->active_mode;
        if (task.mode_request==CTRL_MODE_STAND) {
            task.yaw_rate_ref_rad_s=0;
        }
        s->stage=s->active_mode==CTRL_MODE_TROT ? CTRL_STAGE_TROT : CTRL_STAGE_STAND;
        out->stage=s->stage;
    }
    start=stamp(s);
    const int assembled=ctrl_allocate(s,in,&task,f,dt);
    f->stage_cycles[3]=stamp(s)-start;
    if (!assembled) {
        out->reason_bits=CTRL_REASON_SWING;goto inhibit;
    }
    start=stamp(s);
    const int solved=s->qp.solve_current(s->qp.ctx,&f->qp,NULL,&f->trial);
    f->stage_cycles[4]=stamp(s)-start;
    int ok=!solved &&
           f->trial.tick_id==in->time.tick_id &&
           (f->trial.flags&(CTRL_QP_CANDIDATE_VALID|CTRL_QP_INPUT_CURRENT))==
            (CTRL_QP_CANDIDATE_VALID|CTRL_QP_INPUT_CURRENT) &&
           reconstruct(p,f,f->trial.x);
    if ((!ok || !f->wrench_within_tolerance) &&
        (s->stage==CTRL_STAGE_TRANSFER || s->stage==CTRL_STAGE_UNLOAD)) {
        out->reason_bits=CTRL_REASON_QP;
        goto lower;
    }
    if (ok && f->wrench_within_tolerance) s->support_deficit_since_us=0;
    else if (!s->support_deficit_since_us) s->support_deficit_since_us=now;
    /* During a weight transfer the best feasible wrench can temporarily
     * miss the static target. Still require the checked effort domain,
     * live contacts, and a bounded body state through that interval. */
    const int bounded_flight=s->stage==CTRL_STAGE_TROT &&
        now-s->support_deficit_since_us<=160000 &&
        fabsf(in->imu.baseline_roll_pitch_rad[0])<.16f &&
        fabsf(in->imu.baseline_roll_pitch_rad[1])<.16f &&
        fabsf(f->body.com_vel_w_m_s[2])<.27f &&
        f->support.allocated.fm[2]>.78f*p->mass_kg*p->gravity_m_s2 &&
        fabsf(f->support.residual.fm[3])<6 && fabsf(f->support.residual.fm[4])<6;
    if (ok && (f->wrench_within_tolerance || bounded_flight)) {
        s->failing=0;
        s->pending_support=(CtrlSupportHistory){
            .approved_us=now,.decision_tick=in->time.tick_id,.admitted_mask=f->plan.admitted_mask,
            .achieved=f->support.allocated,.residual=f->support.residual,.valid=1,.qp_status=f->trial.status};
        memcpy(s->pending_support.force_w_n,f->support.force_w_n,sizeof(s->pending_support.force_w_n));
        memcpy(s->pending_tau,f->support.tau_candidate_q_nm,sizeof(s->pending_tau));
        if (s->stage==CTRL_STAGE_TRANSFER && f->support_blend>=1) {
            s->stage=CTRL_STAGE_STAND;
            s->active_mode=CTRL_MODE_STAND;
        }
        out->quality=CTRL_OUTPUT_CANDIDATE;
    } else {
        out->reason_bits=ok ? CTRL_REASON_SUPPORT : CTRL_REASON_QP;
        if (!s->failing) s->failure_since_us=now;
        s->failing=1;
        float x[8]={0};
        if (s->prev_support.valid && now-s->last_approved_us<=p->fallback_us &&
            now-s->failure_since_us<p->degrade_exit_us) {
            for (unsigned l=0;l<4;++l) if (f->plan.admitted_mask&(1u<<l))
                for (unsigned j=0;j<2;++j) for (unsigned r=0;r<3;++r)
                    x[2*l+j]+=s->prev_support.force_w_n[l][r]*f->force_basis_w[l][r][j];
            if (reconstruct(p,f,x) && f->wrench_within_tolerance) out->quality=CTRL_OUTPUT_PROJECTED;
        }
        if (out->quality!=CTRL_OUTPUT_PROJECTED) {
            out->quality=CTRL_OUTPUT_REQUEST_DEGRADE;
            goto inhibit;
        }
    }
    out->next_action=CTRL_ACTION_NORMAL;
    out->approved_mode=s->active_mode;
    out->torque_valid_mask=UINT8_MAX;
    f->support.torque_valid_mask=UINT8_MAX;
    f->support.quality=out->quality;
    f->support.support_mask=f->plan.admitted_mask;
    memcpy(out->tau_candidate_q_nm,f->support.tau_candidate_q_nm,sizeof(out->tau_candidate_q_nm));
    return 0;
lower:
    if (!ctrl_posture_begin(s,f,now,0,1) || !ctrl_posture_ref(s,in,f)) goto inhibit;
    out->stage=CTRL_STAGE_LOWER;
    out->approved_mode=s->active_mode;
    out->next_action=CTRL_ACTION_NORMAL;
    out->quality=CTRL_OUTPUT_CANDIDATE;
    out->torque_valid_mask=UINT8_MAX;
    memcpy(out->tau_candidate_q_nm,f->posture_tau,sizeof(f->posture_tau));
    return 0;
inhibit:
    out->stage=CTRL_STAGE_PASSIVE;
    out->next_action=CTRL_ACTION_REQUEST_PASSIVE;
    (void)ctrl_reset(s,in->zero.zero_epoch);
    return 0;
}
