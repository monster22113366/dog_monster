#include "app_legs_next.h"
#include "app_legs.h"
#include "app_imu.h"
#include "app_rc.h"
#include "app_motorSHS.h"
#include "bsp_dwt.h"
#include "ctrl_math.h"
#include "ctrl_qp.h"
#include "ctrl_trial_config.h"
#include <string.h>

#ifndef APP_NEXT_QP_ITERATIONS
#define APP_NEXT_QP_ITERATIONS 160u
#endif
#ifndef APP_NEXT_COMMIT_US
#define APP_NEXT_COMMIT_US 1300u
#endif
static const uint8_t shs_index[8]={1,0,3,2,5,4,7,6}; /* canonical HIP,KNEE to SHS order */
static CtrlState state;
static CtrlTickInput input;
static CtrlFrameWorkspace frame;
static CtrlOsqp solver;
static CtrlActuatorFeedback accepted;
static uint64_t extended_cycles;
static uint32_t cpu_hz,entry_cycles,last_cycles;
static uint8_t have_clock,enabled,have_init,last_phases[4],imu_seen;
AppNextDebug g_next_ctrl;
#define TAU 6.283185307179586f

void app_legs_next_init(void) {
    CtrlQpProvider qp=ctrl_osqp_init(&solver,APP_NEXT_QP_ITERATIONS);
    cpu_hz=bsp_dwt_clock_hz();
    have_init=ctrl_init(&state,&ctrl_trial_config,&qp)==0;
    state.cycle_clock=cpu_hz ? bsp_dwt_now : NULL;
    memset(&input,0,sizeof(input));
    memset(&accepted,0,sizeof(accepted));
    memset(&g_next_ctrl,0,sizeof(g_next_ctrl));
    memset(last_phases,0,sizeof(last_phases));
    extended_cycles=0;
    have_clock=enabled=imu_seen=0;
}

void app_legs_next_tick_entry(int timed,uint32_t cycles,uint32_t tick) {
    entry_cycles=cycles;
    input.time=(CtrlTickTime){.tick_id=tick};
    if (timed && cpu_hz) {
        const uint32_t delta=cycles-last_cycles;
        uint64_t before=extended_cycles*1000000u/cpu_hz;
        if (have_clock) extended_cycles+=delta;
        uint64_t now=extended_cycles*1000000u/cpu_hz;
        input.time.entry_us=now;
        input.time.flags=CTRL_TIME_ENTRY_VALID;
        if (have_clock && now>before && now-before<=UINT32_MAX) {
            input.time.dt_obs_us=(uint32_t)(now-before);
            input.time.flags|=CTRL_TIME_DT_VALID;
        }
        have_clock=1;
        last_cycles=cycles;
    }
}

static void observe(CtrlObs *stamp,uint32_t seq,uint8_t source,int valid,uint64_t time) {
    if (stamp->source!=source || stamp->seq!=seq || !(stamp->flags&CTRL_OBS_EPOCH_MATCH)) {
        stamp->source=source;
        stamp->seq=seq;
        stamp->obs_us=time;
        stamp->flags=CTRL_OBS_EPOCH_MATCH|CTRL_OBS_LOCAL_OBS_TIME_VALID;
    }
    if (valid) stamp->flags|=CTRL_OBS_VALID;
    else stamp->flags&=(uint8_t)~CTRL_OBS_VALID;
}

static uint32_t age(const CtrlObs *stamp,uint64_t now) {
    return ctrl_age(stamp,now,UINT32_MAX-1) ? (uint32_t)(now-stamp->obs_us) : UINT32_MAX;
}

static void snapshot(int fault,int pending) {
    const uint64_t now=input.time.entry_us;
    const int time_ok=input.time.flags&CTRL_TIME_ENTRY_VALID;
    const int params=ctrl_trial_config.phys_parameter_valid_bits&CTRL_PARAM_CALIBRATED;
    const int imu_ok=g_imu.ok && time_ok && (imu_seen || g_imu.count);
    imu_seen|=imu_ok!=0;
    observe(&input.imu.baseline_rp_stamp,g_imu.count,CTRL_SENSOR_IMU,imu_ok,now);
    input.imu.gyro_b_rad_s.stamp=input.imu.specific_force_b_m_s2.stamp=input.imu.baseline_rp_stamp;
    input.imu.baseline_roll_pitch_rad[0]=g_imu.roll;
    input.imu.baseline_roll_pitch_rad[1]=g_imu.pitch;
    for (unsigned j=0;j<3;++j) {
        input.imu.gyro_b_rad_s.v[j]=g_imu.gyro[j];
        input.imu.specific_force_b_m_s2.v[j]=g_imu.acc[j];
    }
    input.zero.known_mask=g_legs.zeroed ? UINT8_MAX : 0;
    input.zero.zero_epoch=g_legs.zero_seq;
    input.effort_q.valid_mask=0;
    input.safety=(CtrlAppSafety){.emergency_stop=g_motorSHS_kill||g_rc.estop,
        .fault_bits=fault!=0,.zero_complete=g_legs.zeroed&&!pending,
        .rc_fresh=g_rc.online && g_rc.good_age_ms<=ctrl_trial_config.max_rc_age_us/1000,
        .output_permitted=params};
    for (unsigned i=0;i<8;++i) {
        unsigned axis=shs_index[i];
        const volatile app_motorSHS_state_t *m=&g_motorSHS[axis];
        const int paired=m->phase==APP_SHS_PH_RUN;
        const uint8_t source=paired ? CTRL_SENSOR_SHS_RUN_PAIR : CTRL_SENSOR_SHS_IDLE_SDO;
        uint32_t pos_seq=paired ? m->fb.encoder_rx_count : m->fb.rotor_pos_rx_count;
        uint32_t vel_seq=paired ? m->fb.encoder_rx_count : m->fb.rotor_vel_rx_count;
        CtrlMotorInput *v=&input.motor[i];
        /* These are independent first observations of the cached SHS fields
         * by Legs, not bus-reception or electric-drive sample timestamps. */
        const int valid=time_ok && m->rotor_valid;
        observe(&v->rotor_pos_rad.stamp,pos_seq,source,valid,now);
        observe(&v->rotor_vel_rad_s.stamp,vel_seq,source,valid,now);
        v->rotor_pos_rad.x=TAU*(paired ? m->fb.pos : m->fb.rotor_pos);
        v->rotor_vel_rad_s.x=TAU*(paired ? m->fb.vel : m->fb.rotor_vel);
        v->zero_source_qualified=m->profile_verified && m->rotor_valid;
        v->ready_to_command=paired && v->zero_source_qualified && m->fb.axis_error==0;
        v->fault_bits=m->fb.axis_error;
        v->drive_idle_or_preparing=(m->phase==APP_SHS_PH_IDLE && m->fb.state==MWSHS_STATE_IDLE) ||
                                    (m->phase==APP_SHS_PH_WAIT_CL &&
                                    (m->fb.state==MWSHS_STATE_IDLE || m->fb.state==MWSHS_STATE_CLOSED_LOOP));
#if MWSHS_OBSERVE_IQ
        v->iq_a.x=m->fb.iq_meas;
        /* Preserve receive age on repeated cache reads, across a DWT wrap.
         * Reconstruct local epoch time only for a newly observed generation. */
        CtrlObs *iq=&v->iq_a.stamp;
        if (iq->source!=CTRL_SENSOR_SHS_IQ || iq->seq!=m->fb.iq_rx_count) {
            const uint32_t age_us=bsp_dwt_cycles_to_us(entry_cycles-m->fb.iq_rx_cycles);
            int qualified=time_ok && m->fb.iq_seen && now>=age_us &&
                age_us<=ctrl_trial_config.contact.iq_max_us;
            observe(iq,m->fb.iq_rx_count,CTRL_SENSOR_SHS_IQ,qualified,
                    qualified ? now-age_us : 0);
        }
        if (!v->ready_to_command) iq->flags&=(uint8_t)~CTRL_OBS_VALID;
#endif
        v->online=m->phase!=APP_SHS_PH_OFFLINE;
        if (v->ready_to_command) input.safety.ready_mask|=(uint8_t)(1u<<i);
        input.zero.theta_zero_rotor_rad[i]=TAU*g_legs.zero_pos0[axis];
        if (isfinite(g_legs.tau_max) && g_legs.tau_max>=0 && params) {
            float cap=fminf(g_legs.tau_max,ctrl_trial_config.gear_ratio[i]); /* driver ±1 Nm */
            input.effort_q.tau_lo_q_nm[i]=-cap;
            input.effort_q.tau_hi_q_nm[i]=cap;
            input.effort_q.valid_mask|=(uint8_t)(1u<<i);
        }
    }
    input.task.mode_request=g_legs.cmd;
    input.task.source_armed=g_rc.enable && (input.safety.rc_fresh || enabled);
    input.task.height_ref_m=g_legs.stand_z;
    input.task.height_valid=isfinite(g_legs.stand_z) && g_legs.stand_z>0;
#if APP_LEGS_NEXT
    input.task.vx_ref_m_s=input.safety.rc_fresh ?
        ctrl_trial_config.gait.speed_max_m_s*g_rc.next_forward : 0;
    input.task.yaw_rate_ref_rad_s=input.safety.rc_fresh ? g_rc.next_yaw : 0;
#endif
    input.previous_actuation=(input.time.tick_id-accepted.requested_for_tick==1) ?
                               accepted : (CtrlActuatorFeedback){0};
}

static void publish(const CtrlTickOutput *out,uint8_t mode,int commit) {
    const CtrlGaitPlan *p=&frame.plan;
    g_next_ctrl.tick=out->tick_id;
    g_next_ctrl.stage=out->stage;
    g_next_ctrl.trial_flags=frame.trial.flags;
    g_next_ctrl.wrench_valid=frame.support.wrench_valid;
    g_next_ctrl.q_ref_mask=0;
    g_next_ctrl.adaptation_valid=p->adaptation_valid;
    g_next_ctrl.liftoff_admitted=p->liftoff_admitted;
    g_next_ctrl.planned_mask=p->planned_mask;
    g_next_ctrl.trusted_mask=p->trusted_mask;
    g_next_ctrl.placement=p->active_placement_m;
    g_next_ctrl.pressure=p->motion_pressure;
    memcpy(g_next_ctrl.candidate,p->candidate,sizeof(p->candidate));
    g_next_ctrl.reason=out->reason_bits|p->liftoff_block_bits;
    g_next_ctrl.mode_request=input.task.mode_request;
    g_next_ctrl.mode_effective=mode;
    g_next_ctrl.committed=commit!=0;
    g_next_ctrl.body_valid=frame.body.valid;
    g_next_ctrl.iterations=frame.trial.iterate_count;
    g_next_ctrl.qp_status=frame.trial.status;
    g_next_ctrl.quality=out->quality;
    g_next_ctrl.support_mask=p->admitted_mask;
    g_next_ctrl.cadence=p->cadence_hz; g_next_ctrl.duty=p->duty01;
    g_next_ctrl.step=p->step_length_m; g_next_ctrl.height=p->swing_height_m;
    g_next_ctrl.primal=frame.trial.primal; g_next_ctrl.dual=frame.trial.dual;
    g_next_ctrl.weighted_residual=frame.weighted_residual;
    g_next_ctrl.imu_age_us=age(&input.imu.baseline_rp_stamp,input.time.entry_us);
    memcpy(g_next_ctrl.stage_cycles,frame.stage_cycles,sizeof(frame.stage_cycles));
    memcpy(g_next_ctrl.wrench,frame.support.desired.fm,sizeof(g_next_ctrl.wrench));
    memcpy(g_next_ctrl.residual,frame.support.residual.fm,sizeof(g_next_ctrl.residual));
    for (unsigned l=0;l<4;++l) {
        g_next_ctrl.phase[l]=p->leg_phase[l];
        g_next_ctrl.evidence[l]=frame.contact[l].evidence_bits;
        g_next_ctrl.normal_proxy_n[l]=frame.contact[l].normal_proxy_n;
        if (frame.swing_q[l].admitted) g_next_ctrl.q_ref_mask|=(uint8_t)(1u<<l);
        g_next_ctrl.alpha[l]=p->load_alpha[l];
        g_next_ctrl.contact_known[l]=frame.contact[l].known_bits;
        g_next_ctrl.contact_asserted[l]=frame.contact[l].asserted_bits;
        memcpy(g_next_ctrl.confidence[l],frame.contact[l].confidence,sizeof(g_next_ctrl.confidence[l]));
        for (unsigned j=0;j<2;++j) {
            unsigned i=2*l+j;
            g_next_ctrl.q_ref[i]=frame.swing_q[l].q_ref_rad[j];
            g_next_ctrl.dq_ref[i]=frame.swing_q[l].dq_ref_rad_s[j];
            g_next_ctrl.tau0[i]=(frame.posture_active && !(frame.trial.flags&CTRL_QP_INPUT_CURRENT)) ?
                frame.posture_tau[i] : frame.support.tau0_q_nm[i];
            g_next_ctrl.tau_qp[i]=frame.support.tau_qp_q_nm[i];
            g_next_ctrl.tau_candidate[i]=out->tau_candidate_q_nm[i];
            g_next_ctrl.tau_accepted[i]=accepted.tau_q_accepted_nm[i];
            g_next_ctrl.iq[i]=input.motor[i].iq_a.x;
            g_next_ctrl.iq_age_us[i]=age(&input.motor[i].iq_a.stamp,input.time.entry_us);
            g_next_ctrl.motor_age_us[i]=age(&input.motor[i].rotor_pos_rad.stamp,input.time.entry_us);
        }
    }
}

uint8_t app_legs_next_step(int running,int fault,int pending) {
    snapshot(fault,pending);
    const int ready=have_init && cpu_hz && input.safety.zero_complete &&
                    !input.safety.emergency_stop && !fault && input.task.source_armed &&
                    (ctrl_trial_config.phys_parameter_valid_bits&CTRL_PARAM_CALIBRATED);
    int prepare=0;
    CtrlTickOutput out={.tick_id=input.time.tick_id};
    const uint32_t entry_age=bsp_dwt_cycles_to_us(bsp_dwt_now()-entry_cycles);
    if (entry_age>=APP_NEXT_COMMIT_US)
        input.time.flags|=CTRL_TIME_DISCONTINUITY;
    if (have_init) (void)ctrl_step(&state,&input,&frame,&out);
    prepare=ready && !running && out.next_action==CTRL_ACTION_PREPARE;
    const uint32_t ticks=bsp_dwt_now()-entry_cycles;
    const int timely=cpu_hz && ticks < (uint64_t)APP_NEXT_COMMIT_US*cpu_hz/1000000u;
    const int commit=ready && running && timely && out.tick_id==input.time.tick_id &&
                     out.next_action==CTRL_ACTION_NORMAL && out.torque_valid_mask==UINT8_MAX;
    if (!(ctrl_trial_config.phys_parameter_valid_bits&CTRL_PARAM_CALIBRATED))
        out.reason_bits|=CTRL_REASON_PARAMETERS;
    if (!timely) {
        out.reason_bits|=CTRL_REASON_TIME;
        prepare=0;
    }
    if (!commit && !prepare && input.task.mode_request!=CTRL_MODE_PASSIVE) g_legs.cmd=LEGS_PASSIVE;
    if (!timely && have_init) (void)ctrl_reset(&state,input.zero.zero_epoch);
    enabled=commit || prepare;
    uint8_t mode=commit ? out.approved_mode : CTRL_MODE_PASSIVE;
    accepted=(CtrlActuatorFeedback){.requested_for_tick=input.time.tick_id};
    observe(&accepted.stamp,input.time.tick_id,0,commit,input.time.entry_us);
    g_next_ctrl.clip_mask=0;
    for (unsigned i=0;i<8;++i) {
        volatile app_motorSHS_state_t *motor=&g_motorSHS[shs_index[i]];
        float joint=0,rotor=0;
        if (commit) {
            joint=ctrl_clamp(out.tau_candidate_q_nm[i],input.effort_q.tau_lo_q_nm[i],input.effort_q.tau_hi_q_nm[i]);
            rotor=ctrl_trial_config.rotor_to_joint_sign[i]*joint/ctrl_trial_config.gear_ratio[i];
            accepted.axis_flags[i]=CTRL_ACT_ACCEPTED_BY_APP;
            if (joint!=out.tau_candidate_q_nm[i]) {
                accepted.axis_flags[i]|=CTRL_ACT_LIMIT_APPLIED;
                g_next_ctrl.clip_mask|=(uint8_t)(1u<<i);
            }
        }
        if (enabled) motor->mode=APP_SHS_MODE_TORQUE;
        motor->enable=enabled;
        motor->target=rotor;
        accepted.tau_q_accepted_nm[i]=joint;
        accepted.tau_r_command_nm[i]=rotor;
        g_legs.tau[i/2][i%2]=joint;
    }
    const int transition=memcmp(last_phases,frame.plan.leg_phase,sizeof(last_phases))!=0 ||
                         mode!=g_next_ctrl.mode_effective || out.stage!=g_next_ctrl.stage;
    memcpy(last_phases,frame.plan.leg_phase,sizeof(last_phases));
    const uint32_t reason=out.reason_bits|frame.plan.liftoff_block_bits;
    if (transition || (reason && reason!=g_next_ctrl.reason)) {
        ++g_next_ctrl.transition_count;
        g_next_ctrl.last_event_reason=reason;
        g_next_ctrl.last_event_tick=input.time.tick_id;
    }
    publish(&out,mode,commit);
    g_next_ctrl.elapsed_us=bsp_dwt_cycles_to_us(bsp_dwt_now()-entry_cycles);
    if (cpu_hz) {
        uint32_t *peak=transition ? &g_next_ctrl.transition_peak_us : &g_next_ctrl.ordinary_peak_us;
        if (g_next_ctrl.elapsed_us>*peak) *peak=g_next_ctrl.elapsed_us;
    }
    return mode;
}
