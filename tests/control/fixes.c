#include "ctrl_internal.h"
#include "ctrl_qp.h"
#include "ctrl_trial_config.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static CtrlState state;
static CtrlConfig config;
static CtrlOsqp solver;
static CtrlFrameWorkspace frame;
static CtrlTickInput in;
static CtrlTickOutput out;
static float measured_q[8], measured_dq[8];
static uint32_t tick;

static CtrlObs sample(uint64_t now,uint32_t seq,uint8_t source) {
    return (CtrlObs){.obs_us=now,.seq=seq,.source=source,
        .flags=CTRL_OBS_VALID|CTRL_OBS_LOCAL_OBS_TIME_VALID|CTRL_OBS_EPOCH_MATCH};
}

static void init(void) {
    config=ctrl_trial_config;
    memset(&in,0,sizeof(in));
    memset(measured_dq,0,sizeof(measured_dq));
    memcpy(measured_q,config.fold_q_rad,sizeof(measured_q));
    CtrlQpProvider provider=ctrl_osqp_init(&solver,160);
    assert(!ctrl_init(&state,&config,&provider));
    in.safety=(CtrlAppSafety){.output_permitted=1,.rc_fresh=1,.zero_complete=1,.ready_mask=255};
    in.zero.known_mask=in.effort_q.valid_mask=255;
    in.task=(CtrlTaskCommand){.mode_request=CTRL_MODE_STAND,.source_armed=1,.height_valid=1,.height_ref_m=.28f};
    tick=0;
    for (unsigned j=0;j<8;++j) {
        in.effort_q.tau_lo_q_nm[j]=-8;
        in.effort_q.tau_hi_q_nm[j]=8;
        in.motor[j].online=in.motor[j].ready_to_command=in.motor[j].zero_source_qualified=1;
    }
}

static void inputs(int load) {
    ++tick;
    const uint64_t now=2000u*tick;
    in.time=(CtrlTickTime){now,tick,2000,CTRL_TIME_ENTRY_VALID|CTRL_TIME_DT_VALID};
    const CtrlObs stamp=sample(now,tick,CTRL_SENSOR_SIMULATED_SENSOR);
    in.imu.baseline_rp_stamp=in.imu.gyro_b_rad_s.stamp=in.imu.specific_force_b_m_s2.stamp=stamp;
    in.imu.specific_force_b_m_s2.v[2]=config.gravity_m_s2;
    for (unsigned l=0;l<4;++l) {
        float J[2][2];
        const leg_geom_t geo=ctrl_geometry(&config,l);
        leg_jacobian(&geo,measured_q[2*l],measured_q[2*l+1],J);
        for (unsigned j=0;j<2;++j) {
            unsigned k=2*l+j;
            CtrlMotorInput *m=&in.motor[k];
            float ratio=config.gear_ratio[k]*config.rotor_to_joint_sign[k];
            m->rotor_pos_rad=(CtrlSample1){stamp,(measured_q[k]-config.fold_q_rad[k])*ratio};
            m->rotor_vel_rad_s=(CtrlSample1){stamp,measured_dq[k]*ratio};
            if (load>=0 && tick%20==j*6) {
                m->iq_a.stamp=sample(now,tick,CTRL_SENSOR_SHS_IQ);
                m->iq_a.x=(load ? config.mass_kg*config.gravity_m_s2*.25f : 0)*J[1][j]/
                          (ratio*config.contact.iq_kt_nm_a);
            }
        }
    }
}

static void step(int load,int follow,int accept) {
    inputs(load);
    assert(!ctrl_step(&state,&in,&frame,&out));
    in.previous_actuation=(CtrlActuatorFeedback){.requested_for_tick=tick,
        .stamp=sample(in.time.entry_us,tick,CTRL_SENSOR_SIMULATED_SENSOR)};
    for (unsigned a=0;a<8;++a) {
        assert(fabsf(out.tau_candidate_q_nm[a])<=8.001f);
        if (accept && out.torque_valid_mask==255) {
            in.previous_actuation.axis_flags[a]=CTRL_ACT_ACCEPTED_BY_APP;
            in.previous_actuation.tau_q_accepted_nm[a]=out.tau_candidate_q_nm[a];
        }
        if (follow && frame.posture_active && frame.swing_q[a/2].admitted) {
            measured_q[a]=frame.swing_q[a/2].q_ref_rad[a%2];
            measured_dq[a]=frame.swing_q[a/2].dq_ref_rad_s[a%2];
        }
    }
}

static void preparation(void) {
    init();
    in.safety.ready_mask=254;
    in.motor[0].drive_idle_or_preparing=1;
    in.motor[0].ready_to_command=0;
    step(0,0,0);
    assert(out.next_action==CTRL_ACTION_PREPARE && out.stage==CTRL_STAGE_PREPARE);
    in.safety.rc_fresh=0;
    step(0,0,0);
    assert(out.next_action==CTRL_ACTION_REQUEST_PASSIVE);
    in.safety.rc_fresh=1;
    inputs(0);
    in.time.flags&=(uint8_t)~CTRL_TIME_DT_VALID;
    assert(!ctrl_step(&state,&in,&frame,&out));
    assert(out.next_action==CTRL_ACTION_REQUEST_PASSIVE);
    in.motor[3].zero_source_qualified=0;
    step(0,0,0);
    assert(out.next_action==CTRL_ACTION_REQUEST_PASSIVE);
}

static void startup(void) {
    init();
    step(0,1,1);
    assert(out.stage==CTRL_STAGE_RISE && out.approved_mode==0 && frame.posture_active);
    assert(frame.swing_q[0].q_ref_rad[0]==config.fold_q_rad[0] && frame.swing_q[0].dq_ref_rad_s[0]==0);
    assert(hypotf(frame.foot[0].p_l_xz_m[0],frame.foot[0].p_l_xz_m[1])<config.leg_length_min_m[0]);
    unsigned stages=0, previous=255;
    for (unsigned i=0;i<700;++i) {
        step(i>220,1,1);
        stages|=1u<<out.stage;
        if (out.stage!=previous) {
            printf("startup,%u,%u,%u,%.5f,%.5f\n",tick,out.stage,out.approved_mode,
                   frame.swing_q[0].q_ref_rad[0],out.tau_candidate_q_nm[0]);
            previous=out.stage;
        }
    }
    assert((stages&(1u<<CTRL_STAGE_TRANSFER)) && out.approved_mode==CTRL_MODE_STAND &&
           out.torque_valid_mask==255 && frame.wrench_within_tolerance);
    const uint32_t accepted_tick=state.pending_support.decision_tick;
    step(1,1,0);
    assert(state.pending_support.decision_tick==accepted_tick+1);
    step(1,1,1);
    assert(state.prev_support.valid && state.prev_support.decision_tick==accepted_tick);
    in.task.mode_request=CTRL_MODE_PASSIVE;
    step(1,1,1);
    assert(out.stage==CTRL_STAGE_UNLOAD && frame.support_blend==1);
    for (unsigned i=0;i<config.lower_height_ramp_us/2000u+1;++i) step(1,1,1);
    assert(out.stage==CTRL_STAGE_LOWER);
    in.safety.emergency_stop=1;
    step(1,1,1);
    assert(!out.torque_valid_mask && out.stage==CTRL_STAGE_PASSIVE);

    init();
    stages=0;
    const unsigned settle_ticks=(config.rise_min_us+config.load_wait_us+config.passive_lower_us)/2000u+50;
    for (unsigned i=0;i<settle_ticks;++i) {
        step(0,1,0);
        stages|=1u<<out.stage;
        assert(out.approved_mode!=CTRL_MODE_STAND);
        if (stages&(1u<<CTRL_STAGE_LOWER) && out.stage==CTRL_STAGE_PASSIVE) break;
    }
    assert(stages&(1u<<CTRL_STAGE_LOWER));
    assert(out.stage==CTRL_STAGE_PASSIVE && !out.torque_valid_mask);
}

static void lower_completion(void) {
    init();
    for (unsigned k=0;k<8;++k)
        frame.joint.q_rad[k]=state.posture_to[k]=config.lower_rest_q_rad[k%2];
    assert(ctrl_posture_rest_reached(&state,&frame));
    frame.joint.q_rad[0]-=.3f;
    assert(!ctrl_posture_rest_reached(&state,&frame));
    frame.joint.q_rad[0]=state.posture_to[0];
    frame.joint.dq_rad_s[2]=.6f;
    assert(!ctrl_posture_rest_reached(&state,&frame));
    frame.joint.dq_rad_s[2]=0;
    frame.body.omega_w_rad_s[1]=.3f;
    assert(!ctrl_posture_rest_reached(&state,&frame));
}

static uint8_t estimate(int load) {
    inputs(load);
    memset(&frame,0,sizeof(frame));
    assert(ctrl_joints(&config,&in,&frame));
    assert(ctrl_estimate(&state,&in,&frame,.002f));
    return frame.contact[0].asserted_bits;
}
static void evidence(void) {
    init();
    for (unsigned a=0;a<8;a+=2) {measured_q[a]=-.9f;measured_q[a+1]=.9f;}
    for (unsigned n=0;n<21;++n) (void)estimate(1);
    for (unsigned n=0;n<32;++n) assert(!(estimate(-1)&CTRL_CONTACT_LOAD)); /* held pair */
    init();
    for (unsigned a=0;a<8;a+=2) {measured_q[a]=-.9f;measured_q[a+1]=.9f;}
    unsigned stable=0;
    for (unsigned n=0;n<120;++n) stable|=estimate(1);
    assert(stable&CTRL_CONTACT_LOAD);
    assert(frame.contact[0].evidence_bits==CTRL_EVIDENCE_IQ_PROXY && frame.contact[0].normal_proxy_n>8);
    for (unsigned n=0;n<56;++n) (void)estimate(-1);
    assert(!(frame.contact[0].asserted_bits&CTRL_CONTACT_LOAD));

    init();
    in.imu.baseline_roll_pitch_rad[0]=.45f;
    in.imu.baseline_roll_pitch_rad[1]=.32f;
    in.imu.gyro_b_rad_s.v[0]=.8f;
    for (unsigned n=0;n<51;++n) (void)estimate(0);
    assert(fabsf(state.yaw_relative_rad)<1e-7f);
    assert(!ctrl_posture_begin(&state,&frame,in.time.entry_us,.7f,0));
    config.leg_length_min_m[0]=.001f;
    assert(!ctrl_config_valid(&config));
}

static void feed_adapt(unsigned cause) {
    in.time.entry_us+=20000;
    in.time.tick_id+=10;
    in.previous_actuation.requested_for_tick=in.time.tick_id-1;
    in.previous_actuation.stamp=sample(in.time.entry_us-2000,in.time.tick_id-1,CTRL_SENSOR_SIMULATED_SENSOR);
    state.prev_support.valid=1;
    state.prev_support.approved_us=in.time.entry_us-2000;
    state.prev_support.residual.fm[2]=cause==6 ? 13 : 0;
    state.reference_speed=.05f;
    in.imu.baseline_roll_pitch_rad[0]=cause==1 || cause==7 ? .28f : 0;
    config.normal_cap_n[1]=config.normal_cap_n[2]=cause==2 ? 36 : 85;
    frame.body.valid=CTRL_BODY_V|CTRL_BODY_RP|CTRL_BODY_HEIGHT|CTRL_BODY_OMEGA;
    frame.body.r_wb[0][0]=1;
    frame.body.com_vel_w_m_s[0]=cause==4 || cause==7 ? -.12f : .05f;
    if (cause==8) frame.body.valid&=~CTRL_BODY_V;
    for (unsigned l=0;l<4;++l) frame.contact[l].asserted_bits=CTRL_CONTACT_STATIC;
    if (cause==5) state.contact_pressure=.82f;
    for (unsigned a=0;a<8;++a) {
        in.previous_actuation.axis_flags[a]=CTRL_ACT_ACCEPTED_BY_APP;
        in.previous_actuation.tau_q_accepted_nm[a]=cause==3 ? 7.6f : 2;
    }
    ctrl_adapt(&state,&in,&frame,15);
}

static void adaptation(void) {
    float result[9][5];
    for (unsigned cause=0;cause<=8;++cause) {
        init();
        memset(&frame,0,sizeof(frame));
        for (unsigned n=0;n<90;++n) {
            const float duty_before=state.adaptation[1];
            feed_adapt(n<20 || n>=65 ? 0 : cause);
            if (n) assert(fabsf(state.adaptation[1]-duty_before)<=.004001f);
            if (n==62) memcpy(result[cause],state.adaptation,sizeof(state.adaptation));
            printf("adapt,%u,%u,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%u\n",cause,n,state.motion_pressure,
                   state.adaptation[0],state.adaptation[1],state.adaptation[2],state.adaptation[3],
                   state.adaptation[4],state.adaptation_ready);
            assert(state.adaptation[0]>=config.gait.cadence_lo_hz &&
                   state.adaptation[1]>.5f && fabsf(state.adaptation[2])<=2*config.gait.step_max_m);
            if (n>=20 && n<65 && cause==8) assert(!state.adaptation_ready);
        }
        if (cause) {
            assert(result[cause][0]<result[0][0] && result[cause][1]>result[0][1]);
            if (cause==4 || cause==7)
                assert(fabsf(result[cause][4]-result[0][4])>.002f);
            assert(fabsf(state.adaptation[0]-result[0][0])<fabsf(result[cause][0]-result[0][0]));
        }
    }
}

static int plan_at(uint64_t time,uint8_t load,uint8_t touch,uint8_t air) {
    in.time.entry_us=time;
    memset(&frame.plan,0,sizeof(frame.plan));
    for (unsigned l=0;l<4;++l) {
        CtrlContactEstimate *contact=&frame.contact[l];
        const unsigned bit=1u<<l;
        contact->asserted_bits=(load&bit ? CTRL_CONTACT_LOAD|CTRL_CONTACT_STATIC : 0) |
                               (touch&bit ? CTRL_CONTACT_TOUCH : 0);
        contact->known_bits=(touch|air)&bit ? CTRL_CONTACT_TOUCH : 0;
        contact->confidence[0]=1;
    }
    int ok=ctrl_gait(&state,&in,&in.task,&frame,.002f);
    printf("gait,%llu,%u,%u,%u,%.5f,%u\n",(unsigned long long)time,state.unloading,
           state.leg_phase[0],frame.plan.admitted_mask,frame.plan.load_alpha[0],frame.plan.liftoff_block_bits);
    return ok;
}

static uint64_t gait_start(void) {
    init();
    config.mass_kg=8; /* Independently feasible test fixture, with the same rotor limit. */
    for (unsigned a=0;a<8;a+=2) {measured_q[a]=-.9f;measured_q[a+1]=.9f;}
    inputs(0);
    memset(&frame,0,sizeof(frame));
    assert(ctrl_joints(&config,&in,&frame));
    assert(ctrl_estimate(&state,&in,&frame,.002f));
    frame.body.valid|=CTRL_BODY_V|CTRL_BODY_HEIGHT|CTRL_BODY_RP|CTRL_BODY_OMEGA;
    frame.body.height_over_support_m=.28f;
    in.task.mode_request=CTRL_MODE_TROT;
    const uint64_t start=20000;
    assert(plan_at(start,15,15,0) && state.unloading==1 && frame.plan.liftoff_admitted);
    assert(plan_at(start+config.gait.unload_us,15,15,0) && state.in_flight);
    assert(frame.plan.admitted_mask==6);
    return start+config.gait.unload_us;
}

static void gait_transitions(void) {
    uint64_t start=gait_start();
    assert(!plan_at(start+400000,15,15,0) && frame.plan.liftoff_block_bits==CTRL_REASON_LIFTOFF);
    assert(state.leg_phase[0]==CTRL_PHASE_SWING);

    start=gait_start();
    assert(plan_at(start+2000,6,6,9) && state.left_ground_mask==9);
    assert(plan_at(start+190000,6,15,0) && state.leg_phase[0]==CTRL_PHASE_LOADING);
    assert(plan_at(start+230000,6,15,0) && frame.plan.load_alpha[0]==0);
    assert(plan_at(start+250000,15,15,0) && frame.plan.load_alpha[0]==0 && frame.plan.admitted_mask==15);
    assert(plan_at(start+252000,15,15,0) && frame.plan.load_alpha[0]>0 && frame.plan.load_alpha[0]<.001f);
    assert(plan_at(start+254000,6,15,0) && state.in_flight);

    start=gait_start();
    assert(plan_at(start+2000,6,6,9));
    assert(plan_at(start+400000,6,6,9) && state.leg_phase[0]==CTRL_PHASE_SEARCH);
    assert(plan_at(start+480000,15,15,0) && state.leg_phase[0]==CTRL_PHASE_LOADING);
    assert(plan_at(start+480000+config.gait.load_us,15,15,0) && state.diagonal==1 && !state.in_flight);
    assert(frame.plan.admitted_mask==15 && frame.plan.load_alpha[0]==1);
}

static void feedback_and_constraints(void) {
    init();
    for (unsigned a=0;a<8;a+=2) {measured_q[a]=-.9f;measured_q[a+1]=.9f;}
    (void)estimate(0);
    in.task.height_ref_m=.34f;
    frame.body.height_over_support_m=0;
    frame.body.com_vel_w_m_s[2]=7;
    for (unsigned l=0;l<4;++l) frame.plan.load_alpha[l]=1;
    assert(ctrl_allocate(&state,&in,&in.task,&frame,.002f));
    assert(fabsf(frame.support.desired.fm[2]-config.mass_kg*config.gravity_m_s2)<1e-5f);
    frame.body.valid|=CTRL_BODY_HEIGHT|CTRL_BODY_V;
    frame.body.height_over_support_m=.31f;
    frame.body.com_vel_w_m_s[2]=0;
    assert(ctrl_allocate(&state,&in,&in.task,&frame,.002f));
    const float stand_fz=config.mass_kg*config.gravity_m_s2+
        config.stand_height_kp_n_per_m*(in.task.height_ref_m-frame.body.height_over_support_m);
    assert(fabsf(frame.support.desired.fm[2]-stand_fz)<1e-4f);

    (void)gait_start();
    CtrlQpProvider provider=state.qp;
    const CtrlSupportHistory accepted=state.prev_support;
    const CtrlOsqp qp_before=solver;
    for (unsigned axis=2;axis<6;++axis) {
        in.effort_q.tau_lo_q_nm[axis]=-.15f;
        in.effort_q.tau_hi_q_nm[axis]=.15f;
    }
    assert(!ctrl_support_capacity(&state,&in,&in.task,&frame,6));
    assert(state.qp.solve_current==provider.solve_current && state.prev_support.valid==accepted.valid &&
           solver.max_iterations==qp_before.max_iterations && solver.cold_required==qp_before.cold_required);
    (void)gait_start();
    assert(ctrl_support_capacity(&state,&in,&in.task,&frame,6));
}

int main(void) {
    preparation();
    evidence();
    startup();
    lower_completion();
    adaptation();
    gait_transitions();
    feedback_and_constraints();
    puts("S05-A-F startup, feedback and adaptation checks passed");
}
