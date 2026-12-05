#include "ctrl_internal.h"
#include "ctrl_qp.h"
#include "ctrl_trial_config.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

void sq_test_inject_vector_failure_once(void);

static void kinematics(void) {
    const CtrlConfig *p=&ctrl_trial_config;
    const leg_geom_t g=ctrl_geometry(p,0);
    for (unsigned a=0;a<20;++a) for (unsigned b=0;b<20;++b) {
        float q[2]={-.88f+.025f*a,1.3f+.025f*b},pos[2],back[2],J[2][2];
        assert(!leg_fk(&g,q[0],q[1],pos) && !leg_ik(&g,pos,&back[0],&back[1]));
        leg_jacobian(&g,q[0],q[1],J);
        float v[2]={0},torque[2]={0},dq[2]={.31f,-.21f},force[2]={.41f,3.1f};
        for (unsigned k=0;k<2;++k) {
            assert(fabsf(back[k]-q[k])<2e-5f);
            float hi[2],lo[2],delta=.001f;
            assert(!leg_fk(&g,q[0]+(k==0)*delta,q[1]+(k==1)*delta,hi));
            assert(!leg_fk(&g,q[0]-(k==0)*delta,q[1]-(k==1)*delta,lo));
            for (unsigned j=0;j<2;++j) {
                assert(fabsf((hi[j]-lo[j])/(2*delta)-J[j][k])<1e-4f);
                v[j]+=J[j][k]*dq[k];
                torque[k]+=J[j][k]*force[j];
            }
        }
        assert(fabsf(force[0]*v[0]+force[1]*v[1]-torque[0]*dq[0]-torque[1]*dq[1])<1e-6f);
    }
    CtrlJointState joint={.q_rad={-.6f,1.1f}};
    CtrlSwingRef ref={.p_valid=1,.v_valid=1,.v_ref_l_xz_m_s={.20f,.04f}};
    CtrlSwingJointRef r={0};
    assert(!leg_fk(&g,joint.q_rad[0],joint.q_rad[1],ref.p_ref_l_xz_m));
    float tau[2];
    assert(ctrl_swing(p,0,.002f,&joint,&ref,&r,tau));
    assert(fabsf(tau[0])>1e-3f && fabsf(tau[1])>1e-3f);
    for (unsigned j=0;j<2;++j) assert(fabsf(tau[j]-.2f*r.dq_ref_rad_s[j])<1e-5f);
    ref.p_ref_l_xz_m[1]=1;
    assert(!ctrl_swing(p,0,.002f,&joint,&ref,&r,tau));
    CtrlConfig singular=*p;
    singular.leg_length_max_m[0]=g.l1+g.l2;
    joint.q_rad[0]=-.002f; joint.q_rad[1]=.002f;
    assert(!leg_fk(&g,joint.q_rad[0],joint.q_rad[1],ref.p_ref_l_xz_m));
    memset(&r,0,sizeof(r));
    assert(ctrl_swing(&singular,0,.002f,&joint,&ref,&r,tau)&&r.dls_used);
    for (unsigned j=0;j<2;++j)
        assert(fabsf(joint.q_rad[j]+.002f*r.dq_ref_rad_s[j]-r.q_ref_rad[j])<1e-6f);
}

static CtrlTickInput in;
static CtrlFrameWorkspace frame;
static CtrlState state;
static CtrlTickOutput out;
static CtrlConfig params;
static CtrlOsqp qp;
static uint32_t tick;
static unsigned steps;
static void new_scenario(void) {
    memset(&in,0,sizeof(in));
    params=ctrl_trial_config;
    params.mass_kg=8;
    const float q_fold=-.9f;
    for (unsigned j=0;j<8;j+=2) {
        params.fold_q_rad[j]=q_fold;
        params.fold_q_rad[j+1]=-q_fold;
    }
    CtrlQpProvider provider=ctrl_osqp_init(&qp,4000);
    assert(!ctrl_init(&state,&params,&provider));
    in.effort_q.valid_mask=in.zero.known_mask=in.safety.ready_mask=255;
    in.safety.zero_complete=in.safety.rc_fresh=in.safety.output_permitted=1;
    in.task.source_armed=1;
    in.task.mode_request=CTRL_MODE_STAND;
    tick=UINT32_MAX-16;
    steps=0;
}
static void step(unsigned load,unsigned air,float roll) {
    uint64_t now=2000u*(++steps);
    in.time=(CtrlTickTime){now,++tick,2000,CTRL_TIME_ENTRY_VALID|CTRL_TIME_DT_VALID};
    CtrlObs stamp={.obs_us=now,.seq=tick,.source=CTRL_SENSOR_SIMULATED_SENSOR,
                   .flags=CTRL_OBS_VALID|CTRL_OBS_LOCAL_OBS_TIME_VALID|CTRL_OBS_EPOCH_MATCH};
    in.imu.baseline_rp_stamp=in.imu.specific_force_b_m_s2.stamp=in.imu.gyro_b_rad_s.stamp=stamp;
    in.imu.baseline_roll_pitch_rad[0]=roll;
    in.imu.specific_force_b_m_s2.v[2]=params.gravity_m_s2;
    for (unsigned l=0;l<4;++l) {
        const float d=(air&(1u<<l)) ? 0.40f : 0;
        unsigned k=2*l;
        leg_geom_t g=ctrl_geometry(&params,l);
        float J[2][2];
        leg_jacobian(&g,params.fold_q_rad[k]-d,params.fold_q_rad[k+1]+d,J);
        for (unsigned j=0;j<2;++j) {
            unsigned a=k+j;
            in.motor[a].online=in.motor[a].ready_to_command=in.motor[a].zero_source_qualified=1;
            in.motor[a].rotor_pos_rad=(CtrlSample1){stamp,(j ? d : -d)*params.gear_ratio[a]*params.rotor_to_joint_sign[a]};
            in.motor[a].rotor_vel_rad_s=(CtrlSample1){stamp,0};
            float torque=(load&(1u<<l)) ? (params.mass_kg*params.gravity_m_s2/4)*J[1][j] : 0;
            in.motor[a].rotor_tau_meas_nm=(CtrlSample1){stamp,torque*params.rotor_to_joint_sign[a]/params.gear_ratio[a]};
            in.effort_q.tau_lo_q_nm[a]=-30;
            in.effort_q.tau_hi_q_nm[a]=30;
        }
    }
    assert(!ctrl_step(&state,&in,&frame,&out));
    in.previous_actuation=(CtrlActuatorFeedback){.requested_for_tick=tick,.stamp=stamp};
    if (out.torque_valid_mask==255) {
        memcpy(in.previous_actuation.tau_q_accepted_nm,out.tau_candidate_q_nm,sizeof(out.tau_candidate_q_nm));
        for (unsigned a=0;a<8;++a) in.previous_actuation.axis_flags[a]=CTRL_ACT_ACCEPTED_BY_APP;
    }
}
static void stand(void) {
    for (unsigned i=0;i<650;++i) step(15,0,0);
    assert(out.approved_mode==CTRL_MODE_STAND && out.torque_valid_mask==255 &&
           frame.plan.admitted_mask==15 && frame.wrench_within_tolerance);
}
static void stand_and_fallback(void) {
    new_scenario();
    for (unsigned i=0;i<30;++i) step(0,0,0);
    assert(out.approved_mode==CTRL_MODE_PASSIVE && out.stage==CTRL_STAGE_RISE && !frame.plan.trusted_mask);
    stand();
    assert(frame.body.valid&CTRL_BODY_V);
    sq_test_inject_vector_failure_once();
    step(15,0,0);
    assert(out.quality==CTRL_OUTPUT_PROJECTED && frame.trial.status==CTRL_QP_UPDATE_FAILED);
    step(15,0,0);
    assert(out.quality==CTRL_OUTPUT_CANDIDATE);
    for (unsigned i=0;i<4;++i) {
        sq_test_inject_vector_failure_once();
        step(15,0,0);
        if (i<3) assert(out.quality==CTRL_OUTPUT_PROJECTED);
    }
    assert(!out.torque_valid_mask && out.next_action==CTRL_ACTION_REQUEST_PASSIVE);
    stand();
    in.safety.emergency_stop=1;
    step(15,0,0);
    assert(!out.torque_valid_mask && out.approved_mode==CTRL_MODE_PASSIVE);
}
static void guard_and_stale(void) {
    new_scenario();
    stand();
    in.task.mode_request=CTRL_MODE_TROT;
    params.normal_cap_n[1]=params.normal_cap_n[2]=30;
    for (unsigned i=0;i<18;++i) step(15,0,0);
    assert(!state.in_flight && !state.unloading && (out.reason_bits|frame.plan.liftoff_block_bits)&CTRL_REASON_CAPACITY);
    params.normal_cap_n[1]=params.normal_cap_n[2]=85;
    for (unsigned i=0;i<12;++i) step(15,0,0);
    assert(state.unloading==1 && !state.in_flight);
    in.task.mode_request=CTRL_MODE_STAND;
    step(15,0,0);
    assert(!state.in_flight && state.unloading==2);
    for (unsigned i=0;i<42;++i) step(15,0,0);
    assert(!state.unloading && out.approved_mode==CTRL_MODE_STAND);

    /* A prior observation is stale even while its VALID and sequence bits hold. */
    in.time.entry_us+=2000;
    in.time.tick_id++;
    in.imu.baseline_rp_stamp.obs_us=0;
    assert(!ctrl_step(&state,&in,&frame,&out));
    assert(!out.torque_valid_mask && out.reason_bits==CTRL_REASON_SENSOR);
}

static void tilted_wrench(void) {
    new_scenario();
    stand();
    const float roll=.13f;
    step(15,0,roll);
    assert(frame.trial.status==CTRL_QP_SOLVED && frame.support.wrench_valid);
    assert(fabsf(frame.body.ground_n_w[1])<1e-7f && frame.body.ground_n_w[2]==1);
    assert(fabsf(frame.force_basis_w[0][1][1])>.1f);
    float reconstructed[6]={0};
    for (unsigned l=0;l<4;++l) {
        const float *force=frame.support.force_w_n[l];
        float cross[3];
        ctrl_cross(frame.foot[l].r_from_com_w_m,force,cross);
        assert(force[2]>=-.003f && hypotf(force[0],force[1])<=params.friction_mu[l]*force[2]+.003f);
        for (unsigned j=0;j<3;++j) {
            reconstructed[j]+=force[j];
            reconstructed[j+3]+=cross[j];
        }
        for (unsigned j=0;j<2;++j) {
            unsigned k=2*l+j;
            assert(fabsf(frame.support.tau0_q_nm[k]+frame.support.tau_qp_q_nm[k]-
                         frame.support.tau_candidate_q_nm[k])<1e-6f);
        }
    }
    for (unsigned j=0;j<6;++j)
        assert(fabsf(frame.support.desired.fm[j]-reconstructed[j]-frame.support.residual.fm[j])<1e-4f);
}
static void search_timeout(void) {
    new_scenario();
    stand();
    in.task.mode_request=CTRL_MODE_TROT;
    for (unsigned i=0;i<42;++i) step(15,0,0);
    assert(state.in_flight);
    int searched=0,failed=0;
    for (unsigned i=0;i<250;++i) {
        step(6,9,0);
        searched|=frame.plan.leg_phase[0]==CTRL_PHASE_SEARCH;
        if (out.reason_bits==CTRL_REASON_SEARCH) { failed=1;break; }
    }
    assert(searched && failed && out.next_action==CTRL_ACTION_REQUEST_PASSIVE && !out.torque_valid_mask);
}

static void gait(void) {
    new_scenario();
    in.task.mode_request=CTRL_MODE_TROT;
    for (unsigned i=0;i<20;++i) step(15,0,0);
    assert(out.approved_mode==CTRL_MODE_PASSIVE);
    in.task.mode_request=CTRL_MODE_STAND;
    stand();
    in.task.mode_request=CTRL_MODE_TROT;
    /* Zero speed requests still enter unloading. */
    for (unsigned i=0;i<42;++i) step(15,0,0);
    assert(state.in_flight && frame.plan.active_diagonal==0 && frame.plan.step_length_m==0);
    for (unsigned i=0;i<100;++i) step(6,9,0);
    assert(frame.plan.active_diagonal==0 && out.torque_valid_mask==255 &&
           (frame.plan.leg_phase[0]==CTRL_PHASE_SWING || frame.plan.leg_phase[0]==CTRL_PHASE_SEARCH));
    in.task.mode_request=CTRL_MODE_STAND;
    for (unsigned i=0;i<70;++i) step(15,0,0);
    assert(!state.in_flight && out.approved_mode==CTRL_MODE_STAND);
    assert(state.diagonal==1);
}
int main(void) {
    kinematics(); stand_and_fallback(); gait(); guard_and_stale(); search_timeout(); tilted_wrench();
    puts("PASS: FK/IK/J, virtual work, velocity-only PD, DLS, contact gating, warm start/recovery, diagonal TROT and stop");
    return 0;
}
