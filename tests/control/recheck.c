/* Independent reproduction of AF-R1/R2 through the production control core.
 * Sensors and clock are local fixtures. No HAL or hardware-facing object is linked. */
#include "app_ctrl.h"
#include "app_legs.h"
#include "app_motorSHS.h"
#include "app_rc.h"
#include "bsp_sbus.h"
#include "ctrl_internal.h"
#include "ctrl_qp.h"
#include "ctrl_trial_config.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

volatile legs_debug_t g_legs;
volatile uint8_t g_motorSHS_kill;
static uint16_t channels[16];
static uint32_t tick, sbus_sequence;
static uint8_t sbus_status;
static float joint_rate;
static CtrlState state;
static CtrlConfig config;
static CtrlOsqp solver;
static CtrlFrameWorkspace frame;
static CtrlTickInput in;
static CtrlTickOutput out;

uint32_t app_ctrl_ms(void) { return 2*tick; }
void app_motorSHS_kill(void) { g_motorSHS_kill=1; }
void app_motorSHS_kill_release(void) { g_motorSHS_kill=0; }
int bsp_sbus_init(void) { return 0; }
void bsp_sbus_stats(uint32_t *bad,uint32_t *err) { *bad=*err=0; }
uint32_t bsp_sbus_read(uint8_t raw[25]) {
    memset(raw,0,25);
    raw[0]=0x0f;
    raw[23]=sbus_status;
    for (unsigned i=0;i<16;++i)
        for (unsigned b=0;b<11;++b)
            raw[1+(11*i+b)/8]|=((channels[i]>>b)&1u)<<((11*i+b)%8);
    return sbus_sequence;
}

static CtrlObs observed(uint64_t now,uint8_t source) {
    return (CtrlObs){.obs_us=now,.seq=tick,.source=source,
        .flags=CTRL_OBS_VALID|CTRL_OBS_LOCAL_OBS_TIME_VALID|CTRL_OBS_EPOCH_MATCH};
}

static void init(void) {
    memset(&in,0,sizeof(in));
    config=ctrl_trial_config;
    config.mass_kg=8; /* Feasible installed configuration for the host scenario. */
    for (unsigned a=0;a<8;a+=2) {
        config.fold_q_rad[a]=-.9f;
        config.fold_q_rad[a+1]=.9f;
    }
    CtrlQpProvider provider=ctrl_osqp_init(&solver,160);
    assert(!ctrl_init(&state,&config,&provider));
    in.zero.known_mask=in.effort_q.valid_mask=UINT8_MAX;
    in.safety=(CtrlAppSafety){.output_permitted=1,.zero_complete=1,.rc_fresh=1,.ready_mask=UINT8_MAX};
    in.task=(CtrlTaskCommand){.mode_request=CTRL_MODE_STAND,.source_armed=1,.height_valid=1,.height_ref_m=.32f};
    tick=0;
    joint_rate=0;
    for (unsigned a=0;a<8;++a) {
        in.motor[a].online=in.motor[a].ready_to_command=in.motor[a].zero_source_qualified=1;
        in.effort_q.tau_lo_q_nm[a]=-8;
        in.effort_q.tau_hi_q_nm[a]=8;
    }
}

static void sense(unsigned loaded,unsigned airborne,unsigned axis_updates) {
    const uint64_t now=2000u*tick;
    in.time=(CtrlTickTime){now,tick,2000,CTRL_TIME_ENTRY_VALID|CTRL_TIME_DT_VALID};
    const CtrlObs imu=observed(now,CTRL_SENSOR_IMU);
    const CtrlObs motor=observed(now,CTRL_SENSOR_SHS_RUN_PAIR);
    in.imu.baseline_rp_stamp=in.imu.gyro_b_rad_s.stamp=in.imu.specific_force_b_m_s2.stamp=imu;
    in.imu.specific_force_b_m_s2.v[2]=config.gravity_m_s2;
    for (unsigned l=0;l<4;++l) {
        const unsigned k=2*l;
        const float d=(airborne&(1u<<l)) ? .40f : 0;
        const leg_geom_t geometry=ctrl_geometry(&config,l);
        float J[2][2];
        leg_jacobian(&geometry,config.fold_q_rad[k]-d,config.fold_q_rad[k+1]+d,J);
        for (unsigned j=0;j<2;++j) {
            const unsigned a=k+j;
            const float ratio=config.gear_ratio[a]*config.rotor_to_joint_sign[a];
            if (axis_updates&(1u<<a)) {
                in.motor[a].rotor_pos_rad=(CtrlSample1){motor,(j ? d : -d)*ratio};
                in.motor[a].rotor_vel_rad_s=(CtrlSample1){motor,joint_rate*ratio};
            }
            const float torque=(loaded&(1u<<l)) ? config.mass_kg*config.gravity_m_s2*.25f*J[1][j] : 0;
            in.motor[a].rotor_tau_meas_nm=(CtrlSample1){observed(now,CTRL_SENSOR_SIMULATED_SENSOR),torque/ratio};
        }
    }
}

static void control(void) {
    assert(!ctrl_step(&state,&in,&frame,&out));
    in.previous_actuation=(CtrlActuatorFeedback){.requested_for_tick=tick,
        .stamp=observed(in.time.entry_us,CTRL_SENSOR_SIMULATED_SENSOR)};
    if (out.torque_valid_mask==UINT8_MAX) {
        memcpy(in.previous_actuation.tau_q_accepted_nm,out.tau_candidate_q_nm,sizeof(out.tau_candidate_q_nm));
        for (unsigned a=0;a<8;++a)
            in.previous_actuation.axis_flags[a]=CTRL_ACT_ACCEPTED_BY_APP;
    }
}

static void step(unsigned loaded,unsigned airborne,unsigned updates) {
    ++tick;
    sense(loaded,airborne,updates);
    control();
}

static unsigned load_mask(void) {
    unsigned loaded=0;
    for (unsigned l=0;l<4;++l)
        if (frame.contact[l].asserted_bits&CTRL_CONTACT_LOAD) loaded|=1u<<l;
    return loaded;
}

static void velocity_log(const char *test) {
    printf("%s,%llu",test,(unsigned long long)in.time.entry_us);
    for (unsigned a=0;a<8;a+=2)
        printf(",%llu,%llu",(unsigned long long)in.motor[a].rotor_vel_rad_s.stamp.obs_us,
               (unsigned long long)in.motor[a+1].rotor_vel_rad_s.stamp.obs_us);
    printf(",%llu,%u,%u,0x%x,0x%x,%u,%u,%.6f\n",(unsigned long long)frame.body.velocity_us,
           !!(frame.body.valid&CTRL_BODY_V),!!(frame.body.valid&CTRL_BODY_HEIGHT),
           load_mask(),frame.joint.q_valid_mask,out.stage,out.reason_bits,frame.body.com_vel_w_m_s[0]);
}

static void velocity(void) {
    init();
    for (unsigned i=0;i<650;++i) step(15,0,255);
    assert(out.stage==CTRL_STAGE_STAND);
    puts("scenario,tick_us,lf_h,lf_k,rf_h,rf_k,lb_h,lb_k,rb_h,rb_k,velocity_support_us,body_v,height,load,joint_valid,stage,reason,vx_m_s");
    for (unsigned i=0;i<40;++i) {
        if (i==12) joint_rate=.12f;
        step(15,0,3u<<(2*(i%4)));
        velocity_log("all-four");
        assert(load_mask()==15 && (frame.body.valid&CTRL_BODY_HEIGHT));
        assert((frame.body.valid&CTRL_BODY_V) && out.stage==CTRL_STAGE_STAND);
        assert(in.time.entry_us-frame.body.velocity_us<=config.max_imu_age_us);
    }
    /* Equal hip/knee speed at symmetric q rotates the leg without changing length. */
    assert(fabsf(frame.body.com_vel_w_m_s[0]+joint_rate*frame.foot[0].p_l_xz_m[1])<.005f);
    joint_rate=0;
    /* Four encoders can progress asynchronously even with only one loaded diagonal. */
    for (unsigned i=0;i<40;++i) {
        step(6,9,3u<<(2*(i%4)));
        velocity_log("one-diagonal");
        assert(load_mask()==6 && (frame.body.valid&CTRL_BODY_V) && out.stage==CTRL_STAGE_STAND);
    }

    uint64_t last=frame.body.velocity_us;
    /* Repeated caches and new hips without new knees must not renew velocity. */
    for (unsigned i=0;i<11;++i) {
        step(6,9,i<3 ? 0 : 0x55);
        velocity_log("hold-or-one-axis");
        if (frame.body.valid&CTRL_BODY_V) assert(frame.body.velocity_us==last);
        if (out.stage==CTRL_STAGE_LOWER) break;
    }
    assert(!(frame.body.valid&CTRL_BODY_V) && (frame.body.valid&CTRL_BODY_HEIGHT));
    assert(load_mask()==6 && out.stage==CTRL_STAGE_LOWER && out.reason_bits==CTRL_REASON_SENSOR);
    for (unsigned i=0;i<12 && out.stage!=CTRL_STAGE_PASSIVE;++i) {
        step(6,9,0);
        velocity_log("encoder-outage");
    }
    assert(out.stage==CTRL_STAGE_PASSIVE && out.next_action==CTRL_ACTION_REQUEST_PASSIVE &&
           out.reason_bits==CTRL_REASON_SENSOR && !out.torque_valid_mask);
}

static void radio_step(unsigned loaded,unsigned airborne) {
    ++tick;
    if (tick%5==0) {
        ++sbus_sequence;
        app_rc_tick();
    }
    sense(loaded,airborne,255);
    in.task.mode_request=g_legs.cmd;
    in.task.height_ref_m=g_legs.stand_z;
    in.safety.rc_fresh=g_rc.online && g_rc.good_age_ms<=config.max_rc_age_us/1000;
    in.task.vx_ref_m_s=in.safety.rc_fresh ? config.gait.speed_max_m_s*g_rc.next_forward : 0;
    in.task.yaw_rate_ref_rad_s=in.safety.rc_fresh ? g_rc.next_yaw : 0;
    in.safety.emergency_stop=g_rc.estop || g_motorSHS_kill;
    control();
    if (out.next_action==CTRL_ACTION_REQUEST_PASSIVE) g_legs.cmd=LEGS_PASSIVE;
    g_legs.mode=out.approved_mode;
}

static void radio_steps(unsigned count) {
    for (unsigned i=0;i<count;++i) radio_step(15,0);
}

static void radio_log(const char *test) {
    printf("%s,%u,%u,%u,%u,%u,%u,%.6f,%.6f,%.6f,%.6f,%.6f\n",
           test,tick,state.diagonal,state.in_flight,g_legs.cmd,g_legs.mode,out.reason_bits,
           g_rc.next_forward,g_rc.next_yaw,in.task.vx_ref_m_s,in.task.yaw_rate_ref_rad_s,g_legs.stand_z);
}

static void radio(void) {
    init();
    g_legs.stand_z=.32f;
    for (unsigned i=0;i<16;++i) channels[i]=1024;
    channels[APP_RC_CH_MODE]=353;
    channels[APP_RC_CH_LEG]=1248;
    channels[APP_RC_CH_ESTOP]=353;
    app_rc_init();
    radio_steps(10);
    channels[APP_RC_CH_MODE]=1024;
    radio_steps(650);
    assert(g_legs.mode==LEGS_STAND);
    channels[APP_RC_CH_MODE]=1695;
    channels[APP_RC_CH_FWD]=1250;
    channels[APP_RC_CH_YAW]=1175;
    radio_steps(25);
    assert(g_legs.mode==LEGS_TROT && g_legs.cmd==LEGS_TROT);
    channels[APP_RC_CH_LEG]=353;
    radio_steps(5);
    channels[APP_RC_CH_LEG]=1510;
    radio_steps(10);
    const float forward=g_rc.next_forward, yaw=g_rc.next_yaw, height=g_legs.stand_z;
    assert(forward>0 && yaw<0);
    puts("scenario,tick,diagonal,flight,request,mode,reason,rc_forward,rc_yaw,core_vx,core_yaw,stand_z");
    radio_log("armed");
    unsigned exchanges=0, post_exchange_rc_ticks=0, non_trot_ticks=0;
    for (unsigned i=0;i<600;++i) {
        const unsigned diagonal=state.diagonal;
        unsigned airborne=0;
        if (state.in_flight) {
            unsigned leg=diagonal ? 1 : 0;
            const float swing_s=(1-state.active_gait_param[1])/state.active_gait_param[0];
            const uint64_t since=in.time.entry_us-state.phase_entry_us[diagonal];
            /* Early but legal touchdown, timed to leave a four-foot interval. */
            if (state.leg_phase[leg]==CTRL_PHASE_SWING && since<(uint64_t)(swing_s*.51f*1e6f))
                airborne=diagonal ? 6 : 9;
        }
        radio_step(15^airborne,airborne);
        non_trot_ticks+=g_legs.mode!=LEGS_TROT;
        if (state.diagonal!=diagonal) {
            ++exchanges;
            radio_log("exchange");
        }
        if (tick%5==0) {
            radio_log("rc-tick");
            assert(g_legs.cmd==LEGS_TROT && g_legs.mode!=LEGS_PASSIVE);
            assert(g_rc.next_forward==forward && g_rc.next_yaw==yaw && g_legs.stand_z==height);
            assert(in.task.vx_ref_m_s==forward*config.gait.speed_max_m_s && in.task.yaw_rate_ref_rad_s==yaw);
            if (exchanges>=2) ++post_exchange_rc_ticks;
        }
        if (post_exchange_rc_ticks==2) break;
    }
    assert(exchanges>=2 && post_exchange_rc_ticks==2);
    assert(!non_trot_ticks && g_legs.mode==LEGS_TROT);

    channels[APP_RC_CH_MODE]=1024;
    radio_steps(80);
    radio_log("manual-stand");
    assert(g_legs.mode==LEGS_STAND && g_legs.cmd==LEGS_STAND && g_rc.next_forward==0 && g_rc.next_yaw==0);
    channels[APP_RC_CH_MODE]=1695;
    radio_steps(25);
    radio_log("reenter-unarmed");
    assert(g_legs.mode==LEGS_TROT && g_rc.next_forward==0 && g_rc.next_yaw==0);
    channels[APP_RC_CH_LEG]=353;
    radio_steps(5);
    channels[APP_RC_CH_LEG]=1510;
    radio_steps(5);
    assert(g_rc.next_forward==forward && g_rc.next_yaw==yaw);
    sbus_status=8;
    radio_steps(5);
    radio_log("rc-failsafe");
    assert(!g_rc.online && g_legs.cmd==LEGS_STAND && g_rc.next_forward==0 && g_rc.next_yaw==0);
    sbus_status=0;
    radio_steps(50);
    assert(g_legs.mode==LEGS_STAND && g_legs.cmd==LEGS_STAND && g_rc.next_forward==0 && g_rc.next_yaw==0);

    channels[APP_RC_CH_MODE]=1024;
    radio_steps(20);
    channels[APP_RC_CH_MODE]=1695;
    radio_steps(25);
    assert(g_legs.mode==LEGS_TROT);
    channels[APP_RC_CH_LEG]=353;
    radio_steps(5);
    channels[APP_RC_CH_LEG]=1510;
    radio_steps(5);
    assert(g_rc.next_forward==forward && g_rc.next_yaw==yaw);
    in.safety.fault_bits=1; /* Drive fault before the next 100 Hz RC callback. */
    radio_steps(10);
    radio_log("drive-fault");
    assert(g_legs.cmd==LEGS_PASSIVE && g_legs.mode==LEGS_PASSIVE && g_rc.next_forward==0 && g_rc.next_yaw==0);
    in.safety.fault_bits=0;
    radio_steps(20);
    assert(g_legs.cmd==LEGS_PASSIVE && g_rc.next_forward==0 && g_rc.next_yaw==0);
    channels[APP_RC_CH_MODE]=1024;
    radio_steps(650);
    assert(g_legs.mode==LEGS_STAND);
    channels[APP_RC_CH_MODE]=1695;
    radio_steps(25);
    radio_log("restart-unarmed");
    assert(g_legs.mode==LEGS_TROT && g_rc.next_forward==0 && g_rc.next_yaw==0);
}

int main(int argc,char **argv) {
    setvbuf(stdout,NULL,_IOLBF,0);
    assert(argc==2);
    if (!strcmp(argv[1],"velocity"))
        velocity();
    else {
        assert(!strcmp(argv[1],"radio"));
        radio();
    }
    puts("PASS");
}
