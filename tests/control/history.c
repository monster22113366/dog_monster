/* Read causal historical telemetry observations from history.py. Archived
 * fields without a receipt sequence are deliberately absent. */
#include "ctrl_core.h"
#include "ctrl_qp.h"
#include "ctrl_trial_config.h"
#include <assert.h>
#include <inttypes.h>
#include <stdio.h>

static CtrlTickInput in;
static CtrlFrameWorkspace frame;
static CtrlState state;

int main(void) {
    CtrlOsqp solver;
    const CtrlQpProvider p=ctrl_osqp_init(&solver,160);
    assert(!ctrl_init(&state,&ctrl_trial_config,&p));
    uint64_t now;
    unsigned total=0,attitude=0,joints=0,rejected=0;
    const uint8_t seen=CTRL_OBS_VALID|CTRL_OBS_LOCAL_OBS_TIME_VALID|CTRL_OBS_EPOCH_MATCH;
    while (scanf("%"SCNu64,&now)==1) {
        uint64_t obs;
        unsigned known;
        in.time=(CtrlTickTime){now,total,2000,CTRL_TIME_ENTRY_VALID|CTRL_TIME_DT_VALID};
        assert(scanf("%u %"SCNu32" %u",&known,&in.zero.zero_epoch,&in.imu.baseline_rp_stamp.seq)==3);
        in.zero.known_mask=known ? 255 : 0;
        assert(scanf("%"SCNu64" %u %f %f",&obs,&known,&in.imu.baseline_roll_pitch_rad[0],
                     &in.imu.baseline_roll_pitch_rad[1])==4);
        in.imu.baseline_rp_stamp.obs_us=obs;
        in.imu.baseline_rp_stamp.flags=known ? seen : 0;
        in.imu.baseline_rp_stamp.source=CTRL_SENSOR_IMU;
        in.imu.gyro_b_rad_s.stamp=in.imu.specific_force_b_m_s2.stamp=in.imu.baseline_rp_stamp;
        for (unsigned j=0;j<3;++j)
            assert(scanf("%f %f",&in.imu.gyro_b_rad_s.v[j],&in.imu.specific_force_b_m_s2.v[j])==2);
        for (unsigned a=0;a<8;++a) {
            CtrlMotorInput *m=&in.motor[a];
            assert(scanf("%u %"SCNu64" %"SCNu32" %f %f %f",
                         &known,&obs,&m->rotor_pos_rad.stamp.seq,&m->rotor_pos_rad.x,
                         &m->rotor_vel_rad_s.x,&in.zero.theta_zero_rotor_rad[a])==6);
            m->rotor_pos_rad.stamp.obs_us=obs;
            m->rotor_pos_rad.stamp.source=CTRL_SENSOR_SHS_RUN_PAIR;
            m->rotor_pos_rad.stamp.flags=known ? seen : 0;
            m->rotor_vel_rad_s.stamp=m->rotor_pos_rad.stamp;
            m->zero_source_qualified=known!=0;
        }
        CtrlTickOutput out;
        assert(!ctrl_step(&state,&in,&frame,&out));
        assert(!out.torque_valid_mask);
        for (unsigned l=0;l<4;++l) assert(!(frame.contact[l].asserted_bits&CTRL_CONTACT_LOAD));
        attitude+=(frame.body.valid&CTRL_BODY_RP)!=0;
        joints+=frame.joint.q_valid_mask==255;
        rejected+=frame.joint.q_valid_mask!=255;
        ++total;
    }
    assert(total && attitude && joints && rejected);
    printf("historical ticks=%u attitude=%u full-joint=%u incomplete=%u; no load or actuator output\n",
           total,attitude,joints,rejected);
}
