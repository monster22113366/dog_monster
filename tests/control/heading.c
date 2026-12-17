#include "ctrl_internal.h"
#include "ctrl_trial_config.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

static void expect(float actual, float expected) {
    if (!isfinite(actual) || fabsf(actual-expected)>2e-5f) {
        fprintf(stderr,"wrench: measured %.8g, expected %.8g\n",(double)actual,(double)expected);
        exit(EXIT_FAILURE);
    }
}

static void rotate(float c,float s,float x,float y,float v[2]) {
    v[0]=c*x-s*y;
    v[1]=s*x+c*y;
}

static void evaluate(float c,float s, int tilted, uint8_t mode,float speed,
                     float vx,float vy,float wx,float wy,float wz) {
    const CtrlState state={.params=&ctrl_trial_config,.reference_speed=speed};
    const CtrlTaskCommand task={.mode_request=mode,.yaw_rate_ref_rad_s=.25f};
    const float roll=tilted ? .13f : 0, pitch=tilted ? -.17f : 0;
    const CtrlTickInput input={.imu.baseline_roll_pitch_rad={roll,pitch}};
    CtrlFrameWorkspace frame={.body={.valid=CTRL_BODY_GROUND_NORMAL|CTRL_BODY_V|CTRL_BODY_RP|CTRL_BODY_OMEGA,
        .ground_n_w={0,0,1}},.plan={.load_alpha={1,1,1,1}}};
    const float cp=cosf(pitch),sp=sinf(pitch), cr=cosf(roll),sr=sinf(roll);
    const float vertical_y[3]={sp*sr,cr,cp*sr};
    const float vertical_z[3]={sp*cr,-sr,cp*cr};
    float (*R)[3]=frame.body.r_wb;
    R[0][0]=cp*c; R[1][0]=cp*s; R[2][0]=-sp;
    R[0][1]=c*vertical_y[0]-s*vertical_y[1];
    R[1][1]=s*vertical_y[0]+c*vertical_y[1]; R[2][1]=vertical_y[2];
    R[0][2]=c*vertical_z[0]-s*vertical_z[1];
    R[1][2]=s*vertical_z[0]+c*vertical_z[1]; R[2][2]=vertical_z[2];
    rotate(c,s,vx,vy,frame.body.com_vel_w_m_s);
    rotate(c,s,wx,wy,frame.body.omega_w_rad_s);
    frame.body.omega_w_rad_s[2]=wz;
    if (!ctrl_allocate(&state,&input,&task,&frame,.002f)) exit(EXIT_FAILURE);
    float force[2],moment[2];
    const int trot=mode==CTRL_MODE_TROT;
    const CtrlGaitConfig *g=&ctrl_trial_config.gait;
    const float forward=trot ? g->trot_forward_kd_n_s_per_m : ctrl_trial_config.kd_lin_n_s_per_m[0];
    const float rp=ctrl_trial_config.stand_roll_kp_nm_per_rad;
    const float rd=ctrl_trial_config.stand_roll_kd_nm_s_per_rad;
    const float kp=trot ? g->trot_pitch_kp_nm_per_rad : ctrl_trial_config.kp_rot_nm_per_rad[1];
    const float kd=trot ? g->trot_pitch_kd_nm_s_per_rad : ctrl_trial_config.kd_rot_nm_s_per_rad[1];
    const float yaw=trot ? g->trot_yaw_kd_nm_s_per_rad : ctrl_trial_config.kd_rot_nm_s_per_rad[2];
    rotate(c,s,forward*(speed-vx),-10*vy,force);
    rotate(c,s,-rp*roll-rd*wx,-kp*pitch-kd*wy,moment);
    const float *w=frame.support.desired.fm;
    expect(w[0],force[0]); expect(w[1],force[1]);
    expect(w[3],moment[0]); expect(w[4],moment[1]); expect(w[5],yaw*(.25f-wz));
    printf("mode=%u yaw=%+.0f speed=%+.2f tilt=%d Fxy=(%.6f,%.6f) M=(%.6f,%.6f,%.6f)\n",
           mode,atan2(s,c)*180/acos(-1),(double)speed,tilted,
           (double)w[0],(double)w[1],(double)w[3],(double)w[4],(double)w[5]);
}

static void vertical_relief(void) {
    const CtrlState state={.params=&ctrl_trial_config};
    const CtrlTickInput input={0};
    CtrlFrameWorkspace frame={.body={.valid=CTRL_BODY_GROUND_NORMAL,
        .r_wb={{1,0,0},{0,1,0},{0,0,1}},.ground_n_w={0,0,1}},
        .posture_active=1,.support_blend=1};
    CtrlTaskCommand task={.mode_request=CTRL_MODE_TROT};
    const float weight=ctrl_trial_config.mass_kg*ctrl_trial_config.gravity_m_s2;
    const float relief=ctrl_trial_config.gait.trot_support_relief_n;
    for (unsigned n=2;n<=4;++n) {
        for (unsigned l=0;l<4;++l) frame.plan.load_alpha[l]=l<n ? 1 : 0;
        if (!ctrl_allocate(&state,&input,&task,&frame,.002f)) exit(EXIT_FAILURE);
        expect(frame.support.desired.fm[2],weight-relief*(4-n)*.5f);
        for (unsigned l=0;l<4;++l)
            expect(frame.qp.hi[6*l+1],l<n ? ctrl_trial_config.normal_cap_n[l] : 0);
    }
    task.mode_request=CTRL_MODE_STAND;
    frame.plan.load_alpha[0]=0;
    frame.plan.load_alpha[1]=0;
    if (!ctrl_allocate(&state,&input,&task,&frame,.002f)) exit(EXIT_FAILURE);
    expect(frame.support.desired.fm[2],weight);
}

int main(void) {
    vertical_relief();
    const float rotations[][2]={{1,0},{0,1},{0,-1},{-1,0},{.6f,.8f}};
    for (unsigned i=0;i<sizeof rotations/sizeof rotations[0];++i) {
        const float c=rotations[i][0],s=rotations[i][1];
        for (int sign=-1;sign<=1;sign+=2) {
            evaluate(c,s,0,CTRL_MODE_TROT,.4f*sign,0,0,0,0,0);
            evaluate(c,s,1,CTRL_MODE_TROT,.4f*sign,.11f,-.07f,.4f,-.6f,.3f);
        }
        evaluate(c,s,0,CTRL_MODE_STAND,0,0,0,1,0,0);
        evaluate(c,s,0,CTRL_MODE_STAND,0,0,0,0,1,0);
        evaluate(c,s,1,CTRL_MODE_STAND,0,.1f,-.09f,.35f,-.41f,.6f);
    }
}
