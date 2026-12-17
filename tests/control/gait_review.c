#include "ctrl_internal.h"
#include "ctrl_trial_config.h"
#include <assert.h>
#include <inttypes.h>
#include <stdio.h>
#include <string.h>
static CtrlState s;
static CtrlFrameWorkspace f;
static CtrlTickInput in;
static CtrlConfig cfg;
static void setup(int fixed){
 memset(&s,0,sizeof(s)); memset(&f,0,sizeof(f)); memset(&in,0,sizeof(in));
 cfg=ctrl_trial_config;
 if(!fixed) cfg.gait.adapt_mask=CTRL_ADAPT_ALL;
 assert(ctrl_config_valid(&cfg));
 s.params=&cfg;
 s.active_mode=CTRL_MODE_TROT; s.stage=CTRL_STAGE_TROT;
 s.in_flight=1; s.phase_entry_us[0]=100000;
 s.leg_phase[0]=s.leg_phase[3]=CTRL_PHASE_SWING;
 s.active_gait_param[0]=1.65f;s.active_gait_param[1]=.69f;s.active_gait_param[3]=.025f;
 for(int l=0;l<4;l++){
  s.swing_start_l_xz_m[l][1]=s.swing_goal_l_xz_m[l][1]=.27f;
  f.foot[l].p_l_xz_m[1]=.27f;
 }
 f.body.valid=CTRL_BODY_HEIGHT|CTRL_BODY_V|CTRL_BODY_RP|CTRL_BODY_OMEGA|CTRL_BODY_GROUND_NORMAL;
 f.body.r_wb[0][0]=f.body.r_wb[1][1]=f.body.r_wb[2][2]=1;
 f.body.ground_n_w[2]=1; f.body.height_over_support_m=.285f;
 in.task.mode_request=CTRL_MODE_TROT;in.safety.rc_fresh=1;
}
static int step(const char *tag,uint64_t now,unsigned loads,unsigned touch,unsigned air){
 in.time.entry_us=now;memset(&f.plan,0,sizeof(f.plan));
 for(int l=0;l<4;l++){
  unsigned bit=1u<<l; CtrlContactEstimate *c=&f.contact[l];memset(c,0,sizeof(*c));
  if(loads&bit){c->known_bits|=CTRL_CONTACT_LOAD;c->asserted_bits|=CTRL_CONTACT_LOAD;c->obs_us[1]=now;c->normal_proxy_n=20;}
  if((touch|air)&bit)c->known_bits|=CTRL_CONTACT_TOUCH;
  if(touch&bit){c->asserted_bits|=CTRL_CONTACT_TOUCH;c->confidence[0]=.9f;}
 }
 int ok=ctrl_gait(&s,&in,&in.task,&f,.002f);
 printf("%s,%"PRIu64",%x,%x,%x,%u,%u,%u,%u,%x,%x,%.9f,%.9f,%x\n",tag,now,loads,touch,air,ok,s.leg_phase[0],s.in_flight,s.diagonal,
  f.plan.planned_mask,f.plan.admitted_mask,f.plan.load_alpha[0],f.plan.load_alpha[3],f.plan.liftoff_block_bits);
 return ok;
}
/* R07 nominal seed 73 at 12 s. Pose, joint observations and desired
 * wrench are from the independent Gate 2 reversal recording. */
static void capacity_witness(float yaw) {
 setup(1);
 cfg.gait.flight_drop_m=.024f;
 const float q[8]={-0.695645332f,0.817307234f,-0.634616733f,0.867959857f,-0.631841898f,0.864269733f,-0.68484354f,0.827042818f};
 const float dq[8]={-0.000949595589f,0.00974490494f,-0.00857895892f,-6.02522705e-05f,-0.00121202751f,0.0106936656f,-0.0187835917f,-0.00402862346f};
 const float roll=0.0011500899f,pitch=-9.57339362e-05f;
 const float des_fz=131.280655f,des_mx=-0.0113434456f,des_my=-0.131634697f;
 const float measured_yaw=1.57035077f;
 const float des_roll=cosf(measured_yaw)*des_mx+sinf(measured_yaw)*des_my;
 const float des_pitch=-sinf(measured_yaw)*des_mx+cosf(measured_yaw)*des_my;
 const float cr=cosf(roll),sr=sinf(roll),cp=cosf(pitch),sp=sinf(pitch),cy=cosf(yaw),sy=sinf(yaw);
 const float rotation[3][3]={{cy*cp,cy*sp*sr-sy*cr,cy*sp*cr+sy*sr},
                           {sy*cp,sy*sp*sr+cy*cr,sy*sp*cr-cy*sr},{-sp,cp*sr,cp*cr}};
 memcpy(f.body.r_wb,rotation,sizeof rotation);
 in.imu.baseline_roll_pitch_rad[0]=roll;
 in.imu.baseline_roll_pitch_rad[1]=pitch;
 const float wx=(-des_roll-cfg.stand_roll_kp_nm_per_rad*roll)/cfg.stand_roll_kd_nm_s_per_rad;
 const float wy=(-des_pitch-cfg.gait.trot_pitch_kp_nm_per_rad*pitch)/cfg.gait.trot_pitch_kd_nm_s_per_rad;
 f.body.omega_w_rad_s[0]=cy*wx-sy*wy;
 f.body.omega_w_rad_s[1]=sy*wx+cy*wy;
 in.task.height_valid=1;
 in.task.height_ref_m=.36f;
 f.body.height_over_support_m=.36f-(des_fz-cfg.mass_kg*cfg.gravity_m_s2)/cfg.stand_height_kp_n_per_m;
 for (unsigned l=0;l<4;++l) {
  const leg_geom_t g=ctrl_geometry(&cfg,l);
  CtrlFootState *foot=&f.foot[l];
  assert(!leg_fk(&g,q[2*l],q[2*l+1],foot->p_l_xz_m));
  leg_jacobian(&g,q[2*l],q[2*l+1],foot->j_l_m_per_rad);
  const float local[3]={cfg.hip_b_m[l][0]+foot->p_l_xz_m[0],cfg.hip_b_m[l][1],-foot->p_l_xz_m[1]};
  ctrl_rotate(f.body.r_wb,local,foot->r_from_com_w_m);
  for (unsigned i=2*l;i<2*l+2;++i) {
   f.joint.dq_rad_s[i]=dq[i];
   in.effort_q.tau_lo_q_nm[i]=-8;
   in.effort_q.tau_hi_q_nm[i]=8;
  }
 }
 assert(ctrl_support_capacity(&s,&in,&in.task,&f,6));
 cfg.normal_cap_n[1]=cfg.normal_cap_n[2]=40;
 assert(!ctrl_support_capacity(&s,&in,&in.task,&f,6));
}

int main(void){
 capacity_witness(1.57f);
 capacity_witness(0);
 puts("case,time_us,load,touch,air,ok,phase_lf,flight,diagonal,planned,admitted,alpha_lf,alpha_rb,reason");
 setup(1); assert(step("with_touch",102000,6,6,9)); assert(step("with_touch",223000,6,15,0));assert(s.leg_phase[0]==CTRL_PHASE_LOADING);
 assert(step("with_touch",231000,7,15,0));assert(step("with_touch",241000,7,15,0));
 assert(f.plan.admitted_mask==7 && f.plan.load_alpha[0]>0 && f.plan.load_alpha[3]==0);
 assert(step("with_touch",320000,15,15,0));assert(step("with_touch",386000,15,15,0));
 assert(!s.in_flight && s.diagonal==1);
 setup(1);assert(step("no_touch",102000,6,6,9));assert(step("no_touch",223000,6,6,9));assert(s.leg_phase[0]==CTRL_PHASE_SWING);
 assert(step("no_touch",289000,6,6,9));assert(s.leg_phase[0]==CTRL_PHASE_SEARCH);
 assert(!step("no_touch",450000,6,6,9));assert(f.plan.liftoff_block_bits==CTRL_REASON_SEARCH);
 setup(0);assert(step("adaptive",102000,6,6,9));assert(step("adaptive",223000,6,15,0));assert(s.leg_phase[0]==CTRL_PHASE_LOADING);
 assert(step("adaptive",231000,7,15,0));assert(step("adaptive",241000,7,15,0));assert(f.plan.admitted_mask==7 && f.plan.load_alpha[0]>0);
 /* Counterexample: two fresh load predicates alternate within their
  * hold windows, but never occur in the same tick. Physically synthetic. */
 setup(1);assert(step("alternate_prime",102000,6,6,9));
 assert(step("alternate_prime",223000,6,15,0));
 assert(step("alternate_prime",231000,7,15,0));
 assert(step("alternate_prime",251000,14,15,0));
 assert(s.load_started);
 const uint64_t deadline=223000u+cfg.gait.search_max_us+2u*cfg.gait.load_us;
 for(uint64_t now=271000;now<deadline;now+=2000){
  const unsigned tick=(unsigned)((now-271000u)/2000);
  if(tick==30) in.task.mode_request=CTRL_MODE_STAND;
  assert(step(tick<30?"alternate_load":"alternate_stop",now,(tick/10)%2?14:7,15,0));
  assert(f.plan.admitted_mask==15 && s.in_flight && s.leg_phase[0]==CTRL_PHASE_LOADING);
 }
 assert(!step("alternate_timeout",deadline,7,15,0));
 assert(f.plan.liftoff_block_bits==CTRL_REASON_SUPPORT);
 return 0;
}
