#include "ctrl_internal.h"

/* Modulate the next step using dimensionless current pressure. Only apply
 * accepted n-1 effort. Missing body feedback or effort joins the high-pressure
 * case until the next update, rather than looking like a perfect sample. */
void ctrl_adapt(CtrlState *s,const CtrlTickInput *in,const CtrlFrameWorkspace *f,uint8_t loaded) {
    const uint64_t now=in->time.entry_us;
    if (s->adapt_us && now-s->adapt_us<20000) return;
    const float dt=s->adapt_us ? fminf((now-s->adapt_us)*1e-6f,.05f) : .02f;
    s->adapt_us=now;
    const CtrlConfig *p=s->params;
    const CtrlGaitConfig *c=&p->gait;
    const CtrlBodyState *b=&f->body;
    const unsigned body_bits=CTRL_BODY_V|CTRL_BODY_HEIGHT|CTRL_BODY_RP|CTRL_BODY_OMEGA;
    const int body=(b->valid&body_bits)==body_bits;
    const CtrlActuatorFeedback *act=&in->previous_actuation;
    unsigned accepted=0;
    float utilization=0;
    if (in->time.tick_id-act->requested_for_tick==1 && ctrl_age(&act->stamp,now,p->max_tick_gap_us))
        for (unsigned j=0;j<8;++j) if ((act->axis_flags[j]&CTRL_ACT_ACCEPTED_BY_APP) &&
                isfinite(act->tau_q_accepted_nm[j])) {
            const float tau=act->tau_q_accepted_nm[j];
            float limit=tau>=0 ? in->effort_q.tau_hi_q_nm[j] : -in->effort_q.tau_lo_q_nm[j];
            utilization=fmaxf(utilization,limit>0 ? fabsf(tau)/limit : 1.0f);
            accepted|=1u<<j;
        }
    const float roll=in->imu.baseline_roll_pitch_rad[0],pitch=in->imu.baseline_roll_pitch_rad[1];
    const float rate=sqrtf(ctrl_dot3(b->omega_w_rad_s,b->omega_w_rad_s));
    const float tilt=body ? fmaxf(hypotf(roll,pitch)/.35f,rate/2) : 1;
    const float actual=body ? b->com_vel_w_m_s[0]*b->r_wb[0][0]+b->com_vel_w_m_s[1]*b->r_wb[1][0] : 0;
    const float error=body ? fabsf(actual-s->reference_speed)/c->speed_max_m_s : 1;
    float wrench=.65f;
    if (s->prev_support.valid && now-s->prev_support.approved_us<=p->max_guard_age_us) {
        const float *residual=s->prev_support.residual.fm;
        wrench=fmaxf(fabsf(residual[2])/p->support_fz_error_n,
                     hypotf(residual[3],residual[4])/p->support_roll_pitch_error_nm);
    }
    unsigned unsteady=0;
    for (unsigned l=0;l<4;++l)
        if ((loaded&(1u<<l)) && !(f->contact[l].asserted_bits&CTRL_CONTACT_STATIC))
            ++unsteady;
    const float contact=loaded ? .25f*unsteady : 1;
    const unsigned support=s->diagonal==0 ? 0x6 : 0x9;
    float cap=0;
    for (unsigned l=0;l<4;++l)
        if (loaded&support&(1u<<l)) cap+=p->normal_cap_n[l];
    const float capacity=cap>0 ? ctrl_clamp((p->mass_kg*p->gravity_m_s2/cap-.75f)*2.5f,0,1) : 1;
    float pressure=fmaxf(fmaxf(tilt,error),fmaxf(wrench,contact));
    pressure=fmaxf(pressure,capacity);
    pressure=fmaxf(pressure,accepted==255 ? ctrl_clamp((utilization-.5f)*2,0,1) : .65f);
    pressure=ctrl_clamp(fmaxf(pressure,s->contact_pressure),0,1);
    s->contact_pressure=fmaxf(0,s->contact_pressure-dt*.7f);
    s->terrain_adjust_m*=1-fminf(.5f,dt*.5f);
    const float smoothing=dt/(dt+.1f);
    s->motion_pressure+=smoothing*(pressure-s->motion_pressure);
    const float rho=s->motion_pressure;
    const float ratio=ctrl_clamp(fabsf(s->reference_speed)/c->speed_max_m_s,0,1);
    float target[5];
    target[0]=ctrl_clamp(c->cadence_lo_hz+(c->cadence_hi_hz-c->cadence_lo_hz)*ratio-.60f*rho,
                         c->cadence_lo_hz,c->cadence_hi_hz);
    const float nominal_duty=c->duty_lo01+(c->duty_hi01-c->duty_lo01)*(.50f-.32f*ratio);
    target[1]=ctrl_clamp(nominal_duty+.09f*rho,
                         c->duty_lo01,c->duty_hi01);
    /* Stretching stance must keep useful swing time. */
    target[0]=fminf(target[0],(1-target[1])/.16f);
    const float speed=s->reference_speed*(1-.65f*rho);
    target[2]=ctrl_clamp(speed*target[1]/target[0],-c->step_max_m,c->step_max_m);
    const float height=c->swing_height_lo_m+(c->swing_height_hi_m-c->swing_height_lo_m)*ratio;
    target[3]=ctrl_clamp(height*(1-.35f*rho)+s->terrain_adjust_m,c->swing_height_lo_m,c->swing_height_hi_m);
    /* Step is signed body travel during nominal stance. Placement is
     * forward hip-relative x, with a positive braking term when too fast. */
    target[4]=ctrl_clamp(.5f*target[2]+(body ? .065f*(actual-speed) : 0),
                         -c->step_max_m,c->step_max_m);
    const float rate_limit[5]={1.8f,.20f,.20f,.07f,.22f};
    for (unsigned j=0;j<5;++j) {
        float diff=target[j]-s->adaptation[j];
        s->adaptation[j]=s->adaptation_initialized ? s->adaptation[j]+
             ctrl_clamp(smoothing*diff,-dt*rate_limit[j],dt*rate_limit[j]) : target[j];
    }
    s->adaptation_initialized=1;
    s->adaptation_ready=body;
}
