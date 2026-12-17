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
    const float speed_limit=s->reference_speed>=0 ? c->adapt_speed_scale_m_s : c->trot_reverse_max_m_s;
    const float ratio=ctrl_clamp(fabsf(s->reference_speed)/speed_limit,0,1);
    const float nominal_half=.5f/c->fixed_cadence_hz;
    const float observed_half=s->measured_half_period_s>0 ? s->measured_half_period_s : nominal_half;
    const float late=ctrl_clamp((observed_half/nominal_half-1)*.45f,0,1);
    /* Small adjustments around the validated fixed motion avoid moving the
     * next foothold and wrench budget substantially on the same event. */
    float target[5];
    target[0]=ctrl_clamp(c->fixed_cadence_hz+.05f*ratio-.035f*rho-.04f*late,
                         c->cadence_lo_hz,c->cadence_hi_hz);
    target[1]=ctrl_clamp(c->fixed_duty01-.006f*ratio+.005f*rho+.003f*late,
                         c->duty_lo01,c->duty_hi01);
    target[0]=fminf(target[0],(1-target[1])/.16f);
    /* Feed forward measured stance time. A delayed exchange may extend
     * the stance, but only a bounded share is carried into the next step. */
    const float nominal_stance=c->fixed_duty01/c->fixed_cadence_hz;
    const float observed_stance=target[1]/target[0]+.35f*(observed_half-nominal_half);
    const float stride_time=c->stride_time_s*ctrl_clamp(observed_stance/nominal_stance,.96f,1.04f);
    const float speed=s->reference_speed*(1-.05f*rho);
    target[2]=ctrl_clamp(speed*stride_time,-2*c->step_max_m,2*c->step_max_m);
    target[3]=ctrl_clamp(c->fixed_lift_m+.002f*ratio-.002f*rho+.13f*s->terrain_adjust_m,
                         c->swing_height_lo_m,c->swing_height_hi_m);
    target[4]=.5f*target[2]+(body ? c->placement_feedback_s*(actual-speed) : 0);
    const float rate_limit[5]={1.8f,.20f,.20f,.07f,.22f};
    for (unsigned j=0;j<5;++j) {
        float diff=target[j]-s->adaptation[j];
        s->adaptation[j]=s->adaptation_initialized ? s->adaptation[j]+
             ctrl_clamp(smoothing*diff,-dt*rate_limit[j],dt*rate_limit[j]) : target[j];
    }
    s->adaptation_initialized=1;
    s->adaptation_ready=body;
}
