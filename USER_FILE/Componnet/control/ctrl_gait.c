#include "ctrl_internal.h"
#include <string.h>

static uint8_t diagonal_mask(unsigned diagonal) {
    return diagonal==0 ? 0x9 : 0x6;
}

static float approach(float x,float goal,float delta) {
    return x+ctrl_clamp(goal-x,-delta,delta);
}

static float depth_on_plane(const CtrlState *s,const CtrlFrameWorkspace *f,unsigned leg,float local_x) {
    const CtrlConfig *p=s->params;
    const CtrlBodyState *b=&f->body;
    float from_hip[3],hip_w[3],up_w[3];
    for (unsigned i=0;i<3;++i) {
        from_hip[i]=p->hip_b_m[leg][i]-p->com_from_b_m[i];
        up_w[i]=b->r_wb[i][2];
    }
    from_hip[0]+=p->leg_x_sign[leg]*local_x;
    ctrl_rotate(b->r_wb,from_hip,hip_w);
    const float projection=ctrl_dot3(up_w,b->ground_n_w);
    return (b->height_over_support_m+ctrl_dot3(hip_w,b->ground_n_w))/fmaxf(projection,.7f);
}

static void reference(const CtrlState *s,unsigned leg,float t,float length,float lift,CtrlSwingRef *ref) {
    float u=ctrl_clamp(t/length,0,1),u2=u*u,u3=u2*u;
    for (unsigned j=0;j<2;++j) {
        float a=s->swing_start_l_xz_m[leg][j],b=s->swing_goal_l_xz_m[leg][j];
        float v=s->swing_start_v_l_xz_m_s[leg][j];
        ref->p_ref_l_xz_m[j]=(2*u3-3*u2+1)*a+(-2*u3+3*u2)*b+(u3-2*u2+u)*length*v;
        ref->v_ref_l_xz_m_s[j]=((6*u2-6*u)*(a-b))/length+(3*u2-4*u+1)*v;
    }
    const float hump=16*u2*(1-u)*(1-u);
    ref->p_ref_l_xz_m[1]-=lift*hump;
    ref->v_ref_l_xz_m_s[1]-=lift*32*u*(1-u)*(1-2*u)/length;
    ref->p_valid=ref->v_valid=1;
}

static void begin_loading(CtrlState *s,const CtrlFrameWorkspace *f,uint64_t now,uint8_t mask) {
    for (unsigned l=0;l<4;++l) if (mask&(1u<<l)) {
        const CtrlSwingRef *ref=&f->plan.swing[l];
        s->leg_phase[l]=CTRL_PHASE_LOADING;
        s->landing_probe_m[l]=0;
        memcpy(s->swing_start_l_xz_m[l],ref->p_ref_l_xz_m,sizeof(ref->p_ref_l_xz_m));
        memcpy(s->swing_start_v_l_xz_m_s[l],ref->v_ref_l_xz_m_s,sizeof(ref->v_ref_l_xz_m_s));
        for (unsigned j=0;j<2;++j)
            s->swing_goal_l_xz_m[l][j]=ref->p_ref_l_xz_m[j]+0.5f*ref->v_ref_l_xz_m_s[j]*s->params->gait.load_us*1e-6f;
        /* A touch indication can arrive while the pad only brushes the
         * surface. Seat it before expecting two independent loaded pairs. */
        if (f->contact[l].normal_proxy_n<s->params->contact.load_min_n+3)
            s->swing_goal_l_xz_m[l][1]+=.012f;
    }
    s->phase_entry_us[s->diagonal]=now;
    s->load_started=0;
}

static int begin_unloading(CtrlState *s,const CtrlTaskCommand *task,const CtrlFrameWorkspace *f,uint8_t mask,uint64_t now) {
    const CtrlConfig *p=s->params;
    const CtrlGaitConfig *cfg=&p->gait;
    const float cadence=f->plan.candidate[0],duty=f->plan.candidate[1];
    const float stride=f->plan.candidate[2],lift=f->plan.candidate[3];
    const float length=(1-duty)/cadence;
    if (!(cadence>0 && duty>.5f && length>=.16f)) return 0;
    float placement_sum=0;
    for (unsigned l=0;l<4;++l) if (mask&(1u<<l)) {
        const float *foot=f->foot[l].p_l_xz_m;
        leg_geom_t g=ctrl_geometry(p,l);
        float a,b;
        s->swing_start_l_xz_m[l][0]=foot[0];
        s->swing_start_l_xz_m[l][1]=foot[1];
        s->swing_start_v_l_xz_m_s[l][0]=s->swing_start_v_l_xz_m_s[l][1]=0;
        /* A retreat needs additional rearward travel to unload the front
         * contact before the sagittal support impulse grows. */
        const float retreat=cfg->retreat_placement_limit_m*
                            ctrl_clamp(-s->reference_speed/.035f,0,1);
        const float placement=ctrl_clamp(f->plan.candidate[4]-retreat-
            .31f*task->yaw_rate_ref_rad_s*p->hip_b_m[l][1],-cfg->step_max_m,cfg->step_max_m);
        placement_sum+=placement;
        s->swing_goal_l_xz_m[l][0]=placement*p->leg_x_sign[l];
        s->swing_goal_l_xz_m[l][1]=foot[1];
        float top[2]={0.5f*(foot[0]+s->swing_goal_l_xz_m[l][0]),foot[1]-lift};
        if (leg_ik(&g,s->swing_goal_l_xz_m[l],&a,&b) || leg_ik(&g,top,&a,&b)) return 0;
        /* Finite-horizon screening at the present measured configuration.
         * The authoritative solve still uses feedback at the execution tick. */
        for (unsigned i=0;i<5;++i) {
            CtrlSwingRef ref;
            CtrlSwingJointRef joint;
            float tau[2];
            reference(s,l,length*.25f*i,length,lift,&ref);
            if (!ctrl_swing(p,l,p->nominal_dt_s,&f->joint,&ref,&joint,tau) ||
                joint.dls_used || joint.limited) return 0;
        }
    }
    s->active_gait_param[0]=cadence;
    s->active_gait_param[1]=duty;
    s->active_gait_param[2]=stride;
    s->active_gait_param[3]=lift;
    s->active_placement_m=.5f*placement_sum;
    s->phase_entry_us[s->diagonal]=now;
    s->unloading=1;
    return 1;
}

int ctrl_gait(CtrlState *s,const CtrlTickInput *in,const CtrlTaskCommand *task,CtrlFrameWorkspace *f,float dt) {
    CtrlGaitPlan *p=&f->plan;
    const CtrlGaitConfig *cfg=&s->params->gait;
    uint64_t now=in->time.entry_us;
    uint8_t loaded=0, measured_load=0, touch=0,air=0;
    for (unsigned l=0;l<4;++l) {
        const CtrlContactEstimate *e=&f->contact[l];
        if (e->asserted_bits&CTRL_CONTACT_LOAD) {
            loaded|=(uint8_t)(1u<<l);
            measured_load|=(uint8_t)(1u<<l);
            s->loaded_obs_us[l]=e->obs_us[1];
        } else if (s->active_mode==CTRL_MODE_TROT &&
                   (s->leg_phase[l]==CTRL_PHASE_STANCE || s->leg_phase[l]==CTRL_PHASE_LOADING) &&
                   (e->asserted_bits&CTRL_CONTACT_TOUCH) && s->loaded_obs_us[l] &&
                   now-s->loaded_obs_us[l]<=65000) {
            /* Low-rate Iq can lose one pair during weight transfer. A
             * near-plane foot can retain support only until that pair ages. */
            loaded|=(uint8_t)(1u<<l);
        }
        if ((e->asserted_bits&CTRL_CONTACT_TOUCH) && e->confidence[0]>=s->params->contact.touch_on_conf)
            touch|=(uint8_t)(1u<<l);
        if ((e->known_bits&CTRL_CONTACT_TOUCH) && !(e->asserted_bits&CTRL_CONTACT_TOUCH))
            air|=(uint8_t)(1u<<l);
        p->load_alpha[l]=1;
    }
    p->trusted_mask=loaded;
    const int trot=task->mode_request==CTRL_MODE_TROT && !s->failing && in->safety.rc_fresh;
    float speed=0;
    if (trot) {
        const float share=1-.35f*ctrl_clamp(fabsf(task->yaw_rate_ref_rad_s)/cfg->trot_yaw_max_rad_s,0,1);
        const float forward=cfg->trot_forward_max_m_s*share;
        const float reverse=cfg->trot_reverse_max_m_s*share;
        speed=ctrl_clamp(task->vx_ref_m_s,-reverse,forward);
    }
    const float next=s->reference_speed*speed<0 ? 0 : speed;
    s->reference_speed=approach(s->reference_speed,next,dt*cfg->speed_slew_m_s2);
    if (cfg->adapt_mask) ctrl_adapt(s,in,f,loaded);
    const unsigned motion_observations=CTRL_BODY_HEIGHT|CTRL_BODY_V|CTRL_BODY_RP|CTRL_BODY_OMEGA;
    s->adaptation_ready=(f->body.valid&motion_observations)==motion_observations;
    const unsigned adapt=s->adaptation_initialized ? cfg->adapt_mask : 0;
    p->candidate[0]=(adapt&CTRL_ADAPT_TIMING) ? s->adaptation[0] : cfg->fixed_cadence_hz;
    p->candidate[1]=(adapt&CTRL_ADAPT_TIMING) ? s->adaptation[1] : cfg->fixed_duty01;
    /* Advance the retreat landing by the velocity already scheduled
     * during unload. The solver still uses the slewed current reference. */
    const float placement_speed=s->reference_speed<0 ?
        approach(s->reference_speed,speed,cfg->speed_slew_m_s2*cfg->unload_us*1e-6f) : s->reference_speed;
    p->candidate[2]=(adapt&CTRL_ADAPT_PLACEMENT) ? s->adaptation[2] : placement_speed*cfg->stride_time_s;
    p->candidate[3]=(adapt&CTRL_ADAPT_CLEARANCE) ? s->adaptation[3] : cfg->fixed_lift_m;
    const float vx=f->body.r_wb[0][0]*f->body.com_vel_w_m_s[0]+
                   f->body.r_wb[1][0]*f->body.com_vel_w_m_s[1];
    p->candidate[4]=cfg->placement_bias_m+((adapt&CTRL_ADAPT_PLACEMENT) ? s->adaptation[4] :
        .5f*p->candidate[2]+cfg->placement_feedback_s*(vx-s->reference_speed));
    p->adaptation_valid=s->adaptation_ready;
    p->motion_pressure=s->motion_pressure;
    const uint8_t mask=diagonal_mask(s->diagonal), support=0xf^mask;
    uint64_t elapsed=now-s->phase_entry_us[s->diagonal];
    const int scheduled=now>=s->swing_not_before_us;
    if (s->unloading)
        for (unsigned l=0;l<4;++l) if (mask&(1u<<l)) reference(s,l,0,1,0,&p->swing[l]);
    const int ready_to_start= s->active_mode==CTRL_MODE_TROT ||
        (fabsf(in->imu.baseline_roll_pitch_rad[0])<.028f &&
         fabsf(in->imu.baseline_roll_pitch_rad[1])<.028f &&
         ctrl_dot3(f->body.omega_w_rad_s,f->body.omega_w_rad_s)<.04f &&
         ctrl_dot3(f->body.com_vel_w_m_s,f->body.com_vel_w_m_s)<.0036f);
    const float pitch_rate=-f->body.r_wb[1][0]*f->body.omega_w_rad_s[0]+
                            f->body.r_wb[0][0]*f->body.omega_w_rad_s[1];
    const int speed_ready=fabsf(vx-s->reference_speed)<.115f;
    const int pitch_ready=fabsf(in->imu.baseline_roll_pitch_rad[1]+.05f*pitch_rate-.008f)<.037f;
    const int recovered=s->unloading || (speed_ready && pitch_ready);
    const int load_ready=(loaded&support)==support && (s->unloading || loaded==0xf);
    const int capacity=trot && ready_to_start && s->adaptation_ready && !s->in_flight &&
                       load_ready && ctrl_support_capacity(s,in,task,f,support);
    if (trot && !s->in_flight && !s->unloading) {
        const int tested=ready_to_start && s->adaptation_ready && load_ready;
        p->preparation_blocks=(uint8_t)((scheduled ? 0 : 1) | (ready_to_start ? 0 : 2) |
            (s->adaptation_ready ? 0 : 4) | (load_ready ? 0 : 8) |
            ((tested && !capacity) ? 16 : 0) | (speed_ready ? 0 : 32) | (pitch_ready ? 0 : 64));
    }
    const int acquiring=s->in_flight && s->leg_phase[(mask&1u) ? 0 : 1]!=CTRL_PHASE_SWING;
    if ((s->in_flight || s->unloading) && (loaded&support)!=support &&
        !((acquiring || s->unloading) && ((loaded&6)==6 || (loaded&9)==9))) {
        p->liftoff_block_bits=CTRL_REASON_SUPPORT;
        return 0;
    }
    if (!s->in_flight && !s->unloading && capacity && scheduled && recovered) {
        if (!begin_unloading(s,task,f,mask,now)) {
            p->liftoff_block_bits=CTRL_REASON_SWING;
            s->contact_pressure=fmaxf(.5f,s->contact_pressure);
        }
        elapsed=0;
    } else if (!s->in_flight && trot) {
        if (!capacity) p->liftoff_block_bits=CTRL_REASON_CAPACITY;
        else if (!recovered) p->liftoff_block_bits=CTRL_REASON_RECOVERY;
    }
    p->liftoff_admitted=s->unloading==1 && capacity;
    if (s->unloading) {
        float remaining=ctrl_clamp(1-(float)elapsed/(float)cfg->unload_us,0,1);
        float alpha=ctrl_smooth(remaining);
        if (!capacity && s->unloading==1) {
            s->unloading=2;
            s->contact_pressure=fmaxf(.65f,s->contact_pressure);
            s->phase_entry_us[s->diagonal]=now-(uint64_t)(remaining*cfg->unload_us);
        }
        if (s->unloading==2)
            alpha=ctrl_smooth((float)(now-s->phase_entry_us[s->diagonal])/(float)cfg->unload_us);
        for (unsigned l=0;l<4;++l) if (mask&(1u<<l)) {
            p->load_alpha[l]=alpha;
            reference(s,l,0,1,0,&p->swing[l]);
        }
        if (s->unloading==2 && alpha>=1) s->unloading=0;
        if (s->unloading==1 && alpha<=0) {
            s->unloading=0;
            s->in_flight=1;
            s->left_ground_mask=0;
            if (s->last_liftoff_us) {
                const float interval=(now-s->last_liftoff_us)*1e-6f;
                if (interval<2.5f)
                    s->measured_half_period_s=s->measured_half_period_s>0 ?
                        .75f*s->measured_half_period_s+.25f*interval : interval;
                else s->measured_half_period_s=0;
            }
            s->last_liftoff_us=now;
            s->phase_entry_us[s->diagonal]=now;
            /* Nominal diagonal liftoffs are half a cycle apart. Preparation
             * may start one unload interval earlier. Contact gates can only
             * delay the schedule; they cannot shorten the preceding step. */
            const float gap=500000.0f/s->active_gait_param[0]-cfg->unload_us;
            s->swing_not_before_us=now+(uint64_t)fmaxf(0,gap);
            for (unsigned l=0;l<4;++l) if(mask&(1u<<l)) {
                s->leg_phase[l]=CTRL_PHASE_SWING;
                s->touchdown_us[l]=0;
            }
            elapsed=0;
        }
    }
    if (s->in_flight) {
        s->left_ground_mask|=air&mask;
        unsigned first=(mask&1u) ? 0u : 1u;
        const unsigned phase=s->leg_phase[first];
        const float length=(1-s->active_gait_param[1])/s->active_gait_param[0];
        const float t=elapsed*1e-6f;
        if (phase==CTRL_PHASE_LOADING && !s->load_started && (loaded&mask)==mask) {
            s->load_started=1;
            s->load_since_us=now;
        }
        const uint64_t ramp=s->load_started ? now-s->load_since_us : 0;
        for (unsigned l=0;l<4;++l) if (mask&(1u<<l)) {
            p->phase01[l]=ctrl_clamp(t/length,0,1);
            p->load_alpha[l]=0;
            if (phase==CTRL_PHASE_SWING) {
                reference(s,l,t,length,s->active_gait_param[3],&p->swing[l]);
            } else if (phase==CTRL_PHASE_SEARCH) {
                reference(s,l,t,cfg->search_max_us*1e-6f,0,&p->swing[l]);
            } else {
                reference(s,l,t,cfg->load_us*1e-6f,0,&p->swing[l]);
                if (s->load_started) p->load_alpha[l]=ctrl_smooth((float)ramp/cfg->load_us);
                const float previous=s->landing_probe_m[l];
                if (!(measured_load&(1u<<l)) && elapsed>=cfg->load_us)
                    s->landing_probe_m[l]=fminf(previous+dt*.15f,.024f);
                p->swing[l].p_ref_l_xz_m[1]+=s->landing_probe_m[l];
                p->swing[l].v_ref_l_xz_m_s[1]+=(s->landing_probe_m[l]-previous)/dt;
            }
        }
        if (phase!=CTRL_PHASE_SWING || t>=.55f*length) {
            for (unsigned l=0;l<4;++l) if (mask&(1u<<l)) {
                const unsigned bit=1u<<l;
                if (!(loaded&bit) || !(s->left_ground_mask&bit))
                    s->touchdown_us[l]=0;
                else if (!s->touchdown_us[l])
                    s->touchdown_us[l]=now;
                if (s->touchdown_us[l]) {
                    const float fraction=(float)(now-s->touchdown_us[l])/cfg->load_us;
                    p->load_alpha[l]=fmaxf(p->load_alpha[l],ctrl_smooth(fraction));
                }
            }
        }
        if (s->left_ground_mask==mask && (phase==CTRL_PHASE_SEARCH ||
            (phase==CTRL_PHASE_SWING && t>=0.5f*length)) && (touch&mask)==mask) {
            s->terrain_adjust_m=ctrl_clamp(s->terrain_adjust_m+
                (phase==CTRL_PHASE_SEARCH ? -.008f : .004f),-.015f,.015f);
            begin_loading(s,f,now,mask);
            if ((loaded&mask)==mask) {
                s->load_started=1;
                s->load_since_us=now;
            }
        } else if (phase==CTRL_PHASE_SWING && t>=length) {
            if (s->left_ground_mask!=mask) {
                p->liftoff_block_bits=CTRL_REASON_LIFTOFF;
                return 0;
            }
            for (unsigned l=0;l<4;++l) if (mask&(1u<<l)) {
                s->leg_phase[l]=CTRL_PHASE_SEARCH;
                memcpy(s->swing_start_l_xz_m[l],p->swing[l].p_ref_l_xz_m,sizeof(p->swing[l].p_ref_l_xz_m));
                memset(s->swing_start_v_l_xz_m_s[l],0,sizeof(s->swing_start_v_l_xz_m_s[l]));
                s->swing_goal_l_xz_m[l][1]+=cfg->search_drop_max_m;
            }
            s->phase_entry_us[s->diagonal]=now;
            s->contact_pressure=fmaxf(.55f,s->contact_pressure);
        } else if (phase==CTRL_PHASE_SEARCH && elapsed>=cfg->search_max_us) {
            p->liftoff_block_bits=CTRL_REASON_SEARCH;
            return 0;
        } else if (phase==CTRL_PHASE_LOADING) {
            const int confirmed=s->load_started && ramp>=cfg->load_us && (measured_load&mask)==mask;
            if (!confirmed && elapsed>=cfg->search_max_us+2u*cfg->load_us) {
                p->liftoff_block_bits=CTRL_REASON_SUPPORT;
                return 0;
            }
            if (confirmed) {
                for (unsigned l=0;l<4;++l) s->leg_phase[l]=CTRL_PHASE_STANCE;
                s->in_flight=0;
                s->diagonal^=1u;
            }
        }
    }
    const int in_transition=s->in_flight || s->unloading;
    p->active_diagonal=in_transition ? s->diagonal : 2u;
    p->planned_mask=s->in_flight && (s->leg_phase[(mask&1u)?0:1]!=CTRL_PHASE_LOADING ||
                                       !s->load_started) ? support : 0xf;
    if (s->in_flight)
        for (unsigned l=0;l<4;++l)
            if (p->load_alpha[l]>0 && (mask&(1u<<l))) p->planned_mask|=(uint8_t)(1u<<l);
    p->admitted_mask=p->planned_mask&loaded;
    /* A third contact can join a confirmed supporting diagonal. */
    if ((p->admitted_mask&6)!=6 && (p->admitted_mask&9)!=9)
        p->admitted_mask=0;
    for (unsigned l=0;l<4;++l) {
        p->leg_phase[l]=s->leg_phase[l];
        if (!(p->admitted_mask&(1u<<l))) {
            p->load_alpha[l]=0;
            if (!p->swing[l].p_valid) {
                p->swing[l]=(CtrlSwingRef){.p_valid=1,.v_valid=1,
                    .p_ref_l_xz_m={f->foot[l].p_l_xz_m[0],f->foot[l].p_l_xz_m[1]}};
                if (s->active_mode==CTRL_MODE_TROT && p->admitted_mask &&
                    (f->body.valid&CTRL_BODY_HEIGHT)) {
                    /* Re-seat a missing stance foot against the plane
                     * estimated from the other grounded legs. */
                    const float x=f->foot[l].p_l_xz_m[0], z=f->foot[l].p_l_xz_m[1];
                    const float reach=depth_on_plane(s,f,l,x)+.008f;
                    p->swing[l].p_ref_l_xz_m[1]=z+ctrl_clamp(reach-z,0,.021f);
                }
            }
        }
    }
    p->cadence_hz=s->active_gait_param[0];
    p->duty01=s->active_gait_param[1];
    p->step_length_m=s->active_gait_param[2];
    p->swing_height_m=s->active_gait_param[3];
    p->active_placement_m=s->active_placement_m;
    /* Finish the last landing and settle before switching VMC gains. */
    const int settling= !trot && s->active_mode==CTRL_MODE_TROT;
    if (settling && p->admitted_mask==15 &&
        ctrl_dot3(f->body.com_vel_w_m_s,f->body.com_vel_w_m_s)<.0049f &&
        ctrl_dot3(f->body.omega_w_rad_s,f->body.omega_w_rad_s)<.09f) {
        if (!s->gait_settle_since_us) s->gait_settle_since_us=now;
    } else s->gait_settle_since_us=0;
    const int settled=!in_transition && s->gait_settle_since_us && now-s->gait_settle_since_us>=70000;
    const int keep_trot=s->active_mode==CTRL_MODE_TROT && (trot || (settling && !settled));
    s->active_mode=in_transition || keep_trot ? CTRL_MODE_TROT : CTRL_MODE_STAND;
    if (s->active_mode==CTRL_MODE_STAND) {
        s->last_liftoff_us=0;
        s->measured_half_period_s=0;
    }
    return p->admitted_mask!=0;
}
