#include "ctrl_internal.h"
#include <string.h>

static uint8_t diagonal_mask(unsigned diagonal) {
    return diagonal==0 ? 0x9 : 0x6;
}

static float approach(float x,float goal,float delta) {
    return x+ctrl_clamp(goal-x,-delta,delta);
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

static void begin_loading(CtrlState *s,const CtrlGaitPlan *plan,uint64_t now,uint8_t mask) {
    for (unsigned l=0;l<4;++l) if (mask&(1u<<l)) {
        const CtrlSwingRef *ref=&plan->swing[l];
        s->leg_phase[l]=CTRL_PHASE_LOADING;
        memcpy(s->swing_start_l_xz_m[l],ref->p_ref_l_xz_m,sizeof(ref->p_ref_l_xz_m));
        memcpy(s->swing_start_v_l_xz_m_s[l],ref->v_ref_l_xz_m_s,sizeof(ref->v_ref_l_xz_m_s));
        for (unsigned j=0;j<2;++j)
            s->swing_goal_l_xz_m[l][j]=ref->p_ref_l_xz_m[j]+0.5f*ref->v_ref_l_xz_m_s[j]*s->params->gait.load_us*1e-6f;
    }
    s->phase_entry_us[s->diagonal]=now;
    s->load_started=0;
}

static int begin_unloading(CtrlState *s,const CtrlTickInput *in,const CtrlFrameWorkspace *f,uint8_t mask,uint64_t now) {
    const CtrlConfig *p=s->params;
    const float cadence=s->adaptation[0], duty=s->adaptation[1];
    const float stride=s->adaptation[2], lift=s->adaptation[3];
    const float length=(1-duty)/cadence;
    if (!(cadence>0 && duty>.5f && length>=.16f)) return 0;
    for (unsigned l=0;l<4;++l) if (mask&(1u<<l)) {
        const float *foot=f->foot[l].p_l_xz_m;
        leg_geom_t g=ctrl_geometry(p,l);
        float a,b;
        s->swing_start_l_xz_m[l][0]=foot[0];
        s->swing_start_l_xz_m[l][1]=foot[1];
        s->swing_start_v_l_xz_m_s[l][0]=s->swing_start_v_l_xz_m_s[l][1]=0;
        s->swing_goal_l_xz_m[l][0]=s->adaptation[4]*p->leg_x_sign[l];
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
            for (unsigned j=0;j<2;++j)
                if (tau[j]<in->effort_q.tau_lo_q_nm[2*l+j] ||
                    tau[j]>in->effort_q.tau_hi_q_nm[2*l+j]) return 0;
        }
    }
    s->active_gait_param[0]=cadence;
    s->active_gait_param[1]=duty;
    s->active_gait_param[2]=stride;
    s->active_gait_param[3]=lift;
    s->active_placement_m=s->adaptation[4];
    s->phase_entry_us[s->diagonal]=now;
    s->unloading=1;
    return 1;
}

int ctrl_gait(CtrlState *s,const CtrlTickInput *in,const CtrlTaskCommand *task,CtrlFrameWorkspace *f,float dt) {
    CtrlGaitPlan *p=&f->plan;
    const CtrlGaitConfig *cfg=&s->params->gait;
    uint64_t now=in->time.entry_us;
    uint8_t loaded=0,touch=0,air=0;
    for (unsigned l=0;l<4;++l) {
        const CtrlContactEstimate *e=&f->contact[l];
        if (e->asserted_bits&CTRL_CONTACT_LOAD) loaded|=(uint8_t)(1u<<l);
        if ((e->asserted_bits&CTRL_CONTACT_TOUCH) && e->confidence[0]>=s->params->contact.touch_on_conf)
            touch|=(uint8_t)(1u<<l);
        if ((e->known_bits&CTRL_CONTACT_TOUCH) && !(e->asserted_bits&CTRL_CONTACT_TOUCH))
            air|=(uint8_t)(1u<<l);
        p->load_alpha[l]=1;
    }
    p->trusted_mask=loaded;
    const int trot=task->mode_request==CTRL_MODE_TROT && !s->failing && in->safety.rc_fresh;
    const float speed=trot ? ctrl_clamp(task->vx_ref_m_s,-cfg->speed_max_m_s,cfg->speed_max_m_s) : 0;
    const float next=s->reference_speed*speed<0 ? 0 : speed;
    s->reference_speed=approach(s->reference_speed,next,dt*cfg->speed_slew_m_s2);
    ctrl_adapt(s,in,f,loaded);
    memcpy(p->candidate,s->adaptation,sizeof(p->candidate));
    p->adaptation_valid=s->adaptation_ready;
    p->motion_pressure=s->motion_pressure;
    const uint8_t mask=diagonal_mask(s->diagonal), support=0xf^mask;
    uint64_t elapsed=now-s->phase_entry_us[s->diagonal];
    const int scheduled=now>=s->swing_not_before_us;
    if (s->unloading)
        for (unsigned l=0;l<4;++l) if (mask&(1u<<l)) reference(s,l,0,1,0,&p->swing[l]);
    const int capacity=trot && s->adaptation_ready && !s->in_flight && (loaded&support)==support &&
                       (s->unloading || loaded==0xf) &&
                       (f->body.valid&(CTRL_BODY_HEIGHT|CTRL_BODY_V))==(CTRL_BODY_HEIGHT|CTRL_BODY_V) &&
                       ctrl_support_capacity(s,in,task,f,support);
    if ((s->in_flight || s->unloading) && (loaded&support)!=support) {
        p->liftoff_block_bits=CTRL_REASON_SUPPORT;
        return 0;
    }
    if (!s->in_flight && !s->unloading && capacity && scheduled) {
        if (!begin_unloading(s,in,f,mask,now)) {
            p->liftoff_block_bits=CTRL_REASON_SWING;
            s->contact_pressure=fmaxf(.5f,s->contact_pressure);
        }
        elapsed=0;
    } else if (!s->in_flight && trot && !capacity) p->liftoff_block_bits=CTRL_REASON_CAPACITY;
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
            s->phase_entry_us[s->diagonal]=now;
            /* Nominal diagonal liftoffs are half a cycle apart. Preparation
             * may start one unload interval earlier. Contact gates can only
             * delay the schedule; they cannot shorten the preceding step. */
            const float gap=500000.0f/s->active_gait_param[0]-cfg->unload_us;
            s->swing_not_before_us=now+(uint64_t)fmaxf(0,gap);
            for (unsigned l=0;l<4;++l) if(mask&(1u<<l)) s->leg_phase[l]=CTRL_PHASE_SWING;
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
            }
        }
        if (s->left_ground_mask==mask && (phase==CTRL_PHASE_SEARCH ||
            (phase==CTRL_PHASE_SWING && t>=0.5f*length)) && (touch&mask)==mask) {
            s->terrain_adjust_m=ctrl_clamp(s->terrain_adjust_m+
                (phase==CTRL_PHASE_SEARCH ? -.008f : .004f),-.015f,.015f);
            begin_loading(s,p,now,mask);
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
            if ((air&mask) || (s->load_started && (loaded&mask)!=mask) ||
                (!s->load_started && elapsed>=cfg->search_max_us)) {
                p->liftoff_block_bits=CTRL_REASON_SUPPORT;
                return 0;
            }
            if (s->load_started && ramp>=cfg->load_us) {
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
    p->admitted_mask=p->planned_mask&loaded;
    if (s->in_flight && (loaded&support)==support && (loaded&mask)!=mask)
        p->admitted_mask=support;
    /* Require complete support sets. An isolated third foot is never a
     * planned or admitted support configuration. */
    if (p->admitted_mask!=0xf && p->admitted_mask!=0x6 && p->admitted_mask!=0x9)
        p->admitted_mask=0;
    for (unsigned l=0;l<4;++l) {
        p->leg_phase[l]=s->leg_phase[l];
        if (!(p->admitted_mask&(1u<<l))) {
            p->load_alpha[l]=0;
            if (!p->swing[l].p_valid) {
                p->swing[l]=(CtrlSwingRef){.p_valid=1,.v_valid=1,
                    .p_ref_l_xz_m={f->foot[l].p_l_xz_m[0],f->foot[l].p_l_xz_m[1]}};
            }
        }
    }
    p->cadence_hz=s->active_gait_param[0];
    p->duty01=s->active_gait_param[1];
    p->step_length_m=s->active_gait_param[2];
    p->swing_height_m=s->active_gait_param[3];
    p->active_placement_m=s->active_placement_m;
    /* Four-foot overlap and the wait for the next unloading window are
     * part of an already active TROT while its request remains eligible. */
    s->active_mode=(in_transition || (trot && s->active_mode==CTRL_MODE_TROT && p->admitted_mask==0xf)) ?
        CTRL_MODE_TROT : CTRL_MODE_STAND;
    return p->admitted_mask!=0;
}
