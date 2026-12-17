#include "ctrl_internal.h"

static void attitude(float roll,float pitch,float yaw,float R[3][3]) {
    const float a=cosf(roll),b=sinf(roll),c=cosf(pitch),d=sinf(pitch),e=cosf(yaw),g=sinf(yaw);
    R[0][0]=e*c; R[0][1]=e*d*b-g*a; R[0][2]=e*d*a+g*b;
    R[1][0]=g*c; R[1][1]=g*d*b+e*a; R[1][2]=g*d*a-e*b;
    R[2][0]=-d;  R[2][1]=c*b;       R[2][2]=c*a;
}

/* Quasi-static proxy only. Driver Iq and torque observations have different
 * sources/uncertainties; never substitute a command or mix the two axes. */
enum { PAIR_PENDING=4u };

static unsigned load_evidence(const CtrlConfig *p,const CtrlTickInput *in,
                              const CtrlFrameWorkspace *f,unsigned l,float *normal,
                              const CtrlSample1 *samples[2],uint64_t *pair_us) {
    const CtrlContactConfig *c=&p->contact;
    const float (*J)[2]=f->foot[l].j_l_m_per_rad;
    const float det=J[0][0]*J[1][1]-J[0][1]*J[1][0];
    if (!(fabsf(det)>=.002f)) return 0;
    const CtrlMotorInput *m=&in->motor[2*l];
    unsigned source=CTRL_EVIDENCE_TORQUE;
    for (unsigned j=0;j<2;++j) {
        samples[j]=&m[j].rotor_tau_meas_nm;
        if (!ctrl_age(&samples[j]->stamp,in->time.entry_us,c->evidence_max_us)) source=CTRL_EVIDENCE_IQ_PROXY;
    }
    float t[2];
    for (unsigned j=0;j<2;++j) {
        const unsigned k=2*l+j;
        float scale=1.0f;
        if (source==CTRL_EVIDENCE_IQ_PROXY) {
            samples[j]=&m[j].iq_a;
            if (!m[j].ready_to_command || samples[j]->stamp.source!=CTRL_SENSOR_SHS_IQ ||
                !ctrl_age(&samples[j]->stamp,in->time.entry_us,c->iq_max_us) ||
                fabsf(f->joint.dq_rad_s[k])>c->proxy_max_dq_rad_s) return 0;
            scale=c->iq_kt_nm_a;
        }
        if (!isfinite(samples[j]->x)) return 0;
        t[j]=-samples[j]->x*scale*p->gear_ratio[k]*p->rotor_to_joint_sign[k];
    }
    uint64_t a=samples[0]->stamp.obs_us,b=samples[1]->stamp.obs_us;
    *pair_us=a<b ? a : b;
    if ((a>b ? a-b : b-a)>c->iq_pair_skew_us) return source|PAIR_PENDING;
    const float d=source==CTRL_EVIDENCE_IQ_PROXY ? c->proxy_damping_m_rad : 0;
    const float xx=J[0][0]*J[0][0]+J[0][1]*J[0][1]+d*d;
    const float zz=J[1][0]*J[1][0]+J[1][1]*J[1][1]+d*d;
    const float xz=J[0][0]*J[1][0]+J[0][1]*J[1][1];
    const float tx=J[0][0]*t[0]+J[0][1]*t[1],tz=J[1][0]*t[0]+J[1][1]*t[1];
    const float den=xx*zz-xz*xz;
    float force_b[3]={p->leg_x_sign[l]*(zz*tx-xz*tz)/den,0,-(xx*tz-xz*tx)/den};
    float w[3];
    ctrl_rotate(f->body.r_wb,force_b,w);
    *normal=ctrl_dot3(w,f->body.ground_n_w);
    if (!isfinite(*normal) || (source==CTRL_EVIDENCE_IQ_PROXY &&
        !(c->iq_kt_nm_a>0 && *normal>=0 && *normal>=c->proxy_normal_fraction*sqrtf(ctrl_dot3(w,w))))) return 0;
    return source;
}

static void retire_velocity_pair(CtrlState *s,const CtrlTickInput *in,unsigned l) {
    for (unsigned k=2*l;k<2*l+2;++k) {
        const CtrlObs *v=&in->motor[k].rotor_vel_rad_s.stamp;
        s->retired_velocity_seq[k]=v->seq;
        s->retired_velocity_source[k]=v->source;
    }
    s->retired_velocity_mask|=(uint8_t)(1u<<l);
}

static void correct_velocity(CtrlState *s,const CtrlTickInput *in,
                             float candidate[CTRL_NLEG][3],uint8_t stationary) {
    const uint64_t now=in->time.entry_us;
    uint64_t oldest=now;
    float sum[3]={0};
    unsigned count=0, selected=0;
    for (unsigned l=0;l<CTRL_NLEG;++l) {
        const unsigned bit=1u<<l;
        if (!(stationary&bit)) {
            /* Never use an already observed swing/slip sample after re-contact. */
            retire_velocity_pair(s,in,l);
            continue;
        }
        uint64_t observed=now;
        unsigned fresh_axes=0;
        for (unsigned k=2*l;k<2*l+2;++k) {
            const CtrlObs *v=&in->motor[k].rotor_vel_rad_s.stamp;
            const CtrlObs *q=&in->motor[k].rotor_pos_rad.stamp;
            const int new_sample=!(s->retired_velocity_mask&bit) ||
                v->source!=s->retired_velocity_source[k] || v->seq!=s->retired_velocity_seq[k];
            const int paired=v->source!=CTRL_SENSOR_SHS_RUN_PAIR ||
                (v->seq==q->seq && v->obs_us==q->obs_us);
            fresh_axes+=new_sample && paired;
            if (q->obs_us<observed) observed=q->obs_us;
            if (v->obs_us<observed) observed=v->obs_us;
        }
        /* ctrl_joints has already checked the motor age. The existing IMU
         * horizon also bounds sample alignment and the resulting estimate age. */
        if (fresh_axes!=2 || now-observed>s->params->max_imu_age_us ||
            (s->velocity_seeded && observed<=s->velocity_support_us)) continue;
        if (observed<oldest) oldest=observed;
        for (unsigned j=0;j<3;++j) sum[j]+=candidate[l][j];
        selected|=bit;
        ++count;
    }
    if (count<2) return;
    for (unsigned j=0;j<3;++j)
        s->velocity_filter_w_m_s[j]+=0.25f*(sum[j]/(float)count-s->velocity_filter_w_m_s[j]);
    for (unsigned l=0;l<CTRL_NLEG;++l)
        if (selected&(1u<<l)) retire_velocity_pair(s,in,l);
    s->velocity_support_us=oldest;
    s->velocity_seeded=1;
}

int ctrl_estimate(CtrlState *s,const CtrlTickInput *in,CtrlFrameWorkspace *f,float dt) {
    const CtrlConfig *p=s->params;
    const CtrlImuInput *imu=&in->imu;
    const uint64_t now=in->time.entry_us;
    CtrlBodyState *b=&f->body;
    if (!ctrl_age(&imu->baseline_rp_stamp,now,p->max_imu_age_us) ||
        !ctrl_age(&imu->gyro_b_rad_s.stamp,now,p->max_imu_age_us) ||
        !ctrl_finite(imu->baseline_roll_pitch_rad,2) || !ctrl_finite(imu->gyro_b_rad_s.v,3)) return 0;
    attitude(imu->baseline_roll_pitch_rad[0],imu->baseline_roll_pitch_rad[1],s->yaw_relative_rad,b->r_wb);
    ctrl_rotate((const float (*)[3])b->r_wb,imu->gyro_b_rad_s.v,b->omega_w_rad_s);
    /* ZYX Euler yaw rate, not the world z component of angular velocity. */
    const float roll=imu->baseline_roll_pitch_rad[0], pitch=imu->baseline_roll_pitch_rad[1];
    const float cp=cosf(pitch);
    if (fabsf(cp)>.2f) {
        const float *gyro=imu->gyro_b_rad_s.v;
        s->yaw_relative_rad=remainderf(s->yaw_relative_rad+
             dt*(sinf(roll)*gyro[1]+cosf(roll)*gyro[2])/cp,6.2831853f);
    }
    b->rp_us=imu->baseline_rp_stamp.obs_us; b->omega_us=imu->gyro_b_rad_s.stamp.obs_us;
    b->yaw_us=now;
    b->valid=CTRL_BODY_RP|CTRL_BODY_OMEGA;
    if (fabsf(cp)>.2f) b->valid|=CTRL_BODY_YAW_REL;
    const CtrlSample3 *terrain=&in->terrain_normal_w;
    if (ctrl_age(&terrain->stamp,now,p->max_guard_age_us) && ctrl_finite(terrain->v,3)) {
        float n=sqrtf(ctrl_dot3(terrain->v,terrain->v));
        if (n>0.5f && n<1.5f && terrain->v[2]>0) {
            for (unsigned j=0;j<3;++j) b->ground_n_w[j]=terrain->v[j]/n;
            b->ground_us=terrain->stamp.obs_us;
            b->valid|=CTRL_BODY_GROUND_NORMAL;
        }
    } else if (p->phys_parameter_valid_bits&CTRL_PARAM_FLAT_GROUND) {
        b->ground_n_w[2]=1;
        b->ground_us=now;
        b->valid|=CTRL_BODY_GROUND_NORMAL;
    }
    const int accel=ctrl_age(&imu->specific_force_b_m_s2.stamp,now,p->max_imu_age_us) &&
                    ctrl_finite(imu->specific_force_b_m_s2.v,3);
    if (accel) {
        float aw[3];
        ctrl_rotate((const float (*)[3])b->r_wb,imu->specific_force_b_m_s2.v,aw);
        aw[2]-=p->gravity_m_s2;
        for (unsigned j=0;j<3;++j) s->velocity_filter_w_m_s[j]+=dt*aw[j];
    }
    float candidate[4][3], height[4], min_plane=INFINITY;
    uint8_t usable=0, quiet=0, loaded=0;
    for (unsigned l=0;l<4;++l) {
        CtrlFootState *foot=&f->foot[l];
        if (!foot->v_valid) continue;
        float r[3], tangential[3], rotated[3], spin[3];
        for (unsigned j=0;j<3;++j)
            r[j]=p->hip_b_m[l][j]+foot->p_from_hip_b_m[j]-p->com_from_b_m[j];
        ctrl_rotate((const float (*)[3])b->r_wb,r,foot->r_from_com_w_m);
        foot->r_w_valid=1;
        tangential[0]=p->leg_x_sign[l]*foot->v_l_xz_m_s[0];
        tangential[1]=0;
        tangential[2]=-foot->v_l_xz_m_s[1];
        ctrl_rotate((const float (*)[3])b->r_wb,tangential,rotated);
        ctrl_cross(b->omega_w_rad_s,foot->r_from_com_w_m,spin);
        float error[3];
        for (unsigned j=0;j<3;++j) {
            candidate[l][j]=-spin[j]-rotated[j];
            error[j]=candidate[l][j]-s->velocity_filter_w_m_s[j];
        }
        if (!(b->valid&CTRL_BODY_GROUND_NORMAL)) continue;
        height[l]=-ctrl_dot3(b->ground_n_w,foot->r_from_com_w_m);
        min_plane=fminf(min_plane,-height[l]);
        usable|=(uint8_t)(1u<<l);
        if (ctrl_dot3(error,error)<p->contact.slip_gate_m_s*p->contact.slip_gate_m_s)
            quiet|=(uint8_t)(1u<<l);
        float n;
        const CtrlSample1 *sample[2];
        uint64_t sample_us;
        unsigned source=load_evidence(p,in,f,l,&n,sample,&sample_us);
        const unsigned bit=1u<<l;
        if (source&PAIR_PENDING) {
            /* A newer axis can arrive before its partner. The last coherent
             * pair retains its original timestamp and never advances debounce. */
            source&=~PAIR_PENDING;
            const uint32_t age=source==CTRL_EVIDENCE_IQ_PROXY ? p->contact.iq_max_us : p->contact.evidence_max_us;
            if (s->contact_source[l]==source && (s->contact_seen_mask&bit) &&
                now-s->contact_last_us[l]<=age) {
                f->contact[l].evidence_bits=source;
                if (source==CTRL_EVIDENCE_IQ_PROXY) f->contact[l].normal_proxy_n=s->contact_normal[l];
                if (s->contact_known[l]) loaded|=(uint8_t)bit;
                continue;
            }
            source=0;
        }
        if (!source) {
            s->load_samples[l]=0;
            s->contact_seen_mask&=(uint8_t)~bit;
            s->contact_known[l]=0;
            continue;
        }
        CtrlContactEstimate *e=&f->contact[l];
        e->evidence_bits=source;
        if (!(s->contact_seen_mask&bit) || source!=s->contact_source[l]) {
            s->load_samples[l]=0;
            s->contact_known[l]=0;
            s->contact_seen_mask&=(uint8_t)~bit;
        }
        const uint32_t x=sample[0]->stamp.seq,y=sample[1]->stamp.seq;
        if (!(s->contact_seen_mask&bit) || (x!=s->contact_sequences[l][0] && y!=s->contact_sequences[l][1])) {
            if (!(s->contact_seen_mask&bit) || sample_us<=s->contact_last_us[l] ||
                sample_us-s->contact_last_us[l]>p->contact.iq_pair_gap_us) {
                s->load_samples[l]=0;
                s->contact_known[l]=0;
            }
            s->contact_seen_mask|=(uint8_t)bit;
            s->contact_source[l]=(uint8_t)source;
            s->contact_sequences[l][0]=x;s->contact_sequences[l][1]=y;
            s->contact_last_us[l]=sample_us;
            s->contact_normal[l]=n;
            float threshold=p->contact.load_min_n*(s->contact_known[l] ? .75f : 1.0f);
            if (n>=threshold) {
                if (!s->load_samples[l]) s->contact_update_us[l]=sample_us;
                if (s->load_samples[l]<2) ++s->load_samples[l];
                if (s->load_samples[l]>=2 && sample_us-s->contact_update_us[l]>=p->contact.load_debounce_us)
                    s->contact_known[l]=CTRL_CONTACT_LOAD;
            } else {
                s->load_samples[l]=0;
                s->contact_known[l]=0;
            }
        }
        const uint32_t max_age=source==CTRL_EVIDENCE_IQ_PROXY ? p->contact.iq_max_us : p->contact.evidence_max_us;
        if (now-s->contact_last_us[l]>max_age) {
            s->load_samples[l]=0;
            s->contact_known[l]=0;
        }
        if (source==CTRL_EVIDENCE_IQ_PROXY) e->normal_proxy_n=s->contact_normal[l];
        if (s->contact_known[l]) loaded|=(uint8_t)bit;
    }
    const int moving=s->active_mode==CTRL_MODE_TROT;
    uint8_t stance=loaded;
    if (moving)
        for (unsigned l=0;l<4;++l)
            if (!s->touchdown_us[l] && (s->leg_phase[l]==CTRL_PHASE_SWING ||
                                        s->leg_phase[l]==CTRL_PHASE_SEARCH))
                stance&=(uint8_t)~(1u<<l);
    unsigned count=0;
    uint8_t stationary=0;
    float h=0;
    int conflict=0;
    float best=INFINITY;
    uint8_t agreeing=0;
    const float gate=p->contact.slip_gate_m_s*p->contact.slip_gate_m_s;
    for (unsigned i=0;i<4;++i) for (unsigned j=i+1;j<4;++j) {
        const unsigned mask=(1u<<i)|(1u<<j);
        if ((quiet&stance&mask)!=mask) continue;
        float delta[3];
        for (unsigned k=0;k<3;++k) delta[k]=candidate[i][k]-candidate[j][k];
        const float error=ctrl_dot3(delta,delta);
        if (error>gate) conflict=1;
        else if (error<best) {
            best=error;
            agreeing=(uint8_t)mask;
        }
    }
    if (moving && conflict) quiet&=agreeing;
    for (unsigned l=0;l<4;++l) {
        const unsigned bit=1u<<l;
        if (!(usable&bit)) continue;
        CtrlContactEstimate *e=&f->contact[l];
        const float reference=s->estimate_seeded ? s->predicted_height : -min_plane;
        const int swinging=moving && (s->leg_phase[l]==CTRL_PHASE_SWING ||
                                      s->leg_phase[l]==CTRL_PHASE_SEARCH);
        /* The high clearance band is needed for quiet stance. A departing
         * foot must clear the smaller kinematic band and lose load. */
        const float clearance=swinging && !(loaded&bit) ? .006f : p->contact.near_ground_m;
        const int near=fabsf(height[l]-reference)<=clearance;
        const int early=near && (s->contact_seen_mask&bit) &&
            now-s->contact_last_us[l]<=p->contact.evidence_max_us &&
            s->contact_normal[l]>=p->contact.load_min_n;
        if (near || (loaded&bit)) {
            e->known_bits|=CTRL_CONTACT_TOUCH;
            e->asserted_bits|=CTRL_CONTACT_TOUCH;
            /* A single near-plane impact candidate can end swing. It
             * cannot start the load ramp until independent pairs debounce. */
            e->confidence[0]=(loaded&bit) ? .9f : early ? .8f : .35f;
            e->obs_us[0]=(early || (loaded&bit)) ? s->contact_last_us[l] : now;
        } else if (height[l]<reference-clearance) {
            e->known_bits|=CTRL_CONTACT_TOUCH;
            e->obs_us[0]=now;
        }
        if (s->contact_seen_mask&bit) {
            e->known_bits|=CTRL_CONTACT_LOAD;
            e->obs_us[1]=s->contact_last_us[l];
            if (loaded&bit) {
                e->asserted_bits|=CTRL_CONTACT_LOAD;
                e->confidence[1]=0.9f;
            }
        }
        if (!(stance&bit)) {
            s->static_since_us[l]=0;
            continue;
        }
        e->known_bits|=CTRL_CONTACT_STATIC;
        e->obs_us[2]=in->motor[2*l].rotor_vel_rad_s.stamp.obs_us;
        if ((!moving && conflict) || !(quiet&bit)) {
            s->static_since_us[l]=0;
            continue;
        }
        if (!s->static_since_us[l]) s->static_since_us[l]=now;
        if (now-s->static_since_us[l]<p->contact.static_debounce_us) continue;
        e->asserted_bits|=CTRL_CONTACT_STATIC;
        e->confidence[2]=0.8f;
        h+=height[l]; ++count;
        stationary|=(uint8_t)bit;
    }
    correct_velocity(s,in,candidate,stationary);
    /* During touchdown the kinematic estimates can briefly disagree.
     * Propagate from the last stance update using sampled specific force. */
    const uint32_t bridge_us=moving ? 65000 : p->max_imu_age_us;
    const int velocity=accel && s->velocity_seeded && now-s->velocity_support_us<=bridge_us;
    if (count>=2) {
        s->predicted_height=h/(float)count;
        s->height_support_us=now;
        s->estimate_seeded=1;
    } else if (moving && velocity && s->estimate_seeded && now-s->height_support_us<=bridge_us) {
        s->predicted_height+=dt*ctrl_dot3(b->ground_n_w,s->velocity_filter_w_m_s);
    }
    if (count>=2 || (moving && velocity && s->estimate_seeded && now-s->height_support_us<=bridge_us)) {
        b->height_over_support_m=s->predicted_height;
        b->height_us=s->height_support_us;
        b->valid|=CTRL_BODY_HEIGHT;
    }
    if (velocity) {
        b->velocity_us=s->velocity_support_us;
        b->pos_us=now;
        b->valid|=CTRL_BODY_V|CTRL_BODY_POS_REL;
        for (unsigned j=0;j<3;++j) {
            b->com_vel_w_m_s[j]=s->velocity_filter_w_m_s[j];
            s->relative_position_w_m[j]+=dt*b->com_vel_w_m_s[j];
            b->com_pos_w_m[j]=s->relative_position_w_m[j];
        }
    }
    return 1;
}
