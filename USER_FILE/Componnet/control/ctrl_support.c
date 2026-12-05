#include "ctrl_internal.h"
#include "ctrl_qp.h"

static void desired(const CtrlState *s,const CtrlTickInput *in,const CtrlTaskCommand *task,const CtrlFrameWorkspace *f,float w[6]) {
    const CtrlConfig *p=s->params;
    const CtrlBodyState *b=&f->body;
    const int velocity=(b->valid&CTRL_BODY_V)!=0;
    const int height=(b->valid&CTRL_BODY_HEIGHT)!=0;
    w[0]=velocity ? p->kd_lin_n_s_per_m[0]*(s->reference_speed*b->r_wb[0][0]-b->com_vel_w_m_s[0]) : 0;
    w[1]=velocity ? p->kd_lin_n_s_per_m[1]*(s->reference_speed*b->r_wb[1][0]-b->com_vel_w_m_s[1]) : 0;
    w[2]=p->mass_kg*p->gravity_m_s2;
    if (height && task->height_valid)
        w[2]+=p->kp_lin_n_per_m[2]*(task->height_ref_m-b->height_over_support_m);
    if (velocity) w[2]-=p->kd_lin_n_s_per_m[2]*b->com_vel_w_m_s[2];
    /* The KF tilt errors are local. Rotate the tilt correction about the
     * local heading axes before asking for a world-frame moment. */
    const float heading=sqrtf(b->r_wb[0][0]*b->r_wb[0][0]+b->r_wb[1][0]*b->r_wb[1][0]);
    const float hx=heading>0.01f ? b->r_wb[0][0]/heading : 1;
    const float hy=heading>0.01f ? b->r_wb[1][0]/heading : 0;
    const float mx=-p->kp_rot_nm_per_rad[0]*in->imu.baseline_roll_pitch_rad[0];
    const float my=-p->kp_rot_nm_per_rad[1]*in->imu.baseline_roll_pitch_rad[1];
    w[3]=hx*mx-hy*my-p->kd_rot_nm_s_per_rad[0]*b->omega_w_rad_s[0];
    w[4]=hy*mx+hx*my-p->kd_rot_nm_s_per_rad[1]*b->omega_w_rad_s[1];
    w[5]=p->kd_rot_nm_s_per_rad[2]*(task->yaw_rate_ref_rad_s-b->omega_w_rad_s[2]);
}

static float force_basis(const CtrlBodyState *b,float basis[3][2],float *mu) {
    const float side[3]={b->r_wb[0][1],b->r_wb[1][1],b->r_wb[2][1]};
    float parallel[3],perp[3],component=ctrl_dot3(side,b->ground_n_w);
    for (unsigned j=0;j<3;++j) parallel[j]=b->ground_n_w[j]-side[j]*component;
    float c=sqrtf(ctrl_dot3(parallel,parallel)), usable=(1+(*mu)*(*mu))*c*c-1;
    if (!(c>0.001f && usable>=0)) {
        *mu=0;
        return 0;
    }
    for (unsigned j=0;j<3;++j) parallel[j]/=c;
    ctrl_cross(side,parallel,perp);
    for (unsigned j=0;j<3;++j) {
        basis[j][0]=perp[j];basis[j][1]=parallel[j];
    }
    *mu=sqrtf(usable);
    return c;
}

int ctrl_allocate(const CtrlState *s,const CtrlTickInput *in,const CtrlTaskCommand *task,CtrlFrameWorkspace *f,float dt) {
    const CtrlConfig *p=s->params;
    CtrlQpInput *q=&f->qp;
    if (!(f->body.valid&CTRL_BODY_GROUND_NORMAL)) return 0;
    desired(s,in,task,f,f->support.desired.fm);
    if (f->posture_active)
        for (unsigned j=0;j<6;++j) f->support.desired.fm[j]*=f->support_blend;
    q->tick_id=in->time.tick_id;
    q->lo_exists=0;
    q->hi_exists=UINT32_C(0xffffff);
    for (unsigned l=0;l<4;++l) {
        unsigned k=2*l,r=6*l;
        float tau[2]={0};
        const float alpha=f->plan.load_alpha[l];
        if (!f->posture_active && alpha<1 && !ctrl_swing(p,l,dt,&f->joint,&f->plan.swing[l],&f->swing_q[l],tau)) return 0;
        float mu=p->friction_mu[l];
        float c=force_basis(&f->body,f->force_basis_w[l],&mu);
        q->lo_exists|=UINT32_C(0x33)<<r;
        float cap=c>0 ? alpha*p->normal_cap_n[l]/c : 0;
        q->lo[r]=-mu*cap; q->hi[r]=mu*cap;
        q->lo[r+1]=0; q->hi[r+1]=cap;
        q->hi[r+2]=q->hi[r+3]=0;
        for (unsigned i=0;i<2;++i) {
            float pd=f->posture_active ? f->posture_tau[k+i] : tau[i];
            float base=(1-alpha)*pd-alpha*p->swing_kd_nm_s_per_rad[k+i]*f->joint.dq_rad_s[k+i];
            f->support.tau0_q_nm[k+i]=base;
            q->lo[r+4+i]=in->effort_q.tau_lo_q_nm[k+i]-base;
            q->hi[r+4+i]=in->effort_q.tau_hi_q_nm[k+i]-base;
        }
        for (unsigned j=0;j<2;++j) {
            const unsigned column=k+j;
            float *a=&q->ax[6*column];
            a[0]=j==0; a[1]=j==1; a[2]=j ? -mu : 1; a[3]=j ? -mu : -1;
            float force[3],moment[3];
            for (unsigned i=0;i<3;++i) force[i]=f->force_basis_w[l][i][j];
            ctrl_cross(f->foot[l].r_from_com_w_m,force,moment);
            float local[2]={0};
            for (unsigned i=0;i<3;++i) {
                f->wrench_map[i][column]=force[i];
                f->wrench_map[i+3][column]=moment[i];
                local[0]+=p->leg_x_sign[l]*f->body.r_wb[i][0]*force[i];
                local[1]-=f->body.r_wb[i][2]*force[i];
            }
            for (unsigned i=0;i<2;++i)
                a[4+i]=-local[0]*f->foot[l].j_l_m_per_rad[0][i]-local[1]*f->foot[l].j_l_m_per_rad[1][i];
        }
    }
    for (unsigned j=0;j<8;++j) {
        float history=0;
        if (s->prev_support.valid && f->plan.load_alpha[j/2]>0)
            for (unsigned r=0;r<3;++r) history+=s->prev_support.force_w_n[j/2][r]*f->force_basis_w[j/2][r][j%2];
        q->g[j]=-p->qp_delta_penalty*history;
        for (unsigned r=0;r<6;++r) {
            const float scale=p->wrench_scale[r];
            float w=p->wrench_weight_diag[r]/(scale*scale);
            q->g[j]-=w*f->wrench_map[r][j]*f->support.desired.fm[r];
        }
        for (unsigned i=0;i<=j;++i) {
            float h=i==j ? p->qp_force_penalty+p->qp_delta_penalty : 0;
            for (unsigned r=0;r<6;++r) {
                const float scale=p->wrench_scale[r];
                h+=p->wrench_weight_diag[r]*f->wrench_map[r][i]*f->wrench_map[r][j]/(scale*scale);
            }
            q->px[j*(j+1)/2+i]=h;
        }
    }
    return ctrl_finite(q->px,36) && ctrl_finite(q->g,8) && ctrl_finite(q->ax,48);
}

int ctrl_wrench_ok(const CtrlConfig *p,const CtrlSupportOutput *o,float reserve) {
    return fabsf(o->residual.fm[2])<=p->support_fz_error_n*reserve &&
           fabsf(o->residual.fm[3])<=p->support_roll_pitch_error_nm*reserve &&
           fabsf(o->residual.fm[4])<=p->support_roll_pitch_error_nm*reserve;
}

/* Equal projected-normal witness over the remaining pair, with additional
 * vertical headroom. Evaluates the exact row inequalities at tangential=0.
 * Does not assemble a second Hessian or mutate the solver. */
int ctrl_support_capacity(const CtrlState *s,const CtrlTickInput *in,const CtrlTaskCommand *task,
                          const CtrlFrameWorkspace *f,uint8_t mask) {
    const CtrlConfig *p=s->params;
    if (mask!=0x9 && mask!=0x6) return 0;
    float normal_scale[4],force_w[4][3]={{0}},vertical=0,w[6];
    desired(s,in,task,f,w);
    for (unsigned l=0;l<4;++l) if (mask&(1u<<l)) {
        float mu=p->friction_mu[l],basis[3][2];
        normal_scale[l]=force_basis(&f->body,basis,&mu);
        if (!(normal_scale[l]>0)) return 0;
        for (unsigned j=0;j<3;++j) force_w[l][j]=basis[j][1];
        vertical+=force_w[l][2];
    }
    if (!(vertical>0.2f && w[2]>0)) return 0;
    const float v=w[2]/vertical, reserve=v*(1+p->capacity_reserve01);
    float residual[6];
    for (unsigned i=0;i<6;++i) residual[i]=w[i];
    for (unsigned l=0;l<4;++l) {
        const unsigned k=2*l;
        const float (*J)[2]=f->foot[l].j_l_m_per_rad;
        float tx=0,tz=0;
        const int supported=(mask&(1u<<l))!=0;
        if (supported) {
            if (normal_scale[l]*reserve>p->normal_cap_n[l]) return 0;
            float cross[3];
            ctrl_cross(f->foot[l].r_from_com_w_m,force_w[l],cross);
            for (unsigned i=0;i<3;++i) {
                residual[i]-=v*force_w[l][i];
                residual[i+3]-=v*cross[i];
                tx-=p->leg_x_sign[l]*f->body.r_wb[i][0]*force_w[l][i];
                tz+=f->body.r_wb[i][2]*force_w[l][i];
            }
        }
        float tau[2];
        if (!supported) {
            CtrlSwingRef hold={.p_valid=1,.v_valid=1,
                .p_ref_l_xz_m={f->foot[l].p_l_xz_m[0],f->foot[l].p_l_xz_m[1]}};
            const CtrlSwingRef *ref=f->plan.swing[l].p_valid ? &f->plan.swing[l] : &hold;
            CtrlSwingJointRef joint_ref;
            if (!ctrl_swing(p,l,p->nominal_dt_s,&f->joint,ref,&joint_ref,tau)) return 0;
        }
        for (unsigned j=0;j<2;++j) {
            float base=supported ? -p->swing_kd_nm_s_per_rad[k+j]*f->joint.dq_rad_s[k+j] : tau[j];
            float gain=tx*J[0][j]+tz*J[1][j];
            float a=base+gain*v,b=base+gain*reserve;
            if (!(fminf(a,b)>=in->effort_q.tau_lo_q_nm[k+j] &&
                  fmaxf(a,b)<=in->effort_q.tau_hi_q_nm[k+j])) return 0;
        }
    }
    return ctrl_finite(residual,6) && fabsf(residual[2])<=p->support_fz_error_n &&
           fabsf(residual[3])<=p->support_roll_pitch_error_nm &&
           fabsf(residual[4])<=p->support_roll_pitch_error_nm;
}
