#include "ctrl_internal.h"
#include "ctrl_qp.h"
#include <string.h>

static void desired(const CtrlState *s,const CtrlTickInput *in,const CtrlTaskCommand *task,const CtrlFrameWorkspace *f,float w[6]) {
    const CtrlConfig *p=s->params;
    const CtrlBodyState *b=&f->body;
    const int velocity=(b->valid&CTRL_BODY_V)!=0;
    const int height=(b->valid&CTRL_BODY_HEIGHT)!=0;
    const int stand=task->mode_request==CTRL_MODE_STAND;
    const int trot=task->mode_request==CTRL_MODE_TROT;
    const int height_tuned=(stand || trot) && p->stand_height_kp_n_per_m>0;
    const float kz=height_tuned ? p->stand_height_kp_n_per_m : p->kp_lin_n_per_m[2];
    const float dz=height_tuned ? p->stand_height_kd_n_s_per_m : p->kd_lin_n_s_per_m[2];
    /* The heading axes are the horizontal forward projection of R_WB and
     * its perpendicular. Horizontal gains act in this frame for every yaw. */
    const float heading=hypotf(b->r_wb[0][0],b->r_wb[1][0]);
    const float hx=heading>0.01f ? b->r_wb[0][0]/heading : 1;
    const float hy=heading>0.01f ? b->r_wb[1][0]/heading : 0;
    const float vx=hx*b->com_vel_w_m_s[0]+hy*b->com_vel_w_m_s[1];
    const float vy=-hy*b->com_vel_w_m_s[0]+hx*b->com_vel_w_m_s[1];
    float vx_ref=stand ? 0 : s->reference_speed;
    /* Recover centered support before requesting the next backward step. */
    const int recenter=trot && !s->in_flight && !s->unloading &&
                         f->plan.liftoff_block_bits==CTRL_REASON_CAPACITY;
    if (recenter) vx_ref=fmaxf(vx_ref,0);
    const float forward_kd=trot ? p->gait.trot_forward_kd_n_s_per_m : p->kd_lin_n_s_per_m[0];
    /* Low-speed sagittal feedforward counters the measured backward
     * impulse of diagonal support. It is continuous at zero, and
     * fades as the ordinary velocity feedback gains authority. */
    const float feed=trot ? p->gait.trot_low_speed_feed_n*ctrl_smooth(vx_ref/.025f)*
                           (1-ctrl_smooth((vx_ref-.035f)/.03f)) : 0;
    const float fx=velocity ? forward_kd*(vx_ref-vx)+feed : 0;
    const float fy=velocity ? -p->kd_lin_n_s_per_m[1]*vy : 0;
    w[0]=hx*fx-hy*fy;
    w[1]=hy*fx+hx*fy;
    w[2]=p->mass_kg*p->gravity_m_s2;
    if (height && task->height_valid)
        w[2]+=kz*(task->height_ref_m-b->height_over_support_m);
    if (velocity) w[2]-=dz*b->com_vel_w_m_s[2];
    /* Center STAND over its footprint. In TROT only admitted contacts
     * contribute, weighted by their current support share. */
    if ((stand && f->plan.admitted_mask==15) || trot) {
        float center=0, weight=0;
        for (unsigned l=0;l<4;++l) if (f->plan.admitted_mask&(1u<<l)) {
            const float a=f->plan.load_alpha[l];
            center+=a*(hx*f->foot[l].r_from_com_w_m[0]+hy*f->foot[l].r_from_com_w_m[1]);
            weight+=a;
        }
        if (weight>0) {
            const float gain=trot ? p->gait.trot_center_kp_n_per_m : p->stand_center_kp_n_per_m;
            /* A long capacity wait can leave the body behind both pads of
             * the next diagonal. Recover a more centered stance first. */
            const float waited=recenter && f->plan.admitted_mask==15 && s->last_liftoff_us ?
                               (in->time.entry_us-s->last_liftoff_us)*1e-6f : 0;
            const float recenter_x=.025f*ctrl_smooth((waited-.74f)/.36f);
            const float fx=gain*ctrl_clamp(center/weight+recenter_x,-.08f,.08f);
            w[0]+=hx*fx;
            w[1]+=hy*fx;
        }
    }
    const int roll_tuned=(stand || trot) && p->stand_roll_kp_nm_per_rad>0;
    const float kr=roll_tuned ? p->stand_roll_kp_nm_per_rad : p->kp_rot_nm_per_rad[0];
    const float dr=roll_tuned ? p->stand_roll_kd_nm_s_per_rad : p->kd_rot_nm_s_per_rad[0];
    /* Tilt errors and angular damping use the same heading axes.
     * The yaw-rate command and its feedback are about world up. */
    const float wx=hx*b->omega_w_rad_s[0]+hy*b->omega_w_rad_s[1];
    const float wy=-hy*b->omega_w_rad_s[0]+hx*b->omega_w_rad_s[1];
    const float mx=-kr*in->imu.baseline_roll_pitch_rad[0]-dr*wx;
    const float my=-(trot ? p->gait.trot_pitch_kp_nm_per_rad : p->kp_rot_nm_per_rad[1])*in->imu.baseline_roll_pitch_rad[1]-
                   (trot ? p->gait.trot_pitch_kd_nm_s_per_rad : p->kd_rot_nm_s_per_rad[1])*wy;
    w[3]=hx*mx-hy*my;
    w[4]=hy*mx+hx*my;
    float yaw_authority=1;
    if (trot) {
        float support=0;
        for (unsigned l=0;l<4;++l) support+=f->plan.load_alpha[l];
        yaw_authority=.20f+.80f*ctrl_smooth((support-2)/2);
    }
    w[5]=(trot ? p->gait.trot_yaw_kd_nm_s_per_rad : p->kd_rot_nm_s_per_rad[2])*
         (yaw_authority*task->yaw_rate_ref_rad_s-b->omega_w_rad_s[2]);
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

/* Contact-force columns are shared by the allocator and liftoff test. */
static void contact_columns(const CtrlConfig *p,const CtrlFrameWorkspace *f,unsigned l,
                            float basis[3][2],float wrench[2][6],float torque[2][2]) {
    for (unsigned j=0;j<2;++j) {
        float local[2]={0};
        for (unsigned i=0;i<3;++i) {
            const float force=basis[i][j];
            wrench[j][i]=force;
            local[0]+=p->leg_x_sign[l]*f->body.r_wb[i][0]*force;
            local[1]-=f->body.r_wb[i][2]*force;
        }
        ctrl_cross(f->foot[l].r_from_com_w_m,wrench[j],wrench[j]+3);
        for (unsigned i=0;i<2;++i)
            torque[j][i]=-local[0]*f->foot[l].j_l_m_per_rad[0][i]-
                         local[1]*f->foot[l].j_l_m_per_rad[1][i];
    }
}

int ctrl_allocate(const CtrlState *s,const CtrlTickInput *in,const CtrlTaskCommand *task,CtrlFrameWorkspace *f,float dt) {
    const CtrlConfig *p=s->params;
    CtrlQpInput *q=&f->qp;
    if (!(f->body.valid&CTRL_BODY_GROUND_NORMAL)) return 0;
    f->height_ref_used_m=task->height_valid ? task->height_ref_m : 0;
    desired(s,in,task,f,f->support.desired.fm);
    if (task->mode_request==CTRL_MODE_TROT) {
        float support=0;
        for (unsigned l=0;l<4;++l) support+=f->plan.load_alpha[l];
        /* Allow limited sag with saturated diagonal support, and restore the
         * full height objective as the second pair loads. This modifies only
         * the tracking objective, leaving liftoff and effort limits intact. */
        f->support.desired.fm[2]-=p->gait.trot_support_relief_n*(1-ctrl_smooth((support-2)/2));
    }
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
        if (!f->posture_active && alpha<1 &&
            task->mode_request==CTRL_MODE_TROT) {
            for (unsigned j=0;j<2;++j) {
                tau[j]=p->gait.swing_kp_nm_per_rad*(f->swing_q[l].q_ref_rad[j]-f->joint.q_rad[k+j])+
                       p->gait.swing_kd_nm_s_per_rad*(f->swing_q[l].dq_ref_rad_s[j]-f->joint.dq_rad_s[k+j]);
                tau[j]=ctrl_clamp(tau[j],in->effort_q.tau_lo_q_nm[k+j],in->effort_q.tau_hi_q_nm[k+j]);
            }
        }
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
        float wrench[2][6],torque[2][2];
        contact_columns(p,f,l,f->force_basis_w[l],wrench,torque);
        for (unsigned j=0;j<2;++j) {
            const unsigned column=k+j;
            float *a=&q->ax[6*column];
            a[0]=j==0; a[1]=j==1; a[2]=j ? -mu : 1; a[3]=j ? -mu : -1;
            for (unsigned i=0;i<6;++i) f->wrench_map[i][column]=wrench[j][i];
            a[4]=torque[j][0]; a[5]=torque[j][1];
        }
    }
    float reference[6],map[6][8],weight[6];
    memcpy(reference,f->support.desired.fm,sizeof(reference));
    memcpy(map,f->wrench_map,sizeof(map));
    for (unsigned r=0;r<6;++r)
        weight[r]=p->wrench_weight_diag[r]/(p->wrench_scale[r]*p->wrench_scale[r]);
    if (task->mode_request==CTRL_MODE_TROT) {
        float support=0;
        for (unsigned l=0;l<4;++l) support+=f->plan.load_alpha[l];
        const float *R0=f->body.r_wb[0], *R1=f->body.r_wb[1];
        const float heading=hypotf(R0[0],R1[0]);
        const float hx=heading>.01f ? R0[0]/heading : 1;
        const float hy=heading>.01f ? R1[0]/heading : 0;
        reference[0]=hx*f->support.desired.fm[0]+hy*f->support.desired.fm[1];
        reference[1]=-hy*f->support.desired.fm[0]+hx*f->support.desired.fm[1];
        for (unsigned j=0;j<8;++j) {
            map[0][j]=hx*f->wrench_map[0][j]+hy*f->wrench_map[1][j];
            map[1][j]=-hy*f->wrench_map[0][j]+hx*f->wrench_map[1][j];
        }
        /* Build sagittal impulse in the overlap, when the fore and aft
         * feet can share the pitching moment created by fore-aft force. */
        weight[0]*=1.30f+4.70f*ctrl_smooth((support-2)/2);
    }
    for (unsigned j=0;j<8;++j) {
        float history=0;
        if (s->prev_support.valid && f->plan.load_alpha[j/2]>0)
            for (unsigned r=0;r<3;++r) history+=s->prev_support.force_w_n[j/2][r]*f->force_basis_w[j/2][r][j%2];
        q->g[j]=-p->qp_delta_penalty*history;
        for (unsigned r=0;r<6;++r) {
            const float w=weight[r];
            q->g[j]-=w*map[r][j]*reference[r];
        }
        for (unsigned i=0;i<=j;++i) {
            float h=i==j ? p->qp_force_penalty+p->qp_delta_penalty : 0;
            for (unsigned r=0;r<6;++r) {
                h+=weight[r]*map[r][i]*map[r][j];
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

enum { CAPACITY_ROWS = 22 };
typedef struct { float n[3],upper; } CapacityRow;

/* Intersect half-spaces after eliminating one force component using Fz.
 * If the current point violates a new row, feasibility of the augmented
 * prefix is equivalent to feasibility on that row's boundary. The same
 * argument in 2D reduces each new boundary to a clipped line interval. */
static int intersect_boundary(const CapacityRow *rows,unsigned count,float point[3]) {
    const CapacityRow *boundary=rows+count;
    unsigned pivot=0;
    for (unsigned j=1;j<3;++j)
        if (fabsf(boundary->n[j])>fabsf(boundary->n[pivot])) pivot=j;
    if (fabsf(boundary->n[pivot])<1e-7f) return 0;
    const unsigned i=(pivot+1)%3,j=(pivot+2)%3;
    float planar[CAPACITY_ROWS][3],x=point[i],y=point[j];
    for (unsigned r=0;r<count;++r) {
        const float scale=rows[r].n[pivot]/boundary->n[pivot];
        const float a=rows[r].n[i]-scale*boundary->n[i];
        const float b=rows[r].n[j]-scale*boundary->n[j];
        const float c=rows[r].upper-scale*boundary->upper;
        planar[r][0]=a; planar[r][1]=b; planar[r][2]=c;
        const float excess=a*x+b*y-c;
        if (excess<=1e-5f) continue;
        const float norm=a*a+b*b;
        if (norm<1e-12f) return 0;
        x-=a*excess/norm;
        y-=b*excess/norm;
        float lo=-INFINITY,hi=INFINITY;
        for (unsigned k=0;k<r;++k) {
            const float tangent=-b*planar[k][0]+a*planar[k][1];
            const float remaining=planar[k][2]-planar[k][0]*x-planar[k][1]*y;
            if (tangent>1e-8f) hi=fminf(hi,remaining/tangent);
            else if (tangent< -1e-8f) lo=fmaxf(lo,remaining/tangent);
            else if (remaining< -1e-5f) return 0;
        }
        if (lo>hi) return 0;
        const float shift=ctrl_clamp(0,lo,hi);
        x-=b*shift;
        y+=a*shift;
    }
    point[i]=x;
    point[j]=y;
    point[pivot]=(boundary->upper-boundary->n[i]*x-boundary->n[j]*y)/boundary->n[pivot];
    return ctrl_finite(point,3);
}

static CapacityRow capacity_row(const float row[4],float upper,const float fz[4],float target) {
    const float scale=row[3]/fz[3];
    return (CapacityRow){{row[0]-scale*fz[0],row[1]-scale*fz[1],row[2]-scale*fz[2]},
                         upper-scale*target};
}

int ctrl_support_capacity(const CtrlState *s,const CtrlTickInput *in,const CtrlTaskCommand *task,
                          const CtrlFrameWorkspace *f,uint8_t mask) {
    const CtrlConfig *p=s->params;
    if ((mask!=0x9 && mask!=0x6) || !(f->body.valid&CTRL_BODY_GROUND_NORMAL)) return 0;
    float wrench[4][6],torque[2][2][2],mu[2],normal[2],w[6];
    unsigned legs[2],count=0;
    for (unsigned l=0;l<4;++l) if (mask&(1u<<l)) {
        float basis[3][2];
        mu[count]=p->friction_mu[l];
        const float c=force_basis(&f->body,basis,&mu[count]);
        if (!(c>0)) return 0;
        normal[count]=p->normal_cap_n[l]/c;
        legs[count]=l;
        contact_columns(p,f,l,basis,wrench+2*count,torque[count]);
        ++count;
    }
    desired(s,in,task,f,w);
    const float cadence=s->unloading ? s->active_gait_param[0] : f->plan.candidate[0];
    const float duty=s->unloading ? s->active_gait_param[1] : f->plan.candidate[1];
    const float flight=cadence>0 && duty<1 ? (1-duty)/cadence :
                       (1-p->gait.fixed_duty01)/p->gait.fixed_cadence_hz;
    /* A constant force deficit over the candidate flight consumes this
     * vertical drop budget. The live QP checks current constraints again. */
    const float gravity=p->mass_kg*p->gravity_m_s2;
    const float deficit=fminf(.20f*gravity,2*p->mass_kg*p->gait.flight_drop_m/(flight*flight));
    const float target=fmaxf(gravity,w[2])-deficit;
    const float fz[4]={wrench[0][2],wrench[1][2],wrench[2][2],wrench[3][2]};
    if (!isfinite(target) || !(fz[1]>.1f && fz[3]>.1f)) return 0;
    CapacityRow rows[CAPACITY_ROWS];
    unsigned used=0;
    for (unsigned l=0;l<2;++l) {
        const unsigned t=2*l,n=t+1,axis=2*legs[l];
        float a[4]={0};
        a[n]=1; rows[used++]=capacity_row(a,normal[l],fz,target);
        a[n]=-1; rows[used++]=capacity_row(a,0,fz,target);
        a[n]=-mu[l]; a[t]=1; rows[used++]=capacity_row(a,0,fz,target);
        a[t]=-1; rows[used++]=capacity_row(a,0,fz,target);
        for (unsigned j=0;j<2;++j) {
            const float base=-p->swing_kd_nm_s_per_rad[axis+j]*f->joint.dq_rad_s[axis+j];
            a[t]=torque[l][0][j]; a[n]=torque[l][1][j];
            rows[used++]=capacity_row(a,in->effort_q.tau_hi_q_nm[axis+j]-base,fz,target);
            a[t]=-a[t]; a[n]=-a[n];
            rows[used++]=capacity_row(a,base-in->effort_q.tau_lo_q_nm[axis+j],fz,target);
        }
    }
    for (unsigned r=3;r<=4;++r) {
        float a[4];
        for (unsigned j=0;j<4;++j) a[j]=wrench[j][r];
        rows[used++]=capacity_row(a,w[r]+p->support_roll_pitch_error_nm,fz,target);
        for (unsigned j=0;j<4;++j) a[j]=-a[j];
        rows[used++]=capacity_row(a,-w[r]+p->support_roll_pitch_error_nm,fz,target);
    }
    /* Limit the fore-aft impulse available to the planned diagonal.
     * The friction and moment inequalities still allow unequal normals. */
    const float hx=f->body.r_wb[0][0],hy=f->body.r_wb[1][0];
    const float heading=hypotf(hx,hy);
    if (!(heading>.01f)) return 0;
    float shear[4];
    for (unsigned j=0;j<4;++j) shear[j]=(hx*wrench[j][0]+hy*wrench[j][1])/heading;
    const float shear_limit=p->gait.transfer_shear_n;
    rows[used++]=capacity_row(shear,shear_limit,fz,target);
    for (unsigned j=0;j<4;++j) shear[j]=-shear[j];
    rows[used++]=capacity_row(shear,shear_limit,fz,target);
    float point[3]={0,0,target/(fz[1]+fz[3])};
    for (unsigned r=0;r<used;++r)
        if (ctrl_dot3(rows[r].n,point)>rows[r].upper+1e-5f &&
            !intersect_boundary(rows,r,point)) return 0;
    for (unsigned r=0;r<used;++r)
        if (!(ctrl_dot3(rows[r].n,point)<=rows[r].upper+.0001f)) return 0;
    return 1;
}
