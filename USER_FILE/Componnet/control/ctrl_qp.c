#include "ctrl_qp.h"
#include "ctrl_math.h"
#include "osqp.h"
#include "trial_workspace.h"
#include <string.h>

_Static_assert(OSQP_EMBEDDED_MODE==2 && sizeof(OSQPFloat)==4, "S04 solver ABI");
#define ROW_MASK UINT32_C(0xffffff)

static int sane(const CtrlQpInput *p) {
    if (!p || (p->lo_exists|p->hi_exists)>ROW_MASK ||
        !ctrl_finite(p->px,36) || !ctrl_finite(p->ax,48) || !ctrl_finite(p->g,8)) return 0;
    for (unsigned r=0;r<24;++r) {
        unsigned bit=1u<<r;
        if ((p->lo_exists&bit) && !(isfinite(p->lo[r]) && fabsf(p->lo[r])<OSQP_INFTY)) return 0;
        if ((p->hi_exists&bit) && !(isfinite(p->hi[r]) && fabsf(p->hi[r])<OSQP_INFTY)) return 0;
        if ((p->lo_exists&p->hi_exists&bit) && p->lo[r]>p->hi[r]) return 0;
    }
    for (unsigned j=0;j<8;++j) if (p->px[j*(j+3u)/2u]<=0) return 0;
    return 1;
}

int ctrl_qp_check(const CtrlQpInput *p, const float *x, float *force, float *torque) {
    if (!ctrl_finite(x,8)) return 0;
    *force=*torque=0;
    for (unsigned i=0;i<4;++i) {
        for (unsigned r=0;r<6;++r) {
            unsigned row=6*i+r;
            float z=p->ax[12*i+r]*x[2*i]+p->ax[12*i+6+r]*x[2*i+1];
            if (!isfinite(z)) return 0;
            float v=0;
            if (p->lo_exists&(1u<<row)) v=fmaxf(v,p->lo[row]-z);
            if (p->hi_exists&(1u<<row)) v=fmaxf(v,z-p->hi[row]);
            float *e=r<4 ? force : torque;
            *e=fmaxf(*e,v);
        }
    }
    return *force<=0.003f && *torque<=0.0005f;
}

static int reset(void *opaque) {
    CtrlOsqp *s=opaque;
    s->cold_required=1;
    return 0;
}

CtrlQpProvider ctrl_osqp_init(CtrlOsqp *state, unsigned iterations) {
    *state=(CtrlOsqp){.max_iterations=iterations,.cold_required=1};
    return (CtrlQpProvider){state,reset,ctrl_osqp_solve};
}

int ctrl_osqp_solve(void *opaque, const CtrlQpInput *p, const float *seed, CtrlQpSolveResult *out) {
    if (!opaque || !out) return -1;
    CtrlOsqp *s=opaque;
    memset(out,0,sizeof(*out));
    out->tick_id=p ? p->tick_id : 0;
    out->status=CTRL_QP_INPUT_INVALID;
    const int cold=s->cold_required;
    s->cold_required=1;
    if (!sane(p) || s->max_iterations==0 || s->max_iterations>4000) return 0;
    float lo[24],hi[24];
    for (unsigned r=0;r<24;++r) {
        lo[r]=(p->lo_exists&(1u<<r)) ? p->lo[r] : -OSQP_INFTY;
        hi[r]=(p->hi_exists&(1u<<r)) ? p->hi[r] : OSQP_INFTY;
    }
    if (osqp_update_data_mat(&trial_solver,p->px,NULL,36,p->ax,NULL,48) ||
        osqp_update_data_vec(&trial_solver,p->g,lo,hi)) {
        out->status=CTRL_QP_UPDATE_FAILED;
        return 0;
    }
    /* Native warm start continues from the preceding accepted transaction.
     * An explicit seed must also satisfy the current hard domain. */
    float force,torque;
    if (cold) osqp_cold_start(&trial_solver);
    if (seed && ctrl_qp_check(p,seed,&force,&torque) &&
        osqp_warm_start(&trial_solver,seed,NULL)) {
        out->status=CTRL_QP_RESET_FAILED;
        return 0;
    }
    trial_solver.settings->max_iter=(OSQPInt)s->max_iterations;
    const int rc=osqp_solve(&trial_solver);
    const OSQPInfo *info=trial_solver.info;
    out->native_status=info->status_val;
    out->iterate_count=(uint32_t)info->iter;
    out->primal=info->prim_res;
    out->dual=info->dual_res;
    out->flags=CTRL_QP_INPUT_CURRENT;
    if (isfinite(out->primal) && isfinite(out->dual)) out->flags|=CTRL_QP_RESIDUAL_VALID;
    switch (rc ? 0 : info->status_val) {
    case OSQP_MAX_ITER_REACHED: out->status=CTRL_QP_ITER_LIMIT; return 0;
    case OSQP_PRIMAL_INFEASIBLE: out->status=CTRL_QP_PRIMAL_INFEAS; return 0;
    case OSQP_DUAL_INFEASIBLE: out->status=CTRL_QP_DUAL_INFEAS; return 0;
    case OSQP_SOLVED_INACCURATE: out->status=CTRL_QP_SOLVED_INACCURATE; return 0;
    case OSQP_SOLVED: break;
    default: out->status=CTRL_QP_NUMERIC; return 0;
    }
    if (!(out->flags&CTRL_QP_RESIDUAL_VALID) ||
        !ctrl_qp_check(p,trial_solver.solution->x,&force,&torque)) {
        out->status=CTRL_QP_NUMERIC;
        return 0;
    }
    memcpy(out->x,trial_solver.solution->x,sizeof(out->x));
    out->status=CTRL_QP_SOLVED;
    out->flags|=CTRL_QP_CANDIDATE_VALID;
    s->cold_required=0;
    return 0;
}
