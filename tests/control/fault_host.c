#include "osqp.h"
#include <stddef.h>
static int planned;
static int partial_matrix;
void sq_test_inject_vector_failure_once(void) { planned=1; }
void sq_test_inject_matrix_failure_once(void) { partial_matrix=1; }
OSQPInt __real_osqp_update_data_vec(OSQPSolver*,const OSQPFloat*,const OSQPFloat*,const OSQPFloat*);
OSQPInt __wrap_osqp_update_data_vec(OSQPSolver*s,const OSQPFloat*q,const OSQPFloat*l,const OSQPFloat*u){
    if(planned){planned=0;return 97;}
    return __real_osqp_update_data_vec(s,q,l,u);
}
OSQPInt __real_osqp_update_data_mat(OSQPSolver *,const OSQPFloat *,const OSQPInt *,OSQPInt,
                                   const OSQPFloat *,const OSQPInt *,OSQPInt);
OSQPInt __wrap_osqp_update_data_mat(OSQPSolver *solver,const OSQPFloat *p,const OSQPInt *pi,OSQPInt pn,
                                   const OSQPFloat *a,const OSQPInt *ai,OSQPInt an) {
    if (partial_matrix) {
        partial_matrix=0;
        /* Publish the new Hessian only. The caller must treat this mixed
         * workspace as unusable until the next complete update. */
        (void)__real_osqp_update_data_mat(solver,p,pi,pn,NULL,NULL,0);
        return 98;
    }
    return __real_osqp_update_data_mat(solver,p,pi,pn,a,ai,an);
}
