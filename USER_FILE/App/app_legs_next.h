#ifndef APP_LEGS_NEXT_H
#define APP_LEGS_NEXT_H
#include <stdint.h>

typedef struct {
    uint32_t tick,reason,body_valid,iterations,stage_cycles[5],elapsed_us;
    uint32_t ordinary_peak_us,transition_peak_us,motor_age_us[8],imu_age_us;
    uint32_t transition_count,last_event_reason,last_event_tick,iq_age_us[8],evidence[4];
    uint8_t stage,trial_flags,wrench_valid,q_ref_mask,adaptation_valid,planned_mask,trusted_mask,liftoff_admitted;
    float candidate[5],placement,pressure,iq[8],normal_proxy_n[4];
    uint8_t mode_request,mode_effective,committed,phase[4],support_mask,qp_status,quality;
    uint8_t contact_known[4],contact_asserted[4],clip_mask;
    float alpha[4],confidence[4][3],cadence,duty,step,height;
    float wrench[6],residual[6],weighted_residual,primal,dual;
    float q_ref[8],dq_ref[8],tau0[8],tau_qp[8],tau_candidate[8],tau_accepted[8];
} AppNextDebug;

extern AppNextDebug g_next_ctrl;
void app_legs_next_init(void);
void app_legs_next_tick_entry(int timed,uint32_t cycles,uint32_t tick);
uint8_t app_legs_next_step(int running,int motor_fault,int zero_pending);
#endif
