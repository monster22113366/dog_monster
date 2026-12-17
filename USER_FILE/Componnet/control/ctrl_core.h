#ifndef ROSYS_NEW_CTRL_API_H
#define ROSYS_NEW_CTRL_API_H

/* S04.02 standalone C11 interface draft. Internal ABI, not an RTT/wire layout.
 * Proposed S05 location: USER_FILE/Componnet/control/ctrl_core.h.
 * No HAL, POSIX, OSQP native header, dynamic allocation or implicit I/O. */
#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef float ctrl_real_t;     /* IEEE-754 binary32 verified by build/test */
typedef uint64_t ctrl_time_us_t; /* us, one monotonic local boot epoch (MCU or sim) */
typedef uint8_t CtrlLegMask;   /* bit per CtrlLegIndex; higher bits clear */
typedef uint8_t CtrlAxisMask;  /* bit (2*leg + joint), all 8 canonical axes */

enum { CTRL_NLEG=4, CTRL_NJ=2, CTRL_NAXIS=8, CTRL_NWRENCH=6,
       CTRL_QP_N=8, CTRL_QP_M=24, CTRL_QP_PNNZ=36, CTRL_QP_ANNZ=48 };
typedef enum { CTRL_LF=0, CTRL_RF=1, CTRL_LB=2, CTRL_RB=3 } CtrlLegIndex;
typedef enum { CTRL_HIP=0, CTRL_KNEE=1 } CtrlJointIndex;
enum { CTRL_MODE_PASSIVE=0, CTRL_MODE_STAND=2, CTRL_MODE_TROT=3 }; /* 1 reserved: legacy HOLD only */
enum { CTRL_PHASE_STANCE=0, CTRL_PHASE_SWING=1, CTRL_PHASE_SEARCH=2, CTRL_PHASE_LOADING=3 };
enum { CTRL_QP_NONE=0, CTRL_QP_SOLVED, CTRL_QP_SOLVED_INACCURATE,
       CTRL_QP_ITER_LIMIT, CTRL_QP_PRIMAL_INFEAS, CTRL_QP_DUAL_INFEAS,
       CTRL_QP_INPUT_INVALID, CTRL_QP_UPDATE_FAILED, CTRL_QP_RESET_FAILED,
       CTRL_QP_NUMERIC, CTRL_QP_BUDGET };
enum { CTRL_OUTPUT_NONE=0, CTRL_OUTPUT_CANDIDATE, CTRL_OUTPUT_PROJECTED,
       CTRL_OUTPUT_REQUEST_DEGRADE, CTRL_OUTPUT_CONFIG_ERROR };
enum { CTRL_STAGE_PASSIVE, CTRL_STAGE_PREPARE, CTRL_STAGE_RISE,
       CTRL_STAGE_TRANSFER, CTRL_STAGE_STAND, CTRL_STAGE_TROT, CTRL_STAGE_UNLOAD, CTRL_STAGE_LOWER };
enum { CTRL_ACTION_NORMAL=0, CTRL_ACTION_HOLD_EXISTING, CTRL_ACTION_REQUEST_PASSIVE,
       CTRL_ACTION_INHIBIT, CTRL_ACTION_PREPARE }; /* advises App; does not drive hardware */
enum { CTRL_OBS_VALID=1u<<0, CTRL_OBS_SOURCE_TIME_VALID=1u<<1,
       CTRL_OBS_LOCAL_OBS_TIME_VALID=1u<<2, CTRL_OBS_EPOCH_MATCH=1u<<3 };
enum { CTRL_SENSOR_NONE=0, CTRL_SENSOR_IMU, CTRL_SENSOR_SHS_IDLE_SDO,
       CTRL_SENSOR_SHS_RUN_PAIR, CTRL_SENSOR_SIMULATED_SENSOR, CTRL_SENSOR_SHS_IQ };
enum { CTRL_BODY_RP=1u<<0, CTRL_BODY_YAW_REL=1u<<1, CTRL_BODY_YAW_ABS=1u<<2,
       CTRL_BODY_OMEGA=1u<<3, CTRL_BODY_V=1u<<4, CTRL_BODY_HEIGHT=1u<<5,
       CTRL_BODY_POS_REL=1u<<6, CTRL_BODY_GROUND_NORMAL=1u<<7 };
enum { CTRL_PARAM_CALIBRATED=1u, CTRL_PARAM_FLAT_GROUND=2u };
enum { CTRL_REASON_TIME=1u, CTRL_REASON_SENSOR=2u, CTRL_REASON_MODE=4u,
       CTRL_REASON_SUPPORT=8u, CTRL_REASON_QP=16u, CTRL_REASON_SWING=32u,
       CTRL_REASON_CAPACITY=64u, CTRL_REASON_SEARCH=128u, CTRL_REASON_STOP=256u,
       CTRL_REASON_PARAMETERS=512u, CTRL_REASON_LIFTOFF=1024u, CTRL_REASON_RECOVERY=2048u };
enum { CTRL_EVIDENCE_IQ_PROXY=1u, CTRL_EVIDENCE_TORQUE=2u };
enum { CTRL_CONTACT_TOUCH=1u<<0, CTRL_CONTACT_LOAD=1u<<1, CTRL_CONTACT_STATIC=1u<<2 };
enum { CTRL_TIME_ENTRY_VALID=1u<<0, CTRL_TIME_DT_VALID=1u<<1,
       CTRL_TIME_DISCONTINUITY=1u<<2 };
enum { CTRL_ACT_ACCEPTED_BY_APP=1u<<0, CTRL_ACT_ENQUEUE_KNOWN=1u<<1,
       CTRL_ACT_ENQUEUED=1u<<2, CTRL_ACT_LIMIT_APPLIED=1u<<3 };
enum { CTRL_QP_CANDIDATE_VALID=1u<<0, CTRL_QP_RESIDUAL_VALID=1u<<1,
       CTRL_QP_TIME_VALID=1u<<2, CTRL_QP_INPUT_CURRENT=1u<<3 };

typedef struct {
    ctrl_time_us_t obs_us;      /* adapter observation/publication; not inferred source time */
    ctrl_time_us_t sample_us;   /* optional producer-certified time translated to same epoch */
    uint32_t seq;               /* increments at NEW samples; uint32 wrap OK */
    uint8_t flags;              /* CTRL_OBS_* */
    uint8_t source;             /* CTRL_SENSOR_*; sources must not be silently interchanged */
} CtrlObs;

typedef struct {
    ctrl_time_us_t entry_us;    /* actual tick entry capture, not wall/UTC */
    uint32_t tick_id;           /* consumed control callbacks, uint32 wrap */
    uint32_t dt_obs_us;         /* measured tick-to-tick elapsed; flags qualify */
    uint8_t flags;              /* CTRL_TIME_*; invalid time is not a 0-ms observation */
} CtrlTickTime;

typedef struct { CtrlObs stamp; ctrl_real_t x; } CtrlSample1;
typedef struct { CtrlObs stamp; ctrl_real_t v[3]; } CtrlSample3;
typedef struct {
    CtrlSample3 specific_force_b_m_s2;
    CtrlSample3 gyro_b_rad_s;
    CtrlObs baseline_rp_stamp;
    ctrl_real_t baseline_roll_pitch_rad[2]; /* legacy KF, RP only; no fabricated yaw */
} CtrlImuInput;

typedef struct {
    CtrlSample1 rotor_pos_rad, rotor_vel_rad_s; /* rotor side, zero separate */
    CtrlSample1 iq_a;                          /* slow, not contact truth */
    CtrlSample1 rotor_tau_meas_nm;             /* optional genuine measured/qualified torque */
    CtrlObs phase_stamp;
    uint32_t fault_bits;
    uint8_t online, ready_to_command, zero_source_qualified, drive_idle_or_preparing;
} CtrlMotorInput;

typedef struct {
    ctrl_real_t theta_zero_rotor_rad[CTRL_NAXIS];
    CtrlAxisMask known_mask;
    uint32_t zero_epoch;        /* owned by original zeroing authority; reset caches on change */
} CtrlZeroInput;

typedef struct {
    uint32_t requested_for_tick; /* must be n−1 on incoming feedback, never infer from receipt */
    CtrlObs stamp;
    ctrl_real_t tau_q_accepted_nm[CTRL_NAXIS];  /* app accepted command, joint units */
    ctrl_real_t tau_r_command_nm[CTRL_NAXIS];   /* actual prepared driver payload intent */
    uint8_t axis_flags[CTRL_NAXIS];             /* no ACK or mechanical torque implied */
} CtrlActuatorFeedback;

typedef struct {
    CtrlObs stamp;
    ctrl_real_t vx_ref_m_s, yaw_rate_ref_rad_s; /* +forward heading and +world up angular axis */
    ctrl_real_t height_ref_m;                 /* relative to support ground reference, optional */
    uint8_t mode_request;                     /* CTRL_MODE_* only */
    uint8_t height_valid;
    uint8_t source_armed;                     /* does not bypass physical App interlocks */
} CtrlTaskCommand;

typedef struct {
    CtrlAxisMask valid_mask;
    ctrl_real_t tau_lo_q_nm[CTRL_NAXIS], tau_hi_q_nm[CTRL_NAXIS];
    /* Producer uses current certified intersection of limits, not raw 15 Nm. */
} CtrlEffortLimit;

typedef struct {
    uint32_t fault_bits;
    uint8_t output_permitted, emergency_stop, rc_fresh, zero_complete;
    CtrlAxisMask ready_mask; /* authoritative App SHS readiness, not L6/contact estimate */
} CtrlAppSafety;

typedef struct {
    CtrlTickTime time;
    CtrlImuInput imu;
    CtrlMotorInput motor[CTRL_NAXIS];
    CtrlZeroInput zero;
    CtrlActuatorFeedback previous_actuation;
    CtrlTaskCommand task;
    CtrlEffortLimit effort_q;
    CtrlAppSafety safety;
    CtrlSample3 terrain_normal_w; /* optional validated model/estimator; absent ≠ auto-IMU normal */
} CtrlTickInput;

typedef struct {
    ctrl_real_t q_rad[CTRL_NAXIS], dq_rad_s[CTRL_NAXIS];
    CtrlAxisMask q_valid_mask, dq_valid_mask, position_safe_mask;
    CtrlLegMask branch_safe_mask;
} CtrlJointState; /* consumes current input/zero; retain corresponding CtrlObs references via indices */

typedef struct {
    ctrl_real_t p_l_xz_m[2], v_l_xz_m_s[2], j_l_m_per_rad[2][2];
    ctrl_real_t p_from_hip_b_m[3]; /* closed-chain point offset expressed in B */
    ctrl_real_t r_from_com_w_m[3]; /* world vector for wrench; includes current CoM offset */
    uint8_t fk_valid, j_valid, v_valid, r_w_valid;
} CtrlFootState;

typedef struct {
    ctrl_real_t r_wb[3][3];        /* row-major, vector v_W=R_WB*v_B */
    ctrl_real_t omega_w_rad_s[3];
    ctrl_real_t com_pos_w_m[3], com_vel_w_m_s[3], height_over_support_m;
    ctrl_real_t ground_n_w[3];    /* outward unit ground normal, NEVER rotate gravity to assume n */
    /* velocity_us is the oldest motor observation in the last support correction.
     * The velocity is propagated to the current tick, as is the relative position. */
    ctrl_time_us_t rp_us, yaw_us, omega_us, velocity_us, height_us, pos_us, ground_us;
    uint32_t valid;               /* CTRL_BODY_*; independent known bits */
} CtrlBodyState;

typedef struct {
    ctrl_time_us_t obs_us[3];   /* ordered Touch, Load, Static evidence observation times */
    ctrl_real_t confidence[3];  /* [0,1], engineering confidence not calibrated probability */
    ctrl_real_t normal_proxy_n;
    uint32_t evidence_bits;    /* bit register defined in diagnostic schema, not direct contact switch */
    uint8_t known_bits, asserted_bits; /* CTRL_CONTACT_*; asserted ⊆ known */
} CtrlContactEstimate;

typedef struct {
    ctrl_real_t p_ref_l_xz_m[2], v_ref_l_xz_m_s[2];
    uint8_t p_valid, v_valid;
} CtrlSwingRef;

typedef struct {
    ctrl_real_t q_ref_rad[2], dq_ref_rad_s[2]; /* HIP,KNEE; position and velocity feed PD */
    uint8_t q_valid, dq_valid, dls_used, admitted, limited;
} CtrlSwingJointRef;

typedef struct {
    uint8_t leg_phase[CTRL_NLEG], active_diagonal; /* 0=LF+RB,1=RF+LB,2=none */
    CtrlLegMask planned_mask, trusted_mask, admitted_mask;
    ctrl_real_t load_alpha[CTRL_NLEG]; /* [0,1]; used ONCE in support normal cap */
    ctrl_real_t phase01[CTRL_NLEG], cadence_hz, duty01, step_length_m, swing_height_m;
    CtrlSwingRef swing[CTRL_NLEG];
    uint32_t liftoff_block_bits;
    uint8_t preparation_blocks; /* schedule, entry, observation, load, force LP, speed, pitch */
    ctrl_real_t candidate[5], active_placement_m, motion_pressure;
    uint8_t adaptation_valid, liftoff_admitted;
} CtrlGaitPlan;

typedef struct { ctrl_real_t fm[6]; } CtrlWrench; /* [Fx,Fy,Fz,Mx,My,Mz], W at CoM, N/Nm */

typedef struct {
    ctrl_real_t px[CTRL_QP_PNNZ], ax[CTRL_QP_ANNZ]; /* fixed CSC values, zero-based indexes in note */
    ctrl_real_t g[CTRL_QP_N], lo[CTRL_QP_M], hi[CTRL_QP_M];
    uint32_t lo_exists, hi_exists; /* bit per row; no sentinel Inf is needed in the pure contract */
    uint32_t tick_id;              /* the transaction identity */
} CtrlQpInput;

typedef struct {
    ctrl_real_t x[CTRL_QP_N];       /* solver trial only; not automatically hardware admissible */
    ctrl_real_t primal, dual;     /* solver-space residuals; do not call them physical residuals */
    uint32_t iterate_count, tick_id, solve_us;
    int32_t native_status;
    uint8_t status, flags;        /* CTRL_QP_* */
} CtrlQpSolveResult;

typedef struct {
    void *ctx; /* one exclusive mutable workspace obtained by platform/host adapter */
    int (*reset)(void *ctx); /* return 0 if ready; invalidate prior solution on failure */
    int (*solve_current)(void *ctx, const CtrlQpInput *, const ctrl_real_t warm_x[CTRL_QP_N],
                         CtrlQpSolveResult *);
    /* Null warm_x requests cold start. Caller validates per-tick identity, matrix updates,
       flags, physical bounds/residual; no output on partial failure.
       solve_current returns 0 when status is written, <0 only for provider-level failure. */
} CtrlQpProvider;

typedef struct {
    ctrl_real_t force_w_n[CTRL_NLEG][3]; /* prior approved active GRF estimate in W, not sensor truth */
    ctrl_time_us_t approved_us;
    CtrlWrench achieved, residual;          /* residual=desired−achieved, full 6 physical axes */
    uint32_t decision_tick;
    CtrlLegMask admitted_mask;
    uint8_t valid, qp_status;
} CtrlSupportHistory;

typedef struct {
    CtrlWrench desired, allocated, residual; /* Wx transfer uses same CoM and world frame */
    ctrl_real_t force_axis[CTRL_QP_N];      /* approved local 2D components (if valid) */
    ctrl_real_t force_w_n[CTRL_NLEG][3];   /* physical active GRF (not measured) */
    ctrl_real_t tau0_q_nm[CTRL_NAXIS], tau_qp_q_nm[CTRL_NAXIS], tau_candidate_q_nm[CTRL_NAXIS];
    ctrl_real_t max_force_violation_n, max_tau_violation_nm;
    CtrlAxisMask torque_valid_mask;
    CtrlLegMask support_mask;
    uint8_t wrench_valid, force_valid, quality;   /* CTRL_OUTPUT_* */
    uint32_t reason_bits;
} CtrlSupportOutput;

typedef struct {
    ctrl_real_t touch_on_conf, touch_off_conf, load_on_conf, load_off_conf;
    ctrl_real_t static_on_conf, static_off_conf;
    ctrl_real_t static_v_on_m_s, static_v_off_m_s;
    ctrl_real_t near_ground_m, load_min_n, slip_gate_m_s;
    ctrl_real_t iq_idle_a[CTRL_NAXIS], iq_motion_floor_a; /* optional slow corroboration */
    ctrl_real_t iq_kt_nm_a, proxy_damping_m_rad, proxy_max_dq_rad_s, proxy_normal_fraction;
    uint32_t iq_pair_skew_us, iq_pair_gap_us;
    uint32_t evidence_max_us, iq_max_us, touch_debounce_us, load_debounce_us, static_debounce_us;
} CtrlContactConfig;

enum { CTRL_ADAPT_TIMING=1, CTRL_ADAPT_PLACEMENT=2, CTRL_ADAPT_CLEARANCE=4,
       CTRL_ADAPT_ALL=7 };

typedef struct {
    ctrl_real_t cadence_lo_hz, cadence_hi_hz, duty_lo01, duty_hi01;
    ctrl_real_t step_max_m, swing_height_lo_m, swing_height_hi_m, search_drop_max_m;
    ctrl_real_t speed_max_m_s, speed_slew_m_s2;
    uint32_t unload_us, load_us, search_max_us;
    /* Parameters common to the executor and the fixed policy baseline. */
    ctrl_real_t fixed_cadence_hz, fixed_duty01, fixed_lift_m;
    ctrl_real_t stride_time_s, placement_bias_m, placement_feedback_s, retreat_placement_limit_m;
    uint8_t adapt_mask;
    ctrl_real_t flight_drop_m, transfer_shear_n, swing_kp_nm_per_rad, swing_kd_nm_s_per_rad;
    ctrl_real_t trot_forward_max_m_s, trot_reverse_max_m_s, trot_yaw_max_rad_s;
    ctrl_real_t trot_forward_kd_n_s_per_m, trot_center_kp_n_per_m;
    ctrl_real_t trot_low_speed_feed_n, adapt_speed_scale_m_s, trot_support_relief_n;
    ctrl_real_t trot_pitch_kp_nm_per_rad, trot_pitch_kd_nm_s_per_rad, trot_yaw_kd_nm_s_per_rad;
} CtrlGaitConfig;

typedef struct {
    CtrlContactConfig contact;
    CtrlGaitConfig gait;
    ctrl_real_t hip_b_m[CTRL_NLEG][3], link_l1_m[CTRL_NLEG], link_l2_m[CTRL_NLEG];
    ctrl_real_t leg_length_min_m[CTRL_NLEG], leg_length_max_m[CTRL_NLEG];
    ctrl_real_t fold_q_rad[CTRL_NAXIS], gear_ratio[CTRL_NAXIS];
    int8_t rotor_to_joint_sign[CTRL_NAXIS], leg_x_sign[CTRL_NLEG];
    ctrl_real_t mass_kg, com_from_b_m[3], nominal_dt_s;
    ctrl_real_t gravity_m_s2, friction_mu[CTRL_NLEG], normal_cap_n[CTRL_NLEG];
    ctrl_real_t swing_kp_nm_per_rad[CTRL_NAXIS], swing_kd_nm_s_per_rad[CTRL_NAXIS];
    ctrl_real_t q_lim_lo_rad[CTRL_NAXIS], q_lim_hi_rad[CTRL_NAXIS], dq_max_rad_s[CTRL_NAXIS];
    ctrl_real_t kp_lin_n_per_m[3], kd_lin_n_s_per_m[3], kp_rot_nm_per_rad[3], kd_rot_nm_s_per_rad[3];
    ctrl_real_t wrench_weight_diag[CTRL_NWRENCH], wrench_scale[CTRL_NWRENCH];
    ctrl_real_t qp_force_penalty, qp_delta_penalty, dls_lambda_m_per_rad;
    uint32_t max_motor_age_us, max_imu_age_us, max_rc_age_us, max_guard_age_us, max_tick_gap_us;
    ctrl_real_t support_fz_error_n, support_roll_pitch_error_nm;
    uint32_t fallback_us, degrade_exit_us, passive_lower_us, lower_height_ramp_us;
    uint32_t prepare_us, rise_min_us, transfer_us, load_wait_us;
    ctrl_real_t rise_height_min_m, rise_height_max_m;
    /* A zero proportional gain selects the base feedback gains for that
     * axis/phase. A zero center gain disables the footprint correction. */
    ctrl_real_t rise_kp_nm_per_rad, rise_kd_nm_s_per_rad;
    ctrl_real_t lower_kp_nm_per_rad, lower_kd_nm_s_per_rad;
    ctrl_real_t lower_height_m, lower_transfer_q_rad[2], lower_rest_q_rad[2];
    ctrl_real_t stand_center_kp_n_per_m;
    ctrl_real_t stand_height_kp_n_per_m, stand_height_kd_n_s_per_m;
    ctrl_real_t stand_roll_kp_nm_per_rad, stand_roll_kd_nm_s_per_rad;
    uint32_t phys_parameter_valid_bits, parameter_version; /* document provenance; no uncalibrated actuation */
} CtrlConfig;

/* Storage layout draft: allocation is always static (caller-owned) or in host fixture;
 * finalize exact persistent module state fields in S05 and adjust size/stack checks,
 * never memcpy/reinitialize the entire object per tick. No relying on struct padding
 * for wire format. */
typedef struct {
    const CtrlConfig *params; /* immutable while enabled; no per-tick copy */
    CtrlQpProvider qp;
    uint32_t (*cycle_clock)(void); /* optional platform instrumentation */
    CtrlSupportHistory prev_support, pending_support;
    ctrl_real_t pending_tau[CTRL_NAXIS];
    ctrl_real_t posture_from[CTRL_NAXIS], posture_to[CTRL_NAXIS], posture_dq[CTRL_NAXIS];
    ctrl_real_t lower_start_height_m;
    ctrl_time_us_t posture_since_us;
    uint32_t posture_duration_us;
    uint8_t stage, load_started;
    ctrl_time_us_t load_since_us, loaded_obs_us[CTRL_NLEG], touchdown_us[CTRL_NLEG];
    uint8_t load_samples[CTRL_NLEG], contact_source[CTRL_NLEG];
    ctrl_time_us_t contact_last_us[CTRL_NLEG];
    ctrl_real_t contact_normal[CTRL_NLEG];
    ctrl_time_us_t phase_entry_us[CTRL_NLEG], velocity_support_us, height_support_us;
    ctrl_real_t swing_start_l_xz_m[CTRL_NLEG][2], swing_goal_l_xz_m[CTRL_NLEG][2];
    ctrl_real_t swing_start_v_l_xz_m_s[CTRL_NLEG][2], landing_probe_m[CTRL_NLEG];
    ctrl_real_t velocity_filter_w_m_s[3], relative_position_w_m[3], yaw_relative_rad;
    ctrl_time_us_t adapt_us;
    uint64_t last_liftoff_us;
    ctrl_real_t measured_half_period_s;
    ctrl_real_t adaptation[5], motion_pressure, contact_pressure, terrain_adjust_m, active_placement_m;
    uint8_t adaptation_ready, adaptation_initialized;
    uint64_t swing_not_before_us, gait_settle_since_us;
    ctrl_real_t active_gait_param[4]; /* cadence_hz,duty01,step_length_m,swing_height_m */
    ctrl_time_us_t last_us, failure_since_us, last_approved_us, stop_since_us, support_deficit_since_us;
    ctrl_time_us_t contact_update_us[CTRL_NLEG], static_since_us[CTRL_NLEG];
    uint32_t contact_sequences[CTRL_NLEG][2], retired_velocity_seq[CTRL_NAXIS];
    uint8_t retired_velocity_source[CTRL_NAXIS], retired_velocity_mask;
    uint8_t contact_seen_mask, contact_known[CTRL_NLEG];
    uint8_t estimate_seeded, velocity_seeded;
    ctrl_real_t reference_speed, predicted_height;
    uint8_t diagonal, unloading, in_flight, left_ground_mask, failing;
    uint32_t last_tick, zero_epoch;
    uint8_t leg_phase[CTRL_NLEG], active_mode, initialized;
} CtrlState;

typedef struct {
    CtrlJointState joint;
    CtrlFootState foot[CTRL_NLEG];
    CtrlBodyState body;
    CtrlContactEstimate contact[CTRL_NLEG];
    CtrlGaitPlan plan;
    CtrlSwingJointRef swing_q[CTRL_NLEG];
    CtrlQpInput qp;
    ctrl_real_t force_basis_w[CTRL_NLEG][3][2]; /* per-leg [e_perp,e_parallel] basis */
    ctrl_real_t wrench_map[CTRL_NWRENCH][CTRL_QP_N]; /* physical W; no duplicate CSC */
    CtrlQpSolveResult trial;
    CtrlSupportOutput support;
    ctrl_real_t weighted_residual;
    ctrl_real_t posture_tau[CTRL_NAXIS], support_blend, height_ref_used_m;
    uint8_t posture_active, wrench_within_tolerance;
    uint32_t stage_cycles[5]; /* joints, estimate, gait/guard, assembly, solve */
} CtrlFrameWorkspace; /* one staging allocation, writer=control tick, overwritten next call */

typedef struct {
    uint32_t tick_id, reason_bits;
    ctrl_real_t tau_candidate_q_nm[CTRL_NAXIS];
    CtrlAxisMask torque_valid_mask;
    uint8_t approved_mode, next_action, quality, stage;
} CtrlTickOutput; /* candidate only, App remains final interlock and hardware command owner */

int ctrl_init(CtrlState *, const CtrlConfig *, const CtrlQpProvider *);
int ctrl_reset(CtrlState *, uint32_t zero_epoch);
int ctrl_step(CtrlState *, const CtrlTickInput *, CtrlFrameWorkspace *, CtrlTickOutput *);
/* ctrl_step returns 0 if a structured result is written (including inhibit/degrade),
 * negative only for malformed/null implementation-level input, no enabled command. */

#ifdef __cplusplus
} /* extern "C" */
#endif
#endif
