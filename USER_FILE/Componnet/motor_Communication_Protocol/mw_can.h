#ifndef MW_CAN_H
#define MW_CAN_H
/* 使用示例（HAL 类型仅出现在应用代码中）：
 * static void tx(uint8_t bus, uint16_t id, const uint8_t data[8]) {
 *     app_can_send(bus, id, data); // 应用负责 DLC=8、帧类型、邮箱和锁
 * }
 * void app_init(void) { mw_init(tx); }
 * void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan) {
 *     CAN_RxHeaderTypeDef h; uint8_t data[8];
 *     if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &h, data) == HAL_OK &&
 *         h.IDE == CAN_ID_STD && h.RTR == CAN_RTR_DATA)
 *         mw_recv(app_bus(hcan), (uint16_t)h.StdId, data, (uint8_t)h.DLC);
 * }
 * void app_tick(void) {
 *     mw_vel(0, 1, 2.0f, 0.0f);
 *     const mw_motor_t *m = mw_get(0, 1); // 根据 rx_count 判断超时
 *     (void)m;
 * }
 * 假设小端、32 位 IEEE-754 float；普通位置/速度单位 turns / turns/s。
 * 回调同步消费 data；接收与读取并发时，由应用保护状态快照。
 */
#include <stdint.h>
#include <string.h>
#ifndef MW_BUS_NUM
#define MW_BUS_NUM 4
#endif
#ifndef MW_NODE_NUM
#define MW_NODE_NUM 16
#endif
#if MW_BUS_NUM < 1 || MW_BUS_NUM > 255 || MW_NODE_NUM < 1 || MW_NODE_NUM > 64
#error "MW_BUS_NUM must be 1..255; MW_NODE_NUM must be 1..64"
#endif

typedef enum {
    MW_CMD_HEARTBEAT=0x01, MW_CMD_ESTOP=0x02, MW_CMD_ERROR=0x03,
    MW_CMD_RXSDO=0x04, MW_CMD_TXSDO=0x05, MW_CMD_NODE_ID=0x06,
    MW_CMD_STATE=0x07, MW_CMD_ENCODER=0x09,
    MW_CMD_COUNT=0x0a, MW_CMD_MODE=0x0b, MW_CMD_POS=0x0c,
    MW_CMD_VEL=0x0d, MW_CMD_TORQUE=0x0e, MW_CMD_LIMITS=0x0f,
    MW_CMD_ANTICOGGING=0x10, MW_CMD_TRAJ_VEL=0x11, MW_CMD_TRAJ_ACCEL=0x12,
    MW_CMD_TRAJ_INERTIA=0x13, MW_CMD_IQ=0x14, MW_CMD_REBOOT=0x16,
    MW_CMD_BUS=0x17, MW_CMD_CLEAR_ERRORS=0x18, MW_CMD_LINEAR_COUNT=0x19,
    MW_CMD_POS_GAIN=0x1a, MW_CMD_VEL_GAIN=0x1b, MW_CMD_TORQUES=0x1c,
    MW_CMD_POWERS=0x1d, MW_CMD_DISABLE_CAN=0x1e, MW_CMD_SAVE=0x1f
} mw_cmd_t;
typedef enum {
    MW_STATE_UNDEFINED=0, MW_STATE_IDLE=1, MW_STATE_STARTUP=2,
    MW_STATE_FULL_CALIB=3, MW_STATE_MOTOR_CALIB=4, MW_STATE_INDEX_SEARCH=6,
    MW_STATE_OFFSET_CALIB=7, MW_STATE_CLOSED_LOOP=8, MW_STATE_LOCKIN=9,
    MW_STATE_DIR_FIND=10, MW_STATE_HOMING=11, MW_STATE_HALL_POLARITY=12,
    MW_STATE_HALL_PHASE=13, MW_STATE_ANTICOGGING=14
} mw_state_t;
typedef enum { MW_CTRL_VOLTAGE=0, MW_CTRL_TORQUE=1, MW_CTRL_VEL=2, MW_CTRL_POS=3 } mw_control_t;
typedef enum {
    MW_INPUT_IDLE=0, MW_INPUT_DIRECT=1, MW_INPUT_VEL_RAMP=2,
    MW_INPUT_POS_FILTER=3, MW_INPUT_TRAP=5, MW_INPUT_TORQUE_RAMP=6
} mw_input_t;
typedef struct {
    uint32_t axis_error;
    uint8_t state, motor_err, encoder_err, controller_err, system_err, traj_done, life;
    uint32_t error;
    float pos, vel;
    int32_t shadow_count, count_in_cpr;
    float iq_set, iq_meas, bus_v, bus_i, torque_set, torque, elec_power, mech_power;
    uint32_t rx_count;
} mw_motor_t;
typedef void (*mw_tx_fn)(uint8_t bus, uint16_t can_id, const uint8_t data[8]);
void mw_init(mw_tx_fn tx);
const mw_motor_t *mw_get(uint8_t bus, uint8_t node);
void mw_send(uint8_t bus, uint8_t node, uint8_t cmd, const void *payload, uint8_t len);
void mw_recv(uint8_t bus, uint16_t can_id, const uint8_t *data, uint8_t len);

static inline void mw_estop(uint8_t b, uint8_t n)
{ mw_send(b, n, MW_CMD_ESTOP, NULL, 0); }
static inline void mw_set_state(uint8_t b, uint8_t n, uint32_t state)
{ mw_send(b, n, MW_CMD_STATE, &state, 4); }
static inline void mw_set_mode(uint8_t b, uint8_t n, uint32_t ctrl, uint32_t input)
{ uint32_t p[2] = {ctrl, input}; mw_send(b, n, MW_CMD_MODE, p, 8); }
static inline void mw_set_limits(uint8_t b, uint8_t n, float vel, float cur)
{ float p[2] = {vel, cur}; mw_send(b, n, MW_CMD_LIMITS, p, 8); }
/* vel_ff: 0.001 turns/s；tq_ff: 0.001 Nm。 */
static inline void mw_pos(uint8_t b, uint8_t n, float pos, int16_t vel_ff, int16_t tq_ff)
{ uint8_t p[8]; memcpy(p, &pos, 4); memcpy(p+4, &vel_ff, 2); memcpy(p+6, &tq_ff, 2); mw_send(b, n, MW_CMD_POS, p, 8); }
static inline void mw_vel(uint8_t b, uint8_t n, float vel, float tq_ff)
{ float p[2] = {vel, tq_ff}; mw_send(b, n, MW_CMD_VEL, p, 8); }
static inline void mw_torque(uint8_t b, uint8_t n, float tq)
{ mw_send(b, n, MW_CMD_TORQUE, &tq, 4); }
static inline void mw_set_traj_vel(uint8_t b, uint8_t n, float v)
{ mw_send(b, n, MW_CMD_TRAJ_VEL, &v, 4); }
static inline void mw_set_traj_accel(uint8_t b, uint8_t n, float acc, float dec)
{ float p[2] = {acc, dec}; mw_send(b, n, MW_CMD_TRAJ_ACCEL, p, 8); }
static inline void mw_set_traj_inertia(uint8_t b, uint8_t n, float j)
{ mw_send(b, n, MW_CMD_TRAJ_INERTIA, &j, 4); }
static inline void mw_set_pos_gain(uint8_t b, uint8_t n, float g)
{ mw_send(b, n, MW_CMD_POS_GAIN, &g, 4); }
static inline void mw_set_vel_gain(uint8_t b, uint8_t n, float g, float ig)
{ float p[2] = {g, ig}; mw_send(b, n, MW_CMD_VEL_GAIN, p, 8); }
static inline void mw_clear_errors(uint8_t b, uint8_t n)
{ mw_send(b, n, MW_CMD_CLEAR_ERRORS, NULL, 0); }
static inline void mw_reboot(uint8_t b, uint8_t n)
{ mw_send(b, n, MW_CMD_REBOOT, NULL, 0); }
static inline void mw_save_config(uint8_t b, uint8_t n)
{ mw_send(b, n, MW_CMD_SAVE, NULL, 0); }
/* ERROR 请求默认查询 motor error；其他类型可用 mw_send 指定首字节。 */
static inline void mw_request(uint8_t b, uint8_t n, uint8_t cmd)
{ mw_send(b, n, cmd, NULL, 0); }
#endif
