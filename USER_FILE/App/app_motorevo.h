/*
 * App 层：Motorevo 多电机控制状态机，参照 USER_FILE/App/app_motor 的组织方式。
 * 本工程 Motorevo 走 FDCAN3（CANFD），Bsp 适配见 bsp_can（后续接入）。
 * 可联动 g_motor_kill，使遥控 SD 与 Live Watch 急停同时作用于轮电机。
 * 依赖纯协议组件 motorevo_can；硬件收发、毫秒时基、临界区由 Bsp 注册。
 * 与原来的 mw_can/app_motor 使用不同符号，可并存；位置 rad、速度 rad/s、
 * 力矩 Nm 均沿用 Motorevo 关节输出侧定义，不能直接沿用旧工程 turns 单位。
 *
 * 接入顺序：
 * 1. Bsp 初始化 CAN/FDCAN，再填写 config[] 和 port，调用 app_motorevo_init。
 *    node=1..255；feedback_id 必须等于 Motor ID 或实际 CAN Master，并在总线上唯一。
 *    limits 必须填写电机参数 24..35 的实际量程；本 App 使能前还会逐一读回核验。
 * 2. Bsp 接收路径只把标准数据帧转换为 mr_frame_t，再调用 app_motorevo_recv。
 *    len 是实际字节数，不是 HAL DLC 编码；format/brs 按接收头填写。
 * 3. 调度器每 APP_MOTOREVO_PERIOD_MS 调用 app_motorevo_tick；禁止重入。
 * 4. 先保持 enable=0，等 online=1、phase=IDLE，再设置 mode、command 和 enable=1。
 *    默认 MIT；纯力矩控制设置 command.kp=command.kd=0，仅修改 command.torque。
 *    MIT 用 pos/vel/torque/kp/kd；Servo 用 pos/vel(非负限速)/kp/kd/vel_kp/vel_kd/ki；
 *    Velocity 用 vel/kp/kd/ki。模式切换先停机，读回确认后才发送对应格式。
 *    进入 RUN 的一拍会将 command.pos 改为当前反馈位置；实际位置目标须在 RUN 后发布。
 *
 * 本 App 使用单播（需要 260617 及以后固件），不自动保存 Flash、设零或校准。
 * 旧固件 CANFD 64 字节广播由 component 的 mr_make_broadcast 提供，不进入本状态机。
 * 原 bsp_can.c 的静态 can_tx 固定经典 CAN/8 字节、且发送返回 void，不能原样注册：
 * Bsp 应提供下面的 tx 签名，按 frame.format/brs/len 选择 HAL FDFormat/BRS/DLC，
 * 使用标准 ID，返回是否成功入队。硬件 RX 缓冲区应按总线最大帧长分配（FD 为 64）。
 * 同总线原有 MW 电机与新电机的收发 ID 不得重叠；不同格式须符合总线上实际设备配置。
 *
 * enter/leave 必须成对提供，并真正保护 RX ISR 与 tick 的共享缓存；
 * Cortex-M 可保存/恢复 PRIMASK，不能无条件开中断。若所有调用严格串行，可提供空实现。
 * 更新多字段 command 或同时写 mode/enable 时，上层使用同一临界区；volatile 不代替同步。
 * init 只能在启动时、接收中断尚未投递且电机失能时调用，成功后不能再次初始化。
 * 调试器 Live Watch 可修改 g_motorevo[i] 输入；输出由状态机管理。
 */
#ifndef APP_MOTOREVO_H
#define APP_MOTOREVO_H

#include <stdint.h>
#include "motorevo_can.h"

#ifdef __cplusplus
extern "C" {
#endif

#ifndef APP_MOTOREVO_MAX_MOTORS
#define APP_MOTOREVO_MAX_MOTORS 8u
#endif
#ifndef APP_MOTOREVO_PERIOD_MS
#define APP_MOTOREVO_PERIOD_MS 2u
#endif
#ifndef APP_MOTOREVO_RX_TIMEOUT_MS
#define APP_MOTOREVO_RX_TIMEOUT_MS 200u
#endif
#ifndef APP_MOTOREVO_STEP_TIMEOUT_MS
#define APP_MOTOREVO_STEP_TIMEOUT_MS 500u
#endif
#ifndef APP_MOTOREVO_RETRY_MS
#define APP_MOTOREVO_RETRY_MS 20u
#endif
#if APP_MOTOREVO_MAX_MOTORS < 1 || APP_MOTOREVO_MAX_MOTORS > 255
#error "APP_MOTOREVO_MAX_MOTORS must be 1..255"
#endif
#if APP_MOTOREVO_PERIOD_MS < 1 || APP_MOTOREVO_RETRY_MS < 1 || APP_MOTOREVO_RX_TIMEOUT_MS < 1 || APP_MOTOREVO_STEP_TIMEOUT_MS < 1
#error "Motorevo timing constants must be positive"
#endif

typedef enum {
    APP_MR_OFFLINE, APP_MR_IDLE, APP_MR_CONFIG, APP_MR_WAIT_ENABLE,
    APP_MR_RUN, APP_MR_SWITCH, APP_MR_FAULT
} app_motorevo_phase_t;

typedef enum {
    APP_MR_FAULT_NONE,
    APP_MR_FAULT_OFFLINE,
    APP_MR_FAULT_MOTOR,
    APP_MR_FAULT_BAD_MODE,
    APP_MR_FAULT_BAD_COMMAND,
    APP_MR_FAULT_RANGE_MISMATCH,
    APP_MR_FAULT_PARAM_TIMEOUT,
    APP_MR_FAULT_MODE_MISMATCH,
    APP_MR_FAULT_ENABLE_TIMEOUT,
    APP_MR_FAULT_DISABLE_TIMEOUT,
    APP_MR_FAULT_LOST_ENABLE,
    APP_MR_FAULT_TX,
    APP_MR_FAULT_KILLED
} app_motorevo_fault_t;

typedef struct {
    uint8_t bus;               /* 逻辑总线编号，由 Bsp 映射到硬件。 */
    uint8_t node;              /* Motor ID 1..255。 */
    uint16_t feedback_id;      /* 实际反馈 ID；不能多台共用同一总线/反馈 ID。 */
    mr_format_t format;        /* CANFD 的数据速率由 Bsp 配置；FD 帧使用 BRS。 */
    mr_limits_t limits;        /* 参数 24..35，依次 pos/vel/kp/kd/ki/torque 的 min/max。 */
} app_motorevo_config_t;

typedef struct {
    /* tx 必须非阻塞，且可在 enter/leave 临界区内调用；1=完整入队，0=失败。
     * 返回前复制 frame，不得保留栈上指针。
     * 必须保持同总线帧的提交顺序（尤其“中性目标 -> 使能”），使用 FIFO 或软件队列。
     * 同步软件回环不应当作电机响应；只能投递实际收到的标准数据帧。 */
    int (*tx)(void *user, uint8_t bus, const mr_frame_t *frame);
    uint32_t (*millis)(void *user); /* 单调毫秒，可 uint32_t 回绕，须能在 RX ISR 中调用。 */
    uint32_t (*enter)(void *user);
    void (*leave)(void *user, uint32_t key);
    void *user;
} app_motorevo_port_t;

typedef struct {
    uint8_t enable;              /* 输入，故障/断线/急停后必须先回 0 再置 1。 */
    mr_mode_t mode;              /* 输入，值就是参数 11：1 Servo、2 MIT、3 Velocity。 */
    mr_command_t command;        /* 输入；非有限值使状态机停机，有限值按通信范围饱和。 */
    uint8_t clear_error;         /* 输入：失能时写 1，成功发出一次清错后自动清零。 */
    app_motorevo_phase_t phase;  /* 以下均为输出。 */
    app_motorevo_fault_t fault;
    mr_mode_t active_mode;       /* 0=尚未经参数回包确认。 */
    mr_feedback_t fb;
    uint8_t online;
    uint8_t ranges_verified;     /* 12 个量程参数全部读回匹配后才为 1。 */
    uint32_t rx_count;           /* 仅运动反馈帧计数，参数响应不能喂在线检测。 */
    uint32_t undefined_status_count; /* 含手册未定义状态位的新反馈次数，只统计。 */
} app_motorevo_state_t;

extern volatile app_motorevo_state_t g_motorevo[APP_MOTOREVO_MAX_MOTORS];
extern volatile uint8_t g_motorevo_kill;

/* 返回 1 成功/0 参数非法。配置会复制；初始化失败不产生任何发送。
 * 量程须包含 0；kp/kd/ki 下界须为 0，保证中性目标的零增益可编码。 */
int app_motorevo_init(const app_motorevo_config_t *config, uint8_t count,
                      const app_motorevo_port_t *port);
/* Bsp RX 调用；返回 1=本模块接收，0=格式/地址无效。参数访问由本状态机独占。 */
int app_motorevo_recv(uint8_t bus, const mr_frame_t *frame);
void app_motorevo_tick(void);
/* app_motorevo_link_kill：绑定共享急停标志；源对象须在驱动运行期间始终有效。 */
void app_motorevo_link_kill(volatile uint8_t *src);
/* 只锁存事件，下一拍发失能；release 不会撤销尚未被 tick 处理的 kill 事件。
 * 直接修改 g_motorevo_kill 时需保持到至少一拍；异步保护应调用 kill()。
 * 解除保持后，必须再观察到 enable=0 才接受重新使能。 */
void app_motorevo_kill(void);
void app_motorevo_kill_release(void);
uint8_t app_motorevo_all_running(void);

#ifdef __cplusplus
}
#endif
#endif
