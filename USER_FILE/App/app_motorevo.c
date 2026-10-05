/*
 * Motorevo App：管理运行状态、参数确认、在线检测和故障锁存。
 * 本工程 Motorevo 走 FDCAN3（CANFD），Bsp 适配见 bsp_can（后续接入）。
 * 通过共享 g_motor_kill 指针联动遥控 SD 与 Live Watch 急停，不依赖原电机硬件接口。
 * Component 只编解码；所有硬件相关动作由 app_motorevo_port_t 交给 Bsp。
 * 无动态内存、无阻塞等待；RX ISR 仅更新邮箱，tick 推进状态机。
 */
#include "app_motorevo.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

/* RX 邮箱。 */
typedef struct {
    mr_frame_t frame;
    mr_param_t param;
    uint32_t time, count, param_count;
    uint8_t have_frame;
} rx_mailbox_t;

/* 每台电机的运行状态。 */
typedef struct {
    app_motorevo_config_t cfg;
    rx_mailbox_t rx;           /* 仅通过 port 临界区读写。 */
    mr_feedback_t fb;
    app_motorevo_phase_t phase;
    app_motorevo_fault_t fault;
    mr_mode_t active_mode, pending_mode;
    uint32_t phase_time, stop_rx, enable_rx;
    uint32_t kill_epoch;
    uint32_t last_stop, last_poll, last_param, param_time, param_baseline;
    uint8_t need_rearm, verified, step, param_wait;
} motor_ctx_t;


volatile app_motorevo_state_t g_motorevo[APP_MOTOREVO_MAX_MOTORS]; 
volatile uint8_t g_motorevo_kill;
static motor_ctx_t s_motor[APP_MOTOREVO_MAX_MOTORS];
static app_motorevo_port_t s_port;
static uint8_t s_count;
static volatile uint32_t s_kill_epoch;
static volatile uint8_t *s_kill_source;
static uint8_t s_link_killed;

static uint32_t lock(void) { return s_port.enter(s_port.user); }
static void unlock(uint32_t key) { s_port.leave(s_port.user, key); }
static uint8_t elapsed(uint32_t now, uint32_t then, uint32_t interval)
{ return (uint8_t)((uint32_t)(now - then) >= interval); }
static uint8_t valid_mode(mr_mode_t mode)
{ return (uint8_t)(mode == MR_MODE_SERVO || mode == MR_MODE_MIT || mode == MR_MODE_VELOCITY); }

static uint8_t includes_zero(mr_range_t range)
{ return (uint8_t)(range.min <= 0.0f && range.max >= 0.0f); }

static uint8_t valid_config(const app_motorevo_config_t *cfg)
{
    return (uint8_t)(cfg->node != 0u && cfg->feedback_id <= MR_STD_ID_MAX &&
        (cfg->format == MR_CLASSIC_CAN || cfg->format == MR_CAN_FD) &&
        mr_limits_valid(&cfg->limits) && includes_zero(cfg->limits.pos) &&
        includes_zero(cfg->limits.vel) && includes_zero(cfg->limits.torque) &&
        cfg->limits.kp.min == 0.0f && cfg->limits.kd.min == 0.0f &&
        cfg->limits.ki.min == 0.0f);
}

/* 不允许反馈 ID 与本模块任何命令/参数 ID 重叠：反馈自身没有源节点字段。 */
static uint8_t conflicts(const app_motorevo_config_t *a, const app_motorevo_config_t *b)
{
    if (a->bus != b->bus) return 0u;
    return (uint8_t)(a->feedback_id == (uint16_t)(MR_STATE_ID_BASE + b->node) ||
                     a->feedback_id == (uint16_t)(MR_CONTROL_ID_BASE + b->node) ||
                     a->feedback_id == (uint16_t)(MR_PARAM_ID_BASE + b->node));
}

int app_motorevo_init(const app_motorevo_config_t *config, uint8_t count,
                      const app_motorevo_port_t *port)
{
    unsigned i, j;
    uint32_t now;
    if (s_count != 0u || config == NULL || port == NULL || count == 0u ||
        count > APP_MOTOREVO_MAX_MOTORS || port->tx == NULL || port->millis == NULL ||
        port->enter == NULL || port->leave == NULL) return 0;
    for (i = 0u; i < count; ++i) {
        if (!valid_config(&config[i])) return 0;
        for (j = 0u; j < count; ++j) {
            if (conflicts(&config[i], &config[j])) return 0;
            if (i != j && config[i].bus == config[j].bus &&
                (config[i].node == config[j].node ||
                 config[i].feedback_id == config[j].feedback_id ||
                 config[i].format != config[j].format)) return 0;
        }
    }
    s_port = *port;
    now = s_port.millis(s_port.user);
    memset(s_motor, 0, sizeof(s_motor));
    memset((void *)g_motorevo, 0, sizeof(g_motorevo));
    g_motorevo_kill = 0u;
    s_kill_epoch = 0u;
    for (i = 0u; i < count; ++i) {
        motor_ctx_t *c = &s_motor[i];
        c->cfg = config[i];
        c->phase = APP_MR_OFFLINE;
        c->need_rearm = 1u;
        c->last_stop = now - APP_MOTOREVO_RETRY_MS;
        c->last_poll = now - APP_MOTOREVO_RETRY_MS;
        g_motorevo[i].mode = MR_MODE_MIT;
        g_motorevo[i].phase = APP_MR_OFFLINE;
    }
    s_count = count; /* 完成初始化后才接受接收帧。 */
    return 1;
}

int app_motorevo_recv(uint8_t bus, const mr_frame_t *frame)
{
    unsigned i;
    uint32_t key, now;
    if (s_count == 0u || frame == NULL || frame->len != MR_PAYLOAD_SIZE || frame->id > MR_STD_ID_MAX ||
        frame->brs > 1u || (frame->format != MR_CLASSIC_CAN && frame->format != MR_CAN_FD) ||
        (frame->format == MR_CLASSIC_CAN && frame->brs != 0u)) return 0;
    now = s_port.millis(s_port.user);
    for (i = 0u; i < s_count; ++i) {
        motor_ctx_t *c = &s_motor[i];
        mr_param_t param;
        if (c->cfg.bus != bus || c->cfg.format != frame->format) continue;
        if (frame->id == c->cfg.feedback_id) {
            key = lock();
            c->rx.frame = *frame;
            c->rx.time = now; /* 使用实际到达时刻，不能在 tick 中把旧帧当新帧。 */
            ++c->rx.count;
            c->rx.have_frame = 1u;
            unlock(key);
            return 1;
        }
        if (mr_decode_param(&param, frame, c->cfg.node) == MR_OK) {
            key = lock();
            c->rx.param = param;
            ++c->rx.param_count;
            unlock(key);
            return 1;
        }
    }
    return 0;
}

static int send_frame(const motor_ctx_t *c, const mr_frame_t *frame)
{ return s_port.tx(s_port.user, c->cfg.bus, frame) == 1; }

static int send_state(const motor_ctx_t *c, mr_state_cmd_t state)
{
    mr_frame_t frame;
    return mr_make_state(&frame, c->cfg.format, c->cfg.node, state) == MR_OK &&
           send_frame(c, &frame);
}

/* force 用于状态边沿；随后每 20ms 重试，包括总线发送失败的情形。 */
static int stop_motor(motor_ctx_t *c, uint32_t now, uint8_t force)
{
    if (!force && !elapsed(now, c->last_stop, APP_MOTOREVO_RETRY_MS)) return 1;
    c->last_stop = now;
    return send_state(c, MR_STATE_DISABLE);
}

static void fault_motor(motor_ctx_t *c, app_motorevo_fault_t fault, uint32_t now)
{
    uint8_t changed = (uint8_t)(c->phase != APP_MR_FAULT || c->fault != fault);
    c->fault = fault;
    c->phase = APP_MR_FAULT;
    c->need_rearm = 1u;
    c->param_wait = 0u;
    (void)stop_motor(c, now, changed);
}

static void begin_stop(motor_ctx_t *c, const rx_mailbox_t *rx, uint32_t now)
{
    c->phase = APP_MR_SWITCH;
    c->phase_time = now;
    c->stop_rx = rx->count;
    c->param_wait = 0u;
    if (!stop_motor(c, now, 1u)) fault_motor(c, APP_MR_FAULT_TX, now);
}

static void begin_config(motor_ctx_t *c, mr_mode_t mode, uint32_t now)
{
    c->phase = APP_MR_CONFIG;
    c->phase_time = now;
    c->pending_mode = mode;
    c->step = 0u;
    c->param_wait = 0u;
    c->verified = 0u;
}

/* 参数表的 24..35 连续，但不用结构体指针算术假定成员无填充。 */
static float expected_range(const mr_limits_t *limits, uint8_t step)
{
    mr_range_t r;
    switch (step / 2u) {
    case 0u: r = limits->pos; break;
    case 1u: r = limits->vel; break;
    case 2u: r = limits->kp; break;
    case 3u: r = limits->kd; break;
    case 4u: r = limits->ki; break;
    default: r = limits->torque; break;
    }
    return step % 2u == 0u ? r.min : r.max;
}

static uint8_t same_float(float a, float b)
{
    float scale = fabsf(b);
    if (scale < 1.0f) scale = 1.0f;
    return (uint8_t)(isfinite(a) && fabsf(a - b) <= 1.0e-6f * scale);
}

/* 每台最多一条未完成参数事务；请求仅在收到正确 index 的新回包后推进。
 * 参数协议没有事务号，Bsp/上层不能同时对同一节点发起独立参数访问。 */
static int configure_step(motor_ctx_t *c, const rx_mailbox_t *rx, uint32_t now)
{
    mr_frame_t frame;
    uint32_t key;
    int sent;
    uint8_t index = c->step < 12u ? (uint8_t)(MR_PARAM_POS_MIN + c->step) : MR_PARAM_CONTROL_MODE;
    if (c->param_wait && rx->param_count != c->param_baseline && rx->param.index == index) {
        if (c->step < 12u) {
            if (!same_float(mr_raw_to_float(rx->param.raw), expected_range(&c->cfg.limits, c->step))) {
                fault_motor(c, APP_MR_FAULT_RANGE_MISMATCH, now);
                return 0;
            }
        } else if (rx->param.raw != (uint32_t)c->pending_mode) {
            fault_motor(c, APP_MR_FAULT_MODE_MISMATCH, now);
            return 0;
        }
        ++c->step;
        c->param_wait = 0u;
        if (c->step == 12u) c->verified = 1u;
        if (c->step == 13u) {
            c->active_mode = c->pending_mode;
            return 1;
        }
    }
    if (c->param_wait && elapsed(now, c->param_time, APP_MOTOREVO_STEP_TIMEOUT_MS)) {
        fault_motor(c, APP_MR_FAULT_PARAM_TIMEOUT, now);
        return 0;
    }
    if (!c->param_wait || elapsed(now, c->last_param, APP_MOTOREVO_RETRY_MS)) {
        index = c->step < 12u ? (uint8_t)(MR_PARAM_POS_MIN + c->step) : MR_PARAM_CONTROL_MODE;
        if (c->step < 12u)
            (void)mr_make_param_read(&frame, c->cfg.format, c->cfg.node, index);
        else
            (void)mr_make_param_write(&frame, c->cfg.format, c->cfg.node, index, (uint32_t)c->pending_mode);
        /* 取实时计数并提交请求处于同一临界区，排除本拍快照后、请求前的旧回包。
         * tx 必须非阻塞；没有事务号的协议仍无法识别请求之后才到达的同索引旧响应。 */
        key = lock();
        if (!c->param_wait) {
            c->param_time = now;
            c->param_baseline = c->rx.param_count;
            c->param_wait = 1u;
        }
        c->last_param = now;
        sent = send_frame(c, &frame);
        unlock(key);
        if (!sent) fault_motor(c, APP_MR_FAULT_TX, now);
    }
    return 0;
}

static int send_control(const motor_ctx_t *c, const mr_command_t *command)
{
    mr_frame_t frame;
    return mr_make_control(&frame, c->cfg.format, c->cfg.node, c->active_mode,
                           &c->cfg.limits, command) == MR_OK && send_frame(c, &frame);
}

static int send_neutral(const motor_ctx_t *c)
{
    mr_command_t command;
    memset(&command, 0, sizeof(command));
    command.pos = c->fb.pos;
    /* 零增益、零前馈；量化的零点会有至多一个 LSB 的误差。 */
    return send_control(c, &command);
}

static void publish(unsigned i, const motor_ctx_t *c, const rx_mailbox_t *rx, uint8_t online)
{
    uint32_t key = lock();
    g_motorevo[i].phase = c->phase;
    g_motorevo[i].fault = c->fault;
    g_motorevo[i].active_mode = c->active_mode;
    g_motorevo[i].fb = c->fb;
    g_motorevo[i].online = online;
    g_motorevo[i].ranges_verified = c->verified;
    g_motorevo[i].rx_count = rx->count;
    unlock(key);
}

static void motor_step(unsigned i)
{
    motor_ctx_t *c = &s_motor[i];
    rx_mailbox_t rx;
    mr_command_t command;
    mr_mode_t mode;
    uint8_t enable, clear, online, killed;
    uint8_t bytes[8];
    uint32_t now, key = lock();
    rx = c->rx;
    /* 快照之后再取时钟，避免 RX 在一拍开始后到达而产生 now-rx.time 下溢。 */
    now = s_port.millis(s_port.user);
    command = g_motorevo[i].command;
    mode = g_motorevo[i].mode;
    enable = g_motorevo[i].enable;
    clear = g_motorevo[i].clear_error;
    killed = (uint8_t)(g_motorevo_kill || c->kill_epoch != s_kill_epoch);
    c->kill_epoch = s_kill_epoch;
    unlock(key);
    online = (uint8_t)(rx.have_frame && !elapsed(now, rx.time, APP_MOTOREVO_RX_TIMEOUT_MS));
    if (rx.have_frame)
        (void)mr_decode_feedback(&c->fb, &rx.frame, c->cfg.feedback_id, &c->cfg.limits);
    if (rx.count != g_motorevo[i].rx_count && c->fb.undefined_bits != 0u)
        g_motorevo[i].undefined_status_count++;

    if (killed) {
        fault_motor(c, APP_MR_FAULT_KILLED, now);
        goto finish;
    }
    if (!online) {
        if (c->phase != APP_MR_OFFLINE) {
            c->fault = APP_MR_FAULT_OFFLINE;
            c->last_stop = now - APP_MOTOREVO_RETRY_MS;
        }
        c->phase = APP_MR_OFFLINE;
        c->need_rearm = 1u;
        c->verified = 0u;
        c->active_mode = (mr_mode_t)0;
        c->param_wait = 0u;
        (void)stop_motor(c, now, 0u); /* 失能命令同时用于发现尚未主动回包的电机。 */
        goto finish;
    }
    if (clear && !enable && !c->fb.enabled) {
        if (send_state(c, MR_STATE_CLEAR)) {
            key = lock();
            g_motorevo[i].clear_error = 0u;
            unlock(key);
        } else {
            fault_motor(c, APP_MR_FAULT_TX, now);
            goto finish;
        }
    }
    if (c->fb.error != 0u) {
        fault_motor(c, APP_MR_FAULT_MOTOR, now);
        goto finish;
    }
    if (c->phase == APP_MR_FAULT) {
        (void)stop_motor(c, now, 0u);
        if (!enable && !c->fb.enabled) {
            c->need_rearm = 0u;
            c->phase = APP_MR_IDLE;
        }
        goto finish;
    }
    if (c->phase == APP_MR_OFFLINE) {
        c->phase = APP_MR_IDLE;
        c->need_rearm = 1u;
    }
    if (!enable && (c->phase == APP_MR_RUN || c->phase == APP_MR_CONFIG ||
                    c->phase == APP_MR_WAIT_ENABLE)) {
        begin_stop(c, &rx, now);
        goto finish;
    }
    if (enable && !c->need_rearm) {
        if (!valid_mode(mode)) {
            fault_motor(c, APP_MR_FAULT_BAD_MODE, now);
            goto finish;
        }
        if (mr_pack_control(bytes, mode, &c->cfg.limits, &command) != MR_OK) {
            fault_motor(c, APP_MR_FAULT_BAD_COMMAND, now);
            goto finish;
        }
    }
    switch (c->phase) {
    case APP_MR_IDLE:
        if (!stop_motor(c, now, 0u)) {
            fault_motor(c, APP_MR_FAULT_TX, now);
            break;
        }
        if (!enable) c->need_rearm = 0u;
        if (enable && !c->need_rearm) {
            if (c->fb.enabled) begin_stop(c, &rx, now);
            else begin_config(c, mode, now);
        }
        break;
    case APP_MR_SWITCH:
        if (!stop_motor(c, now, 0u)) {
            fault_motor(c, APP_MR_FAULT_TX, now);
            break;
        }
        if (rx.count != c->stop_rx && !c->fb.enabled) {
            if (enable && !c->need_rearm) begin_config(c, mode, now);
            else {
                c->phase = APP_MR_IDLE;
                if (!enable) c->need_rearm = 0u;
            }
        } else if (elapsed(now, c->phase_time, APP_MOTOREVO_STEP_TIMEOUT_MS)) {
            fault_motor(c, APP_MR_FAULT_DISABLE_TIMEOUT, now);
        }
        break;
    case APP_MR_CONFIG:
        if (mode != c->pending_mode || c->fb.enabled) {
            begin_stop(c, &rx, now);
            break;
        }
        if (!stop_motor(c, now, 0u)) {
            fault_motor(c, APP_MR_FAULT_TX, now);
            break;
        }
        if (configure_step(c, &rx, now)) {
            /* 保持 FIFO 提交顺序：先覆盖旧目标，再发使能。Bsp 不得按 ID 重排。 */
            if (!send_neutral(c) || !send_state(c, MR_STATE_ENABLE)) {
                fault_motor(c, APP_MR_FAULT_TX, now);
                break;
            }
            c->enable_rx = rx.count;
            c->phase_time = now;
            c->last_poll = now;
            c->phase = APP_MR_WAIT_ENABLE;
        }
        break;
    case APP_MR_WAIT_ENABLE:
        if (mode != c->active_mode) {
            begin_stop(c, &rx, now);
            break;
        }
        if (rx.count != c->enable_rx && c->fb.enabled) {
            c->phase = APP_MR_RUN;
            c->fault = APP_MR_FAULT_NONE;
            /* 位置控制从当前位置起步；进入 RUN 后由上层再发布位置目标。 */
            key = lock();
            g_motorevo[i].command.pos = c->fb.pos;
            unlock(key);
        } else if (elapsed(now, c->phase_time, APP_MOTOREVO_STEP_TIMEOUT_MS)) {
            fault_motor(c, APP_MR_FAULT_ENABLE_TIMEOUT, now);
            break;
        }
        if (!send_neutral(c)) {
            fault_motor(c, APP_MR_FAULT_TX, now);
            break;
        }
        if (c->phase == APP_MR_WAIT_ENABLE && elapsed(now, c->last_poll, APP_MOTOREVO_RETRY_MS)) {
            c->last_poll = now;
            if (!send_state(c, MR_STATE_ENABLE)) fault_motor(c, APP_MR_FAULT_TX, now);
        }
        break;
    case APP_MR_RUN:
        if (mode != c->active_mode) {
            begin_stop(c, &rx, now);
            break;
        }
        if (!c->fb.enabled) {
            fault_motor(c, APP_MR_FAULT_LOST_ENABLE, now);
            break;
        }
        if (!send_control(c, &command)) fault_motor(c, APP_MR_FAULT_TX, now);
        break;
    default:
        break;
    }
finish:
    publish(i, c, &rx, online);
}

void app_motorevo_tick(void)
{
    unsigned i;
    if (s_kill_source != NULL) {
        const uint8_t killed = (uint8_t)(*s_kill_source != 0u);
        if (killed && (!s_link_killed || !g_motorevo_kill)) app_motorevo_kill();
        else if (!killed && s_link_killed) app_motorevo_kill_release();
        s_link_killed = killed;
    }
    if (s_count == 0u) return;
    for (i = 0u; i < s_count; ++i) motor_step(i);
}

/* app_motorevo_link_kill：启动时绑定急停源，下一拍处理其当前值。 */
void app_motorevo_link_kill(volatile uint8_t *src)
{
    s_kill_source = src;
    s_link_killed = 0u;
}

void app_motorevo_kill(void)
{
    uint32_t key = 0u;
    if (s_count != 0u) key = lock();
    g_motorevo_kill = 1u;
    ++s_kill_epoch; /* release 不清除此事件，短于一个 tick 的急停脉冲也会锁存。 */
    if (s_count != 0u) unlock(key);
}

void app_motorevo_kill_release(void)
{
    uint32_t key = 0u;
    if (s_count != 0u) key = lock();
    g_motorevo_kill = 0u;
    if (s_count != 0u) unlock(key);
}

uint8_t app_motorevo_all_running(void)
{
    unsigned i;
    uint8_t result = 1u;
    uint32_t key;
    if (s_count == 0u) return 0u;
    key = lock();
    if (g_motorevo_kill) result = 0u;
    for (i = 0u; i < s_count; ++i)
        if (g_motorevo[i].phase != APP_MR_RUN || s_motor[i].kill_epoch != s_kill_epoch) result = 0u;
    unlock(key);
    return result;
}
