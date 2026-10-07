/* 平台能力注入及真实 App 薄适配的边界回归；不接触硬件。 */
#include "app_motorSHS.h"
#include "app_motorQZB.h"
#include "bsp_can.h"
#include "app_scheduler.h"
#include <stdio.h>
#include <string.h>

static unsigned passed, failed;
#define CHECK(x) do { if (x) ++passed; else { ++failed; printf("FAIL ops:%d: %s\n", __LINE__, #x); } } while (0)
uint32_t test_primask, test_critical_entries;
uint32_t HAL_GetTick(void) { return 123u; }
static unsigned sent, locks, unlocks, shs_received, qzb_received;
static uint8_t sent_bus, shs_bus, qzb_bus;
static bsp_can_frame_t sent_frame;
static mwSHS_frame_t shs_frame;
static mwQZB_frame_t qzb_frame;
static int tx_result_code = 1;
static bsp_can_rx_fn callbacks[BSP_CAN_BUS_NUM];
static unsigned registrations, ctrl_inits, ctrl_starts;
int bsp_can_send(uint8_t bus, const bsp_can_frame_t *f)
{ ++sent; sent_bus = bus; sent_frame = *f; return tx_result_code; }
void bsp_can_set_rx_callback(uint8_t bus, bsp_can_rx_fn fn)
{ if (bus < BSP_CAN_BUS_NUM) { callbacks[bus] = fn; ++registrations; } }
static void capture_shs(uint8_t bus, const mwSHS_frame_t *f)
{ ++shs_received; shs_bus = bus; shs_frame = *f; mwSHS_recv(bus, f); }
static void capture_qzb(uint8_t bus, const mwQZB_frame_t *f)
{ ++qzb_received; qzb_bus = bus; qzb_frame = *f; mwQZB_recv(bus, f); }

/* 只截获接收边界以观察所有字段，包括协议解码会拒绝的 64 字节帧。 */
#define mwSHS_recv capture_shs
#define s_ctx shs_ctx
#define s_can_ops shs_ops
#include "app_motorSHS.c"
#undef s_can_ops
#undef s_ctx
#undef mwSHS_recv
#define mwQZB_recv capture_qzb
#define s_ctx qzb_ctx
#define s_can_ops qzb_ops
#include "app_motorQZB.c"
#undef s_can_ops
#undef s_ctx
#undef mwQZB_recv

static uint32_t lock_count(void) { ++locks; return 37u; }
static void unlock_count(uint32_t key) { ++unlocks; CHECK(key == 37u); }
static uint32_t millis(void) { return 456u; }
void app_ctrl_init(void) { ++ctrl_inits; }
void app_ctrl_start(void)
{
    ++ctrl_starts;
    CHECK(callbacks[0] == shs_rx && callbacks[1] == shs_rx && callbacks[2] == qzb_rx);
}
static void deliver(uint8_t bus, const bsp_can_frame_t *f)
{ if (bus < BSP_CAN_BUS_NUM && callbacks[bus]) callbacks[bus](bus, f); }

static void before_attach(void)
{
    bsp_can_frame_t f = {.id = 1, .len = 8};
    for (uint8_t bus = 0; bus < BSP_CAN_BUS_NUM; ++bus) {
        CHECK(callbacks[bus] == NULL);
        deliver(bus, &f);
    }
    CHECK(shs_received == 0 && qzb_received == 0);
}

static void attach(void)
{
    mwSHS_motor_t motor;
    mwQZB_feedback_t fb;
    bsp_can_frame_t sf = {.id = 0x21, .len = 8};
    bsp_can_frame_t qf = {.id = 1, .len = 8};
    app_can_attach();
    CHECK(registrations == 3);
    CHECK(callbacks[BSP_CAN_BUS1] == shs_rx);
    CHECK(callbacks[BSP_CAN_BUS2] == shs_rx);
    CHECK(callbacks[BSP_CAN_BUS3] == qzb_rx);
    deliver(0, &sf); deliver(1, &sf); deliver(2, &qf);
    CHECK(mwSHS_snapshot(0, 1, &motor) == 1 && motor.rx_count == 1);
    CHECK(mwSHS_snapshot(1, 1, &motor) == 1 && motor.rx_count == 1);
    CHECK(mwQZB_get_feedback(2, 1, &fb) == 1 && fb.count == 1);
    CHECK(mwQZB_get_feedback(0, 1, &fb) == 0);
    g_motorSHS[0].enable = 1; g_motorQZB[0].enable = 1;
    task_init();
    CHECK(ctrl_inits == 1 && ctrl_starts == 1 && registrations == 3);
    CHECK(g_motorSHS[0].enable == 1 && g_motorQZB[0].enable == 1);
    g_motorSHS_kill = g_motorQZB_kill = 1;
    app_can_attach();
    CHECK(registrations == 6);
    CHECK(g_motorSHS[0].enable == 0 && g_motorQZB[0].enable == 0);
    CHECK(g_motorSHS_kill == 0 && g_motorQZB_kill == 0);
    CHECK(g_motorQZB[0].clear_error == 1);
    CHECK(mwSHS_snapshot(0, 1, &motor) == 1 && motor.rx_count == 0);
    CHECK(mwQZB_get_feedback(2, 1, &fb) == 1 && fb.count == 0);
}
static int shs_send(uint8_t bus, const mwSHS_frame_t *f)
{ (void)bus; (void)f; ++sent; return tx_result_code; }
static int qzb_send(uint8_t bus, const mwQZB_frame_t *f)
{ (void)bus; (void)f; ++sent; return tx_result_code; }

static void before_init(void)
{
    uint8_t d[8] = {0};
    mwSHS_motor_t motor;
    mwQZB_feedback_t fb;
    mwQZB_param_t param;
    mwSHS_frame_t sf = {.id = 0x21, .len = 8};
    mwQZB_frame_t qf = {.id = 1, .len = 8};
    mwSHS_send(0, 1, 1, d, 8);
    CHECK(sent == 0);
    CHECK(mwSHS_get(0, 1) != NULL);
    CHECK(mwSHS_snapshot(0, 1, &motor) == 1 && motor.rx_count == 0);
    mwSHS_recv(0, &sf);
    CHECK(mwSHS_snapshot(0, 1, &motor) == 1 && motor.rx_count == 1);
    CHECK(mwSHS_snapshot(255, 255, &motor) == 0);
    CHECK(mwSHS_snapshot(0, 1, NULL) == 0);
    CHECK(mwSHS_get(255, 255) == NULL);
    CHECK(mwQZB_send(2, 0x200, 1, d) == -1);
    mwQZB_recv(2, &qf);
    CHECK(mwQZB_get_feedback(2, 1, &fb) == 0);
    CHECK(mwQZB_get_param(2, 1, &param) == 0);
    CHECK(locks == 0 && unlocks == 0);
}

static void missing_ops(void)
{
    uint8_t d[8] = {0};
    mwSHS_motor_t motor;
    mwQZB_feedback_t fb;
    mwQZB_param_t param;
    mwQZB_frame_t f = {.id = 1, .len = 8};
    for (unsigned missing = 0; missing < 4; ++missing) {
        mwSHS_ops_t ops = {shs_send, lock_count, unlock_count};
        if (missing == 0) ops.tx = NULL;
        if (missing == 1) ops.lock = NULL;
        if (missing == 2) ops.unlock = NULL;
        mwSHS_init(missing == 3 ? NULL : &ops);
        sent = locks = unlocks = 0;
        mwSHS_send(0, 1, 1, d, 8);
        CHECK(sent == ((missing == 0 || missing == 3) ? 0u : 2u));
        CHECK(mwSHS_snapshot(0, 1, &motor) == 1);
        CHECK(locks == (missing == 0 ? 1u : 0u));
        CHECK(unlocks == locks);
    }
    for (unsigned missing = 0; missing < 5; ++missing) {
        mwQZB_ops_t ops = {qzb_send, millis, lock_count, unlock_count};
        if (missing == 0) ops.tx = NULL;
        if (missing == 1) ops.millis = NULL;
        if (missing == 2) ops.lock = NULL;
        if (missing == 3) ops.unlock = NULL;
        mwQZB_init(missing == 4 ? NULL : &ops);
        mwQZB_bus_register(2);
        sent = locks = unlocks = 0;
        CHECK(mwQZB_send(2, 0x200, 1, d) == ((missing == 0 || missing == 4) ? -1 : 1));
        mwQZB_recv(2, &f);
        CHECK(mwQZB_get_feedback(2, 1, &fb) == 1 && fb.count == 1);
        CHECK(fb.time == ((missing == 1 || missing == 4) ? 0u : 456u));
        CHECK(mwQZB_get_param(2, 1, &param) == 1);
        CHECK(locks == (missing < 2 ? 2u : 0u));
        CHECK(unlocks == locks);
        mwQZB_recv(0, &f); mwQZB_recv(3, &f); mwQZB_recv(255, &f);
        mwQZB_bus_register(3); mwQZB_bus_register(255);
        CHECK(mwQZB_get_feedback(0, 1, &fb) == 0);
        CHECK(mwQZB_get_feedback(3, 1, &fb) == 0);
        CHECK(mwQZB_get_param(255, 1, &param) == 0);
        mwQZB_bus_register(0);
        CHECK(mwQZB_get_feedback(0, 1, &fb) == 1 && fb.count == 0);
    }
    /* init 保存副本，调用者修改局部 ops 不影响已登记能力。 */
    mwQZB_ops_t ops = {qzb_send, millis, lock_count, unlock_count};
    mwQZB_init(&ops); ops.tx = NULL;
    CHECK(mwQZB_send(2, 0x200, 1, d) == 1);
    mwSHS_ops_t sops = {shs_send, lock_count, unlock_count};
    mwSHS_init(&sops); sops.tx = NULL; sent = 0;
    mwSHS_send(0, 1, 1, d, 8); CHECK(sent == 2);
}

#define SAME_FRAME(a, b) do { \
    CHECK((a).id == (b).id); CHECK((a).len == (b).len); \
    CHECK(memcmp((a).data, (b).data, 64) == 0); \
    CHECK((a).extended == (b).extended); \
    CHECK((a).fd == (b).fd); CHECK((a).brs == (b).brs); \
} while (0)

static void adapters(void)
{
    for (unsigned variant = 0; variant < 4; ++variant) {
        bsp_can_frame_t bf = {.id = variant & 1 ? 0x1234567u : 0x123u,
            .len = variant < 2 ? 8 : 64, .extended = variant & 1,
            .fd = variant != 0, .brs = variant == 3};
        for (unsigned i = 0; i < 64; ++i) bf.data[i] = (uint8_t)(i * 3u + variant);
        shs_rx(1, &bf); qzb_rx(2, &bf);
        CHECK(shs_bus == 1 && qzb_bus == 2);
        SAME_FRAME(shs_frame, bf); SAME_FRAME(qzb_frame, bf);
        for (int result = -1; result <= 1; ++result) {
            tx_result_code = result;
            CHECK(shs_tx(1, &shs_frame) == result); CHECK(sent_bus == 1);
            SAME_FRAME(sent_frame, bf);
            CHECK(qzb_tx(2, &qzb_frame) == result); CHECK(sent_bus == 2);
            SAME_FRAME(sent_frame, bf);
        }
    }
    unsigned before = shs_received + qzb_received;
    shs_rx(0, NULL); qzb_rx(0, NULL);
    CHECK(shs_received + qzb_received == before);
    CHECK(shs_tx(0, NULL) == -1 && qzb_tx(0, NULL) == -1);
}

int main(void)
{
    before_attach(); before_init(); missing_ops(); attach(); adapters();
    printf("CAN ops and adapters PASS=%u FAIL=%u\n", passed, failed);
    return failed != 0;
}
