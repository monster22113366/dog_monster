/* Feed SBUS bytes to the production RC task. All motor endpoints are in-memory. */
#include "app_rc.h"
#include "app_legs.h"
#include "app_chassis.h"
#include "app_motorSHS.h"
#include "bsp_sbus.h"
#include <assert.h>
#include <string.h>

volatile legs_debug_t g_legs;
volatile chassis_debug_t g_chassis;
volatile uint8_t g_motorSHS_kill;
static uint32_t now, sequence, clear_calls;
static uint16_t channel[16];
void app_motorSHS_kill(void) { g_motorSHS_kill = 1; }
void app_motorSHS_kill_release(void) { g_motorSHS_kill = 0; }
void app_motorQZB_request_clear(void) { ++clear_calls; }
uint32_t app_ctrl_ms(void) { return now; }
int bsp_sbus_init(void) { return 0; }
void bsp_sbus_stats(uint32_t *bad,uint32_t *err) { *bad = 4; *err = 7; }
uint32_t bsp_sbus_read(uint8_t out[25]) {
    memset(out,0,25);
    out[0] = 0x0f;
    for (unsigned i = 0; i < 16; ++i)
        for (unsigned b = 0; b < 11; ++b)
            out[1+(11*i+b)/8] |= ((channel[i] >> b) & 1u) << ((11*i+b)%8);
    return sequence;
}
static void good(void) { now += 10; ++sequence; app_rc_tick(); }

int main(void) {
    app_rc_init();
    good();
    assert(g_rc.enable && g_rc.online && g_rc.bad_count == 4 && g_rc.err_count == 7);
    channel[APP_RC_CH_ZERO] = 1700;
    good(); now += APP_RC_ZERO_HOLD_MS; good();
    assert(g_legs.zero_req && g_rc.zero_count == 1);
    channel[APP_RC_CH_ESTOP] = 1700; good();
    assert(g_motorSHS_kill);
    channel[APP_RC_CH_ESTOP] = 0; good();
    assert(!g_motorSHS_kill);
    channel[APP_RC_CH_MODE] = 1024;
    channel[APP_RC_CH_WHEEL] = 1700;
    for (unsigned i = 0; i < APP_RC_SWITCH_STABLE; ++i) good();
    assert(g_legs.cmd == LEGS_STAND);
    assert(g_chassis.enable == APP_WHEEL_ENABLE);
    assert(g_chassis.mode_req == (APP_WHEEL_ENABLE ? CHASSIS_DRIVE : CHASSIS_OFF));
    g_legs.mode = LEGS_TROT;
    g_legs.stride = 0.1f;
    now += APP_RC_TIMEOUT_MS+1; app_rc_tick();
    assert(!g_rc.online && !g_legs.stride && g_legs.cmd == LEGS_STAND && g_rc.lost_count == 1);
    now += APP_RC_LOSS_RELEASE_MS; app_rc_tick();
    good();
    assert(clear_calls == APP_WHEEL_ENABLE);
}
