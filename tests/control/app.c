/* Native adapter (no HAL): S05-A fixture parameters cannot enable motors. */
#include "app_legs_next.h"
#include "app_legs.h"
#include "app_imu.h"
#include "app_rc.h"
#include "app_motorSHS.h"
#include "ctrl_core.h"
#include <assert.h>

#if CTRL_TEST_CALIBRATED
/* Substitute just the authorization bit in this native fixture. */
#define CTRL_PARAM_FLAT_GROUND (2u | CTRL_PARAM_CALIBRATED)
#include "ctrl_trial_config.c"
#undef CTRL_PARAM_FLAT_GROUND
#endif

volatile legs_debug_t g_legs;
volatile imu_debug_t g_imu;
volatile app_motorSHS_state_t g_motorSHS[8];
volatile uint8_t g_motorSHS_kill;
volatile rc_debug_t g_rc;
static uint32_t cycles=UINT32_MAX-250;
uint32_t bsp_dwt_clock_hz(void) { return 100000000; }
uint32_t bsp_dwt_now(void) { return cycles; }
uint32_t bsp_dwt_cycles_to_us(uint32_t n) { return n/100; }

#if CTRL_TEST_CALIBRATED
static void preparation_tick(unsigned tick,unsigned dt,int expected) {
    cycles+=dt*100;
    ++g_imu.count;
    for (unsigned i=0;i<8;++i) {
        ++g_motorSHS[i].fb.rotor_pos_rx_count;
        ++g_motorSHS[i].fb.rotor_vel_rx_count;
    }
    g_legs.cmd=LEGS_STAND;
    app_legs_next_tick_entry(1,cycles,tick);
    assert(app_legs_next_step(0,0,0)==LEGS_PASSIVE);
    assert(!g_next_ctrl.committed);
    for (unsigned i=0;i<8;++i) {
        assert(g_motorSHS[i].enable==expected);
        assert(g_motorSHS[i].target==0);
    }
}
#endif

int main(void) {
    app_legs_next_init();
    g_legs.zeroed=1;
    g_legs.tau_max=8;
    g_imu.ok=1;
    g_rc.enable=g_rc.online=1;
#if CTRL_TEST_CALIBRATED
    g_imu.acc[2]=9.80665f;
    for (unsigned i=0;i<8;++i) {
        g_motorSHS[i].phase=APP_SHS_PH_IDLE;
        g_motorSHS[i].fb.state=MWSHS_STATE_IDLE;
        g_motorSHS[i].profile_verified=g_motorSHS[i].rotor_valid=1;
    }
    preparation_tick(1,2000,0); /* First tick has no defined dt. */
    preparation_tick(2,2000,1);
    g_rc.good_age_ms=101;
    preparation_tick(3,2000,0);
    g_rc.good_age_ms=0;
    g_motorSHS[3].rotor_valid=0;
    preparation_tick(4,2000,0);
    g_motorSHS[3].rotor_valid=1;
    preparation_tick(5,10000,0);
    preparation_tick(6,2000,1);
    g_motorSHS_kill=1;
    preparation_tick(7,2000,0);
#else
    for (unsigned tick=0;tick<20;++tick) {
        cycles+=200000;
        g_imu.count++;
        for (unsigned i=0;i<8;++i) {
            g_motorSHS[i].enable=1; /* Model invalid previous/public writes. */
            g_motorSHS[i].target=.5f;
            g_motorSHS[i].phase=APP_SHS_PH_RUN;
            g_motorSHS[i].rotor_valid=g_motorSHS[i].profile_verified=1;
            g_motorSHS[i].fb.encoder_rx_count++;
        }
        g_legs.cmd=tick%2 ? LEGS_STAND : LEGS_TROT;
        g_motorSHS_kill=tick>=10;
        app_legs_next_tick_entry(1,cycles,tick);
        assert(app_legs_next_step(1,0,0)==LEGS_PASSIVE);
        assert(g_next_ctrl.reason&CTRL_REASON_PARAMETERS);
        assert(!g_next_ctrl.committed && g_legs.cmd==LEGS_PASSIVE);
        for (unsigned i=0;i<8;++i) assert(!g_motorSHS[i].enable && g_motorSHS[i].target==0);
    }
#endif
}
