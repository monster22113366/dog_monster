/* Execute the actual bus adapter, drive state machines and Legs at 500 Hz
 * against eight simulated IDLE drives. The unsolicited 0x009 stream stays zero. */
#include "app_ctrl.h"
#include "app_rc.h"
#include "bsp_dwt.h"
#include "app_imu.h"
#include "app_legs.h"
#include "app_motorSHS.h"
#include "bsp_can.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

volatile imu_debug_t g_imu;
volatile ctrl_debug_t g_ctrl;
volatile rc_debug_t g_rc;
uint32_t bsp_dwt_clock_hz(void) { return 100000000u; }
uint32_t bsp_dwt_now(void) { return 0; }
uint32_t bsp_dwt_cycles_to_us(uint32_t n) { return n / 100u; }
uint32_t mock_primask;
static bsp_can_rx_fn receive[2];
static uint32_t now = UINT32_MAX - 80u;
static int hw_match, ready = 1, send_vel = 1, heartbeat = 1, drop_pos, allow_pos = 1;
static float pos[8], vel = 0.0f;
static int simulate_run, drive_closed, matched_origin;
static unsigned raw_queries, nonzero_commands;
uint32_t HAL_GetTick(void) { return now; }
uint32_t app_ctrl_ms(void) { return now; }
void bsp_can_set_rx_callback(uint8_t bus, bsp_can_rx_fn callback) { receive[bus] = callback; }

int bsp_can_send(uint8_t bus, const bsp_can_frame_t *f) {
    unsigned node = f->id >> 5, cmd = f->id & 31u;
    assert(!mock_primask && bus < 2 && node >= 1 && node <= 4);
    if (simulate_run && bus == 0 && node == 1 && cmd != MWSHS_CMD_RXSDO) {
        if (cmd == MWSHS_CMD_STATE) drive_closed = f->data[0] == MWSHS_STATE_CLOSED_LOOP;
        if (cmd == MWSHS_CMD_ENCODER) ++raw_queries;
        if (cmd == MWSHS_CMD_TORQUE) {
            float target;
            memcpy(&target,f->data,4);
            if (target != 0.0f) ++nonzero_commands;
        }
        return 1;
    }
    if (cmd != MWSHS_CMD_RXSDO) {
        assert(cmd == MWSHS_CMD_TORQUE || cmd == MWSHS_CMD_IQ || cmd == MWSHS_CMD_BUS ||
               cmd == MWSHS_CMD_ESTOP || (cmd == MWSHS_CMD_STATE && f->data[0] == MWSHS_STATE_IDLE));
        return 1;
    }
    assert(f->len == 8 && !f->data[0] && !f->data[3]);
    unsigned ep = f->data[1] | (unsigned)f->data[2] << 8;
    bsp_can_frame_t reply = *f;
    receive[bus](bus, f); /* A reflected read request must never update a value. */
    reply.id = (node << 5) | MWSHS_CMD_TXSDO;
    if (ep >= 6 && ep <= 12) {
        static const uint8_t version[] = {4, 2, 55, 0, 6, 5, 1};
        reply.data[4] = ep == 8 && !hw_match ? 54 : version[ep-6];
    } else if (ep == MWSHS_EP_ENCODER_READY) {
        reply.data[4] = ready;
    } else if (ep == MWSHS_EP_ROTOR_POS) {
        if (drop_pos) return 0; /* Local TX rejection. */
        if (!allow_pos) return 1; /* Accepted locally, but no drive reply. */
        memcpy(reply.data+4, &pos[4*bus+node-1], 4);
    } else {
        assert(ep == MWSHS_EP_ROTOR_VEL);
        if (!send_vel) return 1;
        memcpy(reply.data+4, &vel, 4);
    }
    receive[bus](bus, &reply);
    return 1;
}

static void step(unsigned cycles) {
    while (cycles--) {
        now += 2;
        for (unsigned bus=0; bus<2; ++bus) {
            for (unsigned n=1; n<=4; ++n) {
                bsp_can_frame_t f = {.id=n*32+MWSHS_CMD_HEARTBEAT, .len=8};
                const int closed = simulate_run && bus == 0 && n == 1 && drive_closed;
                f.data[4] = closed ? MWSHS_STATE_CLOSED_LOOP : MWSHS_STATE_IDLE;
                if (heartbeat) receive[bus](bus, &f);
                f.id = n*32+MWSHS_CMD_ENCODER;
                f.data[4] = 0;
                if (closed) {
                    float raw = matched_origin ? pos[0] : pos[0]+1.0f;
                    memcpy(f.data,&raw,4);
                }
                if (now % 10u < 2u || !simulate_run) receive[bus](bus,&f);
            }
        }
        if (!simulate_run) app_legs_tick();
        app_motorSHS_tick();
        for (unsigned i=simulate_run ? 1u : 0u; i<8; ++i) assert(!g_motorSHS[i].enable);
        assert(g_legs.mode == LEGS_PASSIVE);
    }
}

int main(void) {
    for (unsigned i=0; i<8; ++i) pos[i] = i * 0.25f;
    app_motorSHS_init();
    app_legs_init();
    step(180);
    assert(!g_legs.zeroed && g_legs.zero_req && g_motorSHS[0].encoder_valid);
    hw_match = 1;
    send_vel = 0;
    step(170);
    assert(!g_legs.zeroed);
    ready = 0;
    send_vel = 1;
    step(150);
    /* An earlier ready=1 may qualify briefly before the first ready=0,
     * so start a new explicit request after receiving ready=0. */
    g_legs.zero_req = 1;
    uint32_t before = g_legs.zero_seq;
    step(35);
    assert(!g_legs.zeroed && g_legs.zero_seq == before);
    ready = 1;
    step(80);
    assert(g_legs.zeroed && g_legs.zero_seq == before+1);
    for (unsigned i=0; i<8; ++i) assert(g_legs.zero_pos0[i] == pos[i]);
    assert(g_legs.zero_pos0[0] == 0.0f);
    const float old_rf = g_legs.q[1][0];
    pos[3] += 0.25f;
    step(6);
    assert(fabsf(g_legs.q[1][0] - old_rf + 0.25f*6.2831853f/8.0f) < 1e-5f);
    assert(g_motorSHS[3].fb.pos == 0.0f);
    allow_pos = 0;
    step(2);
    g_legs.zero_req = 1;
    before = g_legs.zero_seq;
    step(8);
    assert(g_legs.zero_seq == before); /* Fresh cache predating request. */
    step(65);
    assert(!g_legs.zeroed && !g_motorSHS[3].rotor_valid);
    allow_pos = 1;
    drop_pos = 1;
    step(35);
    assert(!g_legs.zeroed);
    drop_pos = 0;
    vel = NAN;
    step(35);
    assert(!g_legs.zeroed);
    vel = 0;
    step(35);
    assert(g_legs.zeroed && g_legs.zero_pos0[3] == pos[3]);
    heartbeat = 0;
    step(155);
    assert(!g_motorSHS[3].rotor_valid && !g_legs.zeroed && !g_legs.zero_req);
    hw_match = 0;
    heartbeat = 1;
    g_legs.zero_req = 1;
    step(160);
    assert(!g_legs.zeroed);
    /* Host RAM model only. A disagreeing RUN reference cannot pass WAIT_CL. */
    hw_match = 1;
    step(160);
    assert(g_legs.zeroed);
    simulate_run = 1;
    g_motorSHS[0].enable = 1;
    g_motorSHS[0].target = 0.2f;
    step(280);
    assert(g_motorSHS[0].fault == APP_SHS_FAULT_CL_TIMEOUT && !nonzero_commands);
    g_motorSHS[0].enable = 0;
    step(10);
    matched_origin = 1;
    g_motorSHS[0].enable = 1;
    step(35);
    assert(g_motorSHS[0].phase == APP_SHS_PH_RUN && g_motorSHS[0].rotor_valid);
    unsigned previous_queries = raw_queries;
    step(50);
    assert(raw_queries-previous_queries == 25 && nonzero_commands > 0);
    puts("PASS: matched and mismatched RUN handovers in RAM, original RUN request cadence.");
    puts("PASS: eight IDLE nodes, profile mismatch/rebind, genuine zero, tagged data, missing/rejected replies, stale heartbeat, manual recalibration, RF motion and tick wrap.");
}
