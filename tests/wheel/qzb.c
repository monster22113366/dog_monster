/* Drive the real state machine with a RAM-only CAN adapter. */
#include "app_motorQZB.h"
#include "bsp_can.h"
#include <assert.h>
#include <math.h>

volatile uint8_t g_motorSHS_kill;
uint32_t mock_primask;
static uint32_t now;
static bsp_can_rx_fn receive;
static uint32_t ids[8];
static uint8_t last_byte[8];
static unsigned count;
static int tx_result = 1;

uint32_t HAL_GetTick(void) { return now; }

void bsp_can_set_rx_callback(uint8_t bus, bsp_can_rx_fn fn) {
    assert(bus == BSP_CAN_BUS3);
    receive = fn;
}

int bsp_can_send(uint8_t bus, const bsp_can_frame_t *frame) {
    assert(bus == BSP_CAN_BUS3 && !mock_primask && frame->len == 8);
    if ((frame->id & 0xffu) == 1u) {
        assert(count < 8u);
        ids[count] = frame->id;
        last_byte[count++] = frame->data[7];
    }
    return tx_result;
}

static void tick(void) {
    count = 0;
    now += 2;
    app_motorQZB_tick();
}

int main(void) {
    assert(app_motorQZB_init() && receive);
    bsp_can_frame_t feedback = {.id=1, .len=8};
    volatile app_motorQZB_t *m = &g_motorQZB[0];
    receive(BSP_CAN_BUS3,&feedback);
    tx_result = 0;
    tick();
    assert(m->online && m->tx_busy == 1 && m->clear_error);
    tx_result = 1;
    tick();
    assert(m->phase == APP_QZB_IDLE && !m->clear_error);
    m->enable = 1;
    m->mode = MOTORQZB_MODE_POSITION;
    tick();
    assert(m->phase == APP_QZB_CONFIG && ids[count-1] == MWQZB_PARAM_ID_BASE+1);
    bsp_can_frame_t ack = {.id=MWQZB_PARAM_ID_BASE+1,.len=8,
                           .data={1,MWQZB_PARAM_CONTROL_MODE,MWQZB_MODE_MIT,0,0,0,0,0xff}};
    receive(BSP_CAN_BUS3,&ack);
    tick();
    assert(m->phase == APP_QZB_ENABLING && count == 2);
    assert(ids[0] == MWQZB_CONTROL_ID_BASE+1 && ids[1] == MWQZB_STATE_ID_BASE+1);
    assert(last_byte[1] == MWQZB_STATE_ENABLE);
    feedback.data[7] = 1;
    receive(BSP_CAN_BUS3,&feedback);
    tick();
    assert(m->phase == APP_QZB_RUN && m->pos == m->fb.pos && m->rx_count == 2);
    app_motorQZB_kill();
    app_motorQZB_kill_release();
    tick();
    assert(m->phase == APP_QZB_FAULT && m->fault == APP_QZB_FAULT_KILLED);
    tick();
    assert(m->phase == APP_QZB_FAULT); /* rearm requires a disabled input and feedback */
    feedback.data[7] = 0;
    receive(BSP_CAN_BUS3,&feedback);
    m->enable = 0;
    tick();
    assert(m->phase == APP_QZB_IDLE);
    m->enable = 1;
    m->tq = NAN;
    tick();
    assert(m->fault == APP_QZB_FAULT_BAD_COMMAND);
    now += APP_MOTORQZB_RX_TIMEOUT_MS;
    tick();
    assert(!m->online && m->phase == APP_QZB_OFFLINE);
    assert(mock_primask == 0);
}
