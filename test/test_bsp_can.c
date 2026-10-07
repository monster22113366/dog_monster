/* 真实 BSP + MW，HAL 边界替身验证帧转换、FIFO、TDC、错误及临时 FD 接线。 */
#include "bsp_can.h"
#include "mw_canQZB.h"
#include "bsp_time.h"
#include "bsp_critical.h"
#include "mw_canSHS.h"
#define s_ctx shs_ctx
#define s_can_ops shs_can_ops
#include "app_motorSHS.c"
#undef s_can_ops
#undef s_ctx
#define s_ctx qzb_ctx
#define s_can_ops qzb_can_ops
#include "app_motorQZB.c"
#undef s_can_ops
#include "fdcan.h"
#include <stdio.h>
#include <string.h>
#include <setjmp.h>

static unsigned passed, failed;
#define CHECK(x) do { if (x) ++passed; else { ++failed; printf("FAIL %d: %s\n", __LINE__, #x); } } while (0)
static FDCAN_GlobalTypeDef regs[3];
FDCAN_HandleTypeDef hfdcan1 = {&regs[0]}, hfdcan2 = {&regs[1]}, hfdcan3 = {&regs[2]};
static FDCAN_HandleTypeDef *const handles[3] = {&hfdcan1, &hfdcan2, &hfdcan3};
uint32_t test_primask, test_critical_entries;
static unsigned filters[3], starts[3], notifications[3], tdc[3], tdc_enable[3];
static unsigned fail_init;
static jmp_buf init_error;
static uint32_t free_slots[3] = {32, 32, 8};
static int fail_tx;
static unsigned tx_count;
static struct { uint8_t bus; FDCAN_TxHeaderTypeDef header; uint8_t data[64]; } tx[8];
static struct { FDCAN_RxHeaderTypeDef header; uint8_t data[64]; } rx[8];
static unsigned rx_pos, rx_count, delivered;
static bsp_can_frame_t received;
static uint8_t received_bus;
static const uint8_t lengths[] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64};

static unsigned bus_of(FDCAN_HandleTypeDef *h) {
    for (unsigned i = 0; i < 3; ++i) if (h == handles[i]) return i;
    CHECK(0); return 0;
}
void Error_Handler(void) { longjmp(init_error, 1); }
uint32_t HAL_GetTick(void) { return 123u; }
HAL_StatusTypeDef HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef *h, uint32_t a, uint32_t b, uint32_t c, uint32_t d) {
    CHECK(a == FDCAN_ACCEPT_IN_RX_FIFO0 && b == a && c == FDCAN_REJECT_REMOTE && d == c);
    ++filters[bus_of(h)]; return fail_init == 1u ? HAL_ERROR : HAL_OK;
}
HAL_StatusTypeDef HAL_FDCAN_ConfigTxDelayCompensation(FDCAN_HandleTypeDef *h, uint32_t offset, uint32_t filter) {
    CHECK(h == &hfdcan3 && offset == 12u && filter == 0u);
    ++tdc[bus_of(h)]; return fail_init == 2u ? HAL_ERROR : HAL_OK;
}
HAL_StatusTypeDef HAL_FDCAN_EnableTxDelayCompensation(FDCAN_HandleTypeDef *h) {
    ++tdc_enable[bus_of(h)]; return fail_init == 3u ? HAL_ERROR : HAL_OK;
}
HAL_StatusTypeDef HAL_FDCAN_ActivateNotification(FDCAN_HandleTypeDef *h, uint32_t flags, uint32_t index) {
    CHECK(flags == (FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_BUS_OFF) && index == 0u);
    ++notifications[bus_of(h)]; return fail_init == 4u ? HAL_ERROR : HAL_OK;
}
HAL_StatusTypeDef HAL_FDCAN_Start(FDCAN_HandleTypeDef *h) {
    ++starts[bus_of(h)]; return fail_init == 5u ? HAL_ERROR : HAL_OK;
}
uint32_t HAL_FDCAN_GetTxFifoFreeLevel(FDCAN_HandleTypeDef *h) { return free_slots[bus_of(h)]; }
HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *h, const FDCAN_TxHeaderTypeDef *header, uint8_t *data) {
    CHECK(tx_count < 8u);
    if (tx_count < 8u) {
        tx[tx_count].bus = (uint8_t)bus_of(h);
        tx[tx_count].header = *header;
        memcpy(tx[tx_count].data, data, lengths[header->DataLength]);
    }
    ++tx_count;
    if (fail_tx) return HAL_ERROR;
    --free_slots[bus_of(h)];
    return HAL_OK;
}
HAL_StatusTypeDef HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *h, uint32_t fifo, FDCAN_RxHeaderTypeDef *header, uint8_t *data) {
    (void)h;
    CHECK(fifo == FDCAN_RX_FIFO0);
    if (rx_pos == rx_count) return HAL_ERROR;
    *header = rx[rx_pos].header;
    /* 即使拒绝帧也复制 64 字节，验证真实 BSP 缓存容量。 */
    memcpy(data, rx[rx_pos++].data, 64u);
    return HAL_OK;
}
static void receive(uint8_t bus, const bsp_can_frame_t *frame) {
    ++delivered; received_bus = bus; received = *frame;
}
static void inject(FDCAN_HandleTypeDef *h, FDCAN_RxHeaderTypeDef header) {
    rx_pos = 0; rx_count = 1; rx[0].header = header;
    for (unsigned i = 0; i < 64; ++i) rx[0].data[i] = (uint8_t)i;
    HAL_FDCAN_RxFifo0Callback(h, FDCAN_IT_RX_FIFO0_NEW_MESSAGE);
}

static void initialization(void) {
    CHECK(BSP_CAN_BUS1 == 0 && BSP_CAN_BUS2 == 1 && BSP_CAN_BUS3 == 2);
    bsp_can_init();
    for (unsigned i = 0; i < 3; ++i) {
        CHECK(filters[i] == 1u && starts[i] == 1u && notifications[i] == 1u);
        CHECK(tdc[i] == (i == 2u) && tdc_enable[i] == (i == 2u));
        bsp_can_set_rx_callback((uint8_t)i, receive);
    }
    /* 初始化失败仍进入 Error_Handler，不静默启动。 */
    for (fail_init = 1; fail_init <= 5; ++fail_init) {
        if (setjmp(init_error) == 0) { bsp_can_init(); CHECK(0); }
        else CHECK(1);
    }
    fail_init = 0;
}

static void translation(void) {
    bsp_can_frame_t f = {.id = 0x123, .len = 8};
    for (unsigned i = 0; i < 64; ++i) f.data[i] = (uint8_t)i;
    tx_count = 0;
    CHECK(bsp_can_send(0, &f) == 1);
    CHECK(tx[0].bus == 0u && tx[0].header.Identifier == 0x123u);
    CHECK(tx[0].header.IdType == FDCAN_STANDARD_ID && tx[0].header.DataLength == 8u);
    CHECK(tx[0].header.FDFormat == FDCAN_CLASSIC_CAN && tx[0].header.BitRateSwitch == FDCAN_BRS_OFF);
    CHECK(tx[0].header.TxFrameType == FDCAN_DATA_FRAME && tx[0].header.TxEventFifoControl == FDCAN_NO_TX_EVENTS);
    f.extended = 1; f.id = 0x12345678;
    CHECK(bsp_can_send(1, &f) == 1);
    CHECK(tx[1].header.IdType == FDCAN_EXTENDED_ID && tx[1].header.Identifier == f.id);
    f.extended = 0; f.id = 0x201; f.fd = f.brs = 1; f.len = 64;
    CHECK(bsp_can_send(2, &f) == 1);
    CHECK(tx[2].header.DataLength == 15u && tx[2].header.FDFormat == FDCAN_FD_CAN && tx[2].header.BitRateSwitch == FDCAN_BRS_ON);
    CHECK(memcmp(tx[2].data, f.data, 64u) == 0);
    for (unsigned dlc = 0; dlc < 16; ++dlc) {
        tx_count = 0; free_slots[2] = 8; f.len = lengths[dlc];
        CHECK(bsp_can_send(2, &f) == 1 && tx[0].header.DataLength == dlc);
        FDCAN_RxHeaderTypeDef h = {.Identifier = f.id, .DataLength = dlc, .FDFormat = FDCAN_FD_CAN, .BitRateSwitch = FDCAN_BRS_ON};
        inject(&hfdcan3, h);
        CHECK(received_bus == 2u && received.len == lengths[dlc] && received.fd && received.brs && !received.extended);
        CHECK(memcmp(received.data, f.data, f.len) == 0);
    }
    FDCAN_RxHeaderTypeDef h = {.Identifier = 0x123, .DataLength = 8};
    inject(&hfdcan1, h);
    CHECK(received_bus == 0u && received.id == 0x123u && received.len == 8u && !received.fd && !received.brs && !received.extended);
    h.IdType = FDCAN_EXTENDED_ID; h.Identifier = 0x12345678;
    inject(&hfdcan2, h);
    CHECK(received_bus == 1u && received.extended && received.id == h.Identifier);
    rx_pos = 0; rx_count = 3;
    rx[0].header = rx[1].header = rx[2].header = h;
    unsigned before = delivered;
    HAL_FDCAN_RxFifo0Callback(&hfdcan2, 1);
    CHECK(delivered == before + 3u && rx_pos == rx_count);
}

static void errors(void) {
    bsp_can_frame_t f = {.id = 1, .len = 8};
    const bsp_can_stats_t *s = bsp_can_stats(0);
    uint32_t before = s->tx_drop;
    free_slots[0] = 0;
    CHECK(bsp_can_send(0, &f) == 0 && s->tx_drop == before + 1u);
    free_slots[0] = 32; tx_count = 0; fail_tx = 1; before = s->tx_error;
    CHECK(bsp_can_send(0, &f) == -1 && s->tx_error == before + 1u);
    fail_tx = 0;
    before = s->tx;
    CHECK(bsp_can_send(3, &f) == -1 && bsp_can_send(0, NULL) == -1);
    f.brs = 1; CHECK(bsp_can_send(0, &f) == -1);
    f.fd = 1; CHECK(bsp_can_send(0, &f) == -1);
    f.len = 9; CHECK(bsp_can_send(2, &f) == -1);
    f.len = 65; CHECK(bsp_can_send(2, &f) == -1);
    f.fd = f.brs = 0; f.len = 12; CHECK(bsp_can_send(0, &f) == -1);
    f.len = 8; f.id = 0x800; CHECK(bsp_can_send(0, &f) == -1);
    f.extended = 1; f.id = 0x20000000; CHECK(bsp_can_send(0, &f) == -1);
    CHECK(s->tx == before && bsp_can_stats(3) == NULL);
    const FDCAN_RxHeaderTypeDef bad[] = {
        {.RxFrameType = FDCAN_REMOTE_FRAME, .DataLength = 8},
        {.DataLength = 16}, {.DataLength = 9},
        {.DataLength = 8, .Identifier = 0x800},
        {.DataLength = 8, .BitRateSwitch = FDCAN_BRS_ON},
        {.DataLength = 8, .FDFormat = FDCAN_FD_CAN}
    };
    before = s->rx_reject; unsigned n = delivered;
    for (unsigned i = 0; i < sizeof(bad)/sizeof(bad[0]); ++i) inject(&hfdcan1, bad[i]);
    CHECK(s->rx_reject == before + 6u && delivered == n);
    for (unsigned i = 0; i < 3; ++i) {
        regs[i].CCCR = 0x101u; before = bsp_can_stats((uint8_t)i)->bus_off;
        HAL_FDCAN_ErrorStatusCallback(handles[i], FDCAN_IT_BUS_OFF);
        CHECK(regs[i].CCCR == 0x100u && bsp_can_stats((uint8_t)i)->bus_off == before + 1u);
        HAL_FDCAN_ErrorStatusCallback(handles[i], 0);
        CHECK(bsp_can_stats((uint8_t)i)->bus_off == before + 1u);
    }
    FDCAN_HandleTypeDef unknown = {NULL};
    HAL_FDCAN_RxFifo0Callback(&unknown, 1);
    HAL_FDCAN_ErrorStatusCallback(&unknown, FDCAN_IT_BUS_OFF);
    bsp_can_set_rx_callback(3, receive);
}

static void mwSHS_path(void) {
    mwSHS_init(&shs_can_ops); bsp_can_set_rx_callback(0, shs_rx);
    free_slots[0] = 32; tx_count = 0; mwSHS_estop(0, 1);
    CHECK(tx_count == 2u && tx[0].header.IdType == FDCAN_STANDARD_ID && tx[1].header.IdType == FDCAN_EXTENDED_ID);
    FDCAN_RxHeaderTypeDef h = {.Identifier = 0x21, .DataLength = 8};
    inject(&hfdcan1, h);
    tx_count = 0; mwSHS_torque(0, 1, 1.0f);
    CHECK(tx_count == 1u && tx[0].header.IdType == FDCAN_STANDARD_ID);
    h.Identifier = 0x29; h.IdType = FDCAN_EXTENDED_ID;
    inject(&hfdcan1, h);
    tx_count = 0; mwSHS_torque(0, 1, 1.0f);
    CHECK(tx_count == 1u && tx[0].header.IdType == FDCAN_EXTENDED_ID);
    mwSHS_motor_t m;
    CHECK(mwSHS_snapshot(0, 1, &m) == 1 && m.rx_count == 2u);
    mwSHS_init(&shs_can_ops); free_slots[0] = 1; tx_count = 0;
    mwSHS_estop(0, 1); CHECK(tx_count == 1u && tx[0].header.IdType == FDCAN_STANDARD_ID);
    free_slots[0] = 0; tx_count = 0;
    mwSHS_estop(0, 1); CHECK(tx_count == 0u);
    free_slots[0] = 32; fail_tx = 1; tx_count = 0;
    mwSHS_estop(0, 1); CHECK(tx_count == 2u); fail_tx = 0;
}

/* 原临时 TX/RX 适配覆盖迁为真实 Component → BSP → HAL 集成回归。 */
static void fd_compatibility(void) {
    app_motorQZB_init();
    CHECK(bsp_millis()==123u);
    uint32_t key=bsp_critical_enter(); CHECK(test_primask==1); bsp_critical_leave(key); CHECK(!test_primask);
    uint8_t data[8];
    mwQZB_pack_vel(data,0,0,0,0);
    free_slots[2] = 8; tx_count = 0;
    CHECK(mwQZB_send(2,MWQZB_CONTROL_ID_BASE,1,data)==1 && tx[0].bus==2u);
    CHECK(tx[0].header.Identifier==0x201 && tx[0].header.IdType==FDCAN_STANDARD_ID);
    CHECK(tx[0].header.DataLength==8 && tx[0].header.FDFormat==FDCAN_FD_CAN);
    CHECK(tx[0].header.BitRateSwitch==FDCAN_BRS_OFF && tx[0].data[7]==0xac);
    CHECK(mwQZB_send(0,MWQZB_CONTROL_ID_BASE,1,data)==-1 && tx_count==1u);
    FDCAN_RxHeaderTypeDef h = {.Identifier=1,.DataLength=8,.FDFormat=FDCAN_FD_CAN,.BitRateSwitch=FDCAN_BRS_ON};
    inject(&hfdcan3,h);
    mwQZB_feedback_t fb;
    CHECK(mwQZB_get_feedback(2,1,&fb) && fb.count==1 && fb.time==123);
    CHECK(fb.status==0x0607 && fb.temperature==-35);
    h.Identifier=9; inject(&hfdcan3,h);
    h.Identifier=1; h.IdType=FDCAN_EXTENDED_ID; inject(&hfdcan3,h);
    CHECK(mwQZB_get_feedback(2,1,&fb) && fb.count==1);
    CHECK(bsp_can_stats(2)->tx>0 && bsp_can_stats(2)->rx>0);
    free_slots[2]=0; CHECK(mwQZB_send(2,MWQZB_CONTROL_ID_BASE,1,data)==0);
    free_slots[2]=8; fail_tx=1; CHECK(mwQZB_send(2,MWQZB_CONTROL_ID_BASE,1,data)==-1); fail_tx=0;
    mwQZB_pack_state(data,MWQZB_STATE_ENABLE);
    CHECK(mwQZB_send(2,MWQZB_STATE_ID_BASE,1,data)==1);
    CHECK(tx[tx_count-1].header.Identifier==0x101 && tx[tx_count-1].data[7]==MWQZB_STATE_ENABLE);
    mwQZB_pack_param(data,11,MWQZB_MODE_MIT);
    CHECK(mwQZB_send(2,MWQZB_PARAM_ID_BASE,1,data)==1);
    CHECK(tx[tx_count-1].header.Identifier==0x601 && tx[tx_count-1].data[6]==0x15);
    CHECK(bsp_can_stats(2)->tx_drop>0 && bsp_can_stats(2)->tx_error>0);
}

int main(void) {
    initialization(); translation(); errors(); mwSHS_path(); fd_compatibility();
    printf("Scenarios: 5; PASS: %u; FAIL: %u\n", passed, failed);
    return failed != 0u;
}
