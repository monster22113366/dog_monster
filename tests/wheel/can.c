#include "fdcan.h"
#include "app_config.h"
#include "bsp_can.h"
#include <assert.h>
#include <stdlib.h>

FDCAN_HandleTypeDef hfdcan1, hfdcan2, hfdcan3;
static unsigned starts, tx, rx, pending;
static FDCAN_GlobalTypeDef third;

static unsigned bit(const FDCAN_HandleTypeDef *h) {
    return h == &hfdcan1 ? 1u : h == &hfdcan2 ? 2u : 4u;
}
static void active(const FDCAN_HandleTypeDef *h) {
    assert(h != &hfdcan3 || APP_WHEEL_ENABLE);
}
void Error_Handler(void) { abort(); }
HAL_StatusTypeDef HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef *h,uint32_t a,uint32_t b,uint32_t c,uint32_t d) {
    (void)a; (void)b; (void)c; (void)d; active(h); return HAL_OK;
}
HAL_StatusTypeDef HAL_FDCAN_ConfigTxDelayCompensation(FDCAN_HandleTypeDef *h,uint32_t a,uint32_t b) {
    (void)a; (void)b; active(h); return HAL_OK;
}
HAL_StatusTypeDef HAL_FDCAN_EnableTxDelayCompensation(FDCAN_HandleTypeDef *h) { active(h); return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_ActivateNotification(FDCAN_HandleTypeDef *h,uint32_t a,uint32_t b) {
    (void)a; (void)b; active(h); return HAL_OK;
}
HAL_StatusTypeDef HAL_FDCAN_Start(FDCAN_HandleTypeDef *h) { active(h); starts |= bit(h); return HAL_OK; }
uint32_t HAL_FDCAN_GetTxFifoFreeLevel(const FDCAN_HandleTypeDef *h) { active(h); return 1; }
HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *h,const FDCAN_TxHeaderTypeDef *a,const uint8_t *d) {
    (void)a; (void)d; active(h); tx |= bit(h); return HAL_OK;
}
HAL_StatusTypeDef HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *h,uint32_t fifo,FDCAN_RxHeaderTypeDef *hdr,uint8_t *data) {
    (void)fifo; (void)data; active(h);
    if (!pending) return HAL_ERROR;
    pending = 0;
    *hdr = (FDCAN_RxHeaderTypeDef){.RxFrameType=FDCAN_DATA_FRAME,.IdType=FDCAN_STANDARD_ID};
    return HAL_OK;
}
static void receive(uint8_t bus,const bsp_can_frame_t *frame) { (void)frame; rx |= 1u << bus; }

int main(void) {
    unsigned mask = APP_WHEEL_ENABLE ? 7 : 3;
    hfdcan3.Instance = &third;
    for (unsigned i = 0; i < 3; ++i) bsp_can_set_rx_callback(i,receive);
    bsp_can_init(mask);
    assert(starts == mask);
    bsp_can_frame_t f = {0};
    FDCAN_HandleTypeDef *handles[] = {&hfdcan1,&hfdcan2,&hfdcan3};
    for (unsigned i = 0; i < 3; ++i) {
        assert(bsp_can_send(i,&f) == ((mask & (1u << i)) ? 1 : BSP_CAN_DISABLED));
        pending = 1;
        HAL_FDCAN_RxFifo0Callback(handles[i],0);
    }
    assert(tx == mask && rx == mask);
    third.CCCR = FDCAN_CCCR_INIT;
    HAL_FDCAN_ErrorStatusCallback(&hfdcan3,FDCAN_IT_BUS_OFF);
    assert(third.CCCR == (APP_WHEEL_ENABLE ? 0 : FDCAN_CCCR_INIT));
    assert(bsp_can_stats(2)->bus_off == APP_WHEEL_ENABLE);
}
