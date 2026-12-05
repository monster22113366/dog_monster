/* Host HAL models DMA EN independently of HAL state and callback delivery. */
#include "usart.h"
#include "bsp_sbus.h"
#include "bsp_uart.h"
#include "app_uart_bench.h"
#include "app_ctrl.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

DMA_Stream_TypeDef fake_stream;
USART_TypeDef fake_u5, fake_u7;
static DMA_Stream_TypeDef rx_stream;
static DMA_HandleTypeDef tx_dma = {.Instance=DMA1_Stream1,.State=HAL_DMA_STATE_READY};
static DMA_HandleTypeDef rx_dma = {.Instance=&rx_stream};
UART_HandleTypeDef huart7 = {.Instance=UART7,.hdmatx=&tx_dma,.gState=HAL_UART_STATE_READY,.Init={2000000}};
UART_HandleTypeDef huart5 = {.Instance=UART5,.hdmarx=&rx_dma,.Init={100000}};
unsigned clock_enables, basepri, primask;
static uint32_t now;
static unsigned starts, aborts, rx_arms;
static int sync_abort=1, fail_start, fail_abort, finish_during_start;
static const uint8_t *inflight;
static uint8_t *rx;
static uint16_t size;
#if !APP_UART_BENCH_ENABLE
static const uint8_t data[16]="0123456789abcde";
static const bsp_uart_stats_t *s;
#endif
uint32_t HAL_GetTick(void) { return now; }

HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *u, const uint8_t *p, uint16_t n)
{
    assert(u==&huart7 && basepri && basepri<=112 && !primask && n && clock_enables);
    if (fail_start) return HAL_ERROR;
    assert(!(fake_stream.CR & DMA_SxCR_EN) && u->gState==HAL_UART_STATE_READY);
    starts++;
    inflight=p;
    size=n;
    tx_dma.State=u->gState=2;
    assert(HAL_DMA_Start_IT(u->hdmatx,0,0,n)==HAL_OK);
    assert(!(fake_stream.CR & DMA_IT_HT)); /* Before DMAT lets a byte move. */
    fake_u7.CR3=USART_CR3_DMAT;
    if (finish_during_start) fake_stream.CR &= ~DMA_SxCR_EN;
    return HAL_OK;
}
static void stopped(void)
{
    fake_stream.CR=0;
    fake_u7.CR3=fake_u7.CR1=0;
    tx_dma.State=HAL_DMA_STATE_READY;
    huart7.gState=HAL_UART_STATE_READY;
}
static void complete(void)
{
    assert(!(fake_stream.CR & DMA_IT_HT));
    stopped();
    HAL_UART_TxCpltCallback(&huart7);
}
HAL_StatusTypeDef HAL_UART_AbortTransmit_IT(UART_HandleTypeDef *u)
{
    assert(u==&huart7 && basepri && !primask);
    aborts++;
    fake_u7.CR3=fake_u7.CR1=0;
    if (fail_abort) return HAL_ERROR;
    if (sync_abort) HAL_UART_AbortTransmitCpltCallback(u);
    return HAL_OK;
}
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *u,uint8_t *p,uint16_t n)
{
    assert(u==&huart5 && n==BSP_SBUS_DMA_LEN && clock_enables);
    rx=p;
    rx_arms++;
    assert(HAL_DMA_Start_IT(u->hdmarx,0,0,n)==HAL_OK);
    assert(rx_stream.CR & DMA_IT_HT); /* Wrapper must pass UART5 through. */
    return HAL_OK;
}

#if APP_UART_BENCH_ENABLE
volatile ctrl_debug_t g_ctrl;
static uint32_t cycles, clock_hz = 100000000u;
uint32_t bsp_dwt_now(void) { cycles+=37; return cycles; }
uint32_t bsp_dwt_clock_hz(void) { return clock_hz; }
static void emit(void)
{
    if (fake_stream.CR & DMA_SxCR_EN) {
        assert(fwrite(inflight,1,size,stdout)==size);
        complete();
    }
}
int main(int argc, char **argv)
{
    if (argc == 2 && !strcmp(argv[1], "stall")) {
        clock_hz = 0;
        app_uart_bench_init();
        now = 2000;
        app_uart_bench_service();
        assert(g_uart_bench.next_seq == 2 && g_uart_bench.generated_frames == 2);
#if APP_UART_BENCH_RATE
        assert(g_uart_bench.due_frames == APP_UART_BENCH_RATE / 100u);
        assert(g_uart_bench.skipped_frames == g_uart_bench.due_frames - 2);
#endif
        assert(g_uart_bench.service_last_cycles == UINT32_MAX);
        assert(g_uart_bench.service_max_cycles == UINT32_MAX && !g_uart_bench.clock_hz);
        return 0;
    }
    app_uart_bench_init();
    for (now=1; now<=200; now++) {
        for (unsigned k=0;k<4;k++) { app_uart_bench_service(); emit(); }
    }
    for (unsigned k=0;k<4;k++) { now+=3; bsp_uart_service(); emit(); }
    assert(g_uart_bench.service_calls==800 && g_uart_bench.service_last_cycles==37);
    assert(g_uart_bench.service_total_cycles==800*37 && !g_uart_bench.skipped_frames);
    assert(!primask && !basepri);
    return 0;
}
#else
static void queue_test(void)
{
    assert(BSP_UART_TX_CAPACITY==16);
    uint8_t buf[7]="ABCDEF";
    now=UINT32_MAX;
    assert(bsp_uart_send(0,buf,7)==1);
    memset(buf,0,sizeof(buf));
    bsp_uart_service();
    assert(!starts);
    now+=2;
    bsp_uart_service();
    assert(starts==1 && size==7 && !memcmp(inflight,"ABCDEF",7));
    assert(bsp_uart_send(0,data,9)==1 && bsp_uart_send(0,data,1)==0);
    assert(bsp_uart_init(0)==-1 && bsp_uart_init(1)==0);
    assert(!memcmp(inflight,"ABCDEF",7));
    complete();
    assert(s->queued_bytes==16 && !s->completions);
    bsp_uart_service();
    assert(size==9 && !memcmp(inflight,data,9));
    complete(); bsp_uart_service();
    assert(s->completed_bytes==16 && !s->queued_bytes && s->peak_bytes==16);
    assert(bsp_uart_send(0,data,12)==1);
    bsp_uart_service(); complete(); bsp_uart_service();
    assert(bsp_uart_send(0,data,10)==1 && bsp_uart_send(0,data,7)==0);
    bsp_uart_service();
    assert(size==4 && !memcmp(inflight,data,4));
    complete(); bsp_uart_service();
    assert(s->state==BSP_UART_IDLE);
    now+=2; bsp_uart_service();
    assert(size==6 && !memcmp(inflight,data+4,6));
    complete(); bsp_uart_service();
    assert(s->enqueued_bytes==38 && s->completed_bytes==38 && s->enqueued==4);
    assert(s->rejected_full==2 && s->completions==5 && s->dma_starts==5);
    assert(bsp_uart_init(0)==0 && bsp_uart_send(0,data,1)==BSP_UART_DISABLED);
}

static void sbus_test(void)
{
    assert(clock_enables==1 && !rx_arms);
    assert(bsp_sbus_init()==0 && clock_enables==2 && !(rx_stream.CR&DMA_IT_HT));
    memset(rx,0x4a,25); rx[0]=0x0f; rx[24]=0;
    HAL_UARTEx_RxEventCallback(&huart5,25);
    uint8_t copy[25];
    assert(bsp_sbus_read(copy)==1 && copy[1]==0x4a);
    memset(rx,0x31,25);
    HAL_UARTEx_RxEventCallback(&huart5,25);
    HAL_UARTEx_RxEventCallback(&huart5,24);
    assert(bsp_sbus_read(copy)==1 && copy[1]==0x4a);
    rx[0]=0x0f; rx[24]=0;
    HAL_UARTEx_RxEventCallback(&huart5,25);
    HAL_UART_ErrorCallback(&huart5);
    HAL_UARTEx_RxEventCallback(&huart7,25);
    uint32_t bad,err;
    bsp_sbus_stats(&bad,&err);
    assert(bsp_sbus_read(copy)==2 && copy[1]==0x31 && rx_arms==6 && bad==2 && err==1);
    bsp_uart_service();
    assert(!s->errors && !s->dma_starts);
}

static void fault_test(const char *mode)
{
    assert(bsp_uart_send(0,data,12)==1);
    fail_start=!strcmp(mode,"start") || !strcmp(mode,"limit");
    sync_abort=strcmp(mode,"async") && strcmp(mode,"no_callback");
    fail_abort=!strcmp(mode,"abort_error");
    bsp_uart_service();
    if (!fail_start) {
        if (!strcmp(mode,"timeout")) {
            stopped(); /* DMA TC but no UART TC callback. */
            now+=20;
        } else {
            HAL_UART_ErrorCallback(&huart7);
        }
        bsp_uart_service();
    }
    assert(aborts==1 && !s->completed_bytes && s->queued_bytes==12);
    assert(bsp_uart_send(0,data,1)==-1);
    if (fail_abort) {
        assert(s->state==BSP_UART_FAULT && s->recovery_failures==1);
        return;
    }
    assert(s->state==BSP_UART_ABORTING);
    if (!strcmp(mode,"stuck")) {
        /* HAL_OK + synchronous callback and READY flags, but stream still enabled. */
        huart7.gState=HAL_UART_STATE_READY; tx_dma.State=HAL_DMA_STATE_READY;
        now+=11; bsp_uart_service();
        assert(s->state==BSP_UART_FAULT && s->queued_bytes==12 && !s->dropped_bytes);
        assert(bsp_uart_init(1)==-1 && bsp_uart_init(0)==-1);
        return;
    }
    if (!sync_abort) {
        stopped(); bsp_uart_service(); /* Hardware quiet but callback still missing. */
        assert(s->state==BSP_UART_ABORTING);
        if (!strcmp(mode,"no_callback")) {
            now+=11; bsp_uart_service();
            assert(s->state==BSP_UART_FAULT && s->queued_bytes==12);
            return;
        }
        HAL_UART_AbortTransmitCpltCallback(&huart7);
    } else if (!fail_start && !s->timeouts) {
        bsp_uart_service(); /* Early callback alone must not free active memory. */
        assert(s->queued_bytes==12 && s->state==BSP_UART_ABORTING);
        stopped();
    }
    bsp_uart_service();
    assert(s->state==BSP_UART_IDLE && s->recoveries==1 && s->dropped_bytes==12);
    assert(s->timeouts==(unsigned)(!strcmp(mode,"timeout")));
    assert(s->start_errors==(unsigned)fail_start);
    if (!strcmp(mode,"limit")) {
        for (int i=0;i<2;i++) {
            assert(bsp_uart_send(0,data,8)==1);
            bsp_uart_service(); bsp_uart_service();
        }
        assert(s->state==BSP_UART_FAULT && aborts==3);
        return;
    }
    fail_start=0;
    assert(bsp_uart_send(0,data+2,8)==1);
    bsp_uart_service();
    assert(size==8 && !memcmp(inflight,data+2,8));
    complete(); bsp_uart_service();
    assert(s->completed_bytes==8 && !s->queued_bytes);
}

int main(int argc,char **argv)
{
    assert(argc==2 && !bsp_uart_stats(3));
    s=bsp_uart_stats(0);
    assert(bsp_uart_send(0,data,1)==-2 && bsp_uart_init(2)==-1);
    basepri=96;
    assert(bsp_uart_init(1)==0 && basepri==96);
    basepri=0;
    assert(bsp_uart_send(1,data,1)==-1 && bsp_uart_send(0,NULL,1)==-1 && bsp_uart_send(0,data,0)==-1);
    if (!strcmp(argv[1],"queue")) queue_test();
    else if (!strcmp(argv[1],"early")) {
        finish_during_start=1;
        assert(bsp_uart_send(0,data,8)==1);
        bsp_uart_service();
        assert(!fake_stream.CR && s->queued_bytes==8 && !s->completed_bytes);
        complete(); bsp_uart_service();
        assert(s->completed_bytes==8 && !s->queued_bytes && s->completions==1);
    }
    else if (!strcmp(argv[1],"sbus")) sbus_test();
    else fault_test(argv[1]);
    assert(!primask && !basepri);
}
#endif
