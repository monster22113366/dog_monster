#include "bsp_uart.h"
#include "bsp_uart_irq.h"
#include "bsp_dma_memory.h"
#include "usart.h"
#include <string.h>

_Static_assert(BSP_UART_TX_CAPACITY > 0 && BSP_UART_TX_CAPACITY <= UINT16_MAX, "HAL DMA length");
_Static_assert(BSP_UART_TX_THRESHOLD > 0 && BSP_UART_TX_THRESHOLD <= BSP_UART_TX_CAPACITY, "TX threshold");

enum { UART_IRQ_PRIORITY = 7, TX_MARGIN_MS = 10, ABORT_LIMIT_MS = 10, FAILURE_LIMIT = 3 };
static uint8_t uart7_dma_tx[BSP_UART_TX_CAPACITY] BSP_DMA_BUFFER(uart7_tx);
static bsp_uart_stats_t uart7_stats;
static unsigned read_at, active_bytes, consecutive_errors;
static uint32_t pending_since, started_at, deadline_ms;
static volatile uint32_t events;

/* Both TX IRQs are priority 7. Only Main consumes events or enters HAL TX APIs.
 * BASEPRI also preserves an already stricter caller mask. TIM6/SBUS can preempt. */
static uint32_t tx_lock(void)
{
    uint32_t saved = __get_BASEPRI();
    __set_BASEPRI_MAX(UART_IRQ_PRIORITY << (8u - __NVIC_PRIO_BITS));
    __DSB();
    __ISB();
    return saved;
}

static void tx_unlock(uint32_t saved)
{
    __set_BASEPRI(saved);
    __ISB();
}

/* This HAL arms DMA before asserting UART DMAT. Disable HT inside that interval:
 * clearing HTIE by read/modify/write after DMAT is set could write back a stale
 * EN if a short stream finished during preemption. Other DMA users pass through. */
HAL_StatusTypeDef __real_HAL_DMA_Start_IT(DMA_HandleTypeDef *, uint32_t, uint32_t, uint32_t);
HAL_StatusTypeDef __wrap_HAL_DMA_Start_IT(DMA_HandleTypeDef *dma, uint32_t source,
                                          uint32_t destination, uint32_t length)
{
    HAL_StatusTypeDef result = __real_HAL_DMA_Start_IT(dma, source, destination, length);
    if (result == HAL_OK && dma == huart7.hdmatx)
        __HAL_DMA_DISABLE_IT(dma, DMA_IT_HT);
    return result;
}

void bsp_uart_tx_event(uint32_t event)
{
    events |= event;
}

static int tx_stopped(void)
{
    return !(DMA1_Stream1->CR & DMA_SxCR_EN) && !(huart7.Instance->CR3 & USART_CR3_DMAT) &&
           !(huart7.Instance->CR1 & USART_CR1_TCIE) &&
           huart7.hdmatx->State == HAL_DMA_STATE_READY && huart7.gState == HAL_UART_STATE_READY;
}

int bsp_uart_init(uint32_t mask)
{
    if (mask & ~BSP_UART_MASK(BSP_UART_PORT7)) return -1;
    if (uart7_stats.state == BSP_UART_FAULT || uart7_stats.state == BSP_UART_ABORTING) return -1;
    if (!mask) {
        if (uart7_stats.queued_bytes) return -1;
        uart7_stats.state = BSP_UART_OFF;
        return 0;
    }
    if (uart7_stats.state != BSP_UART_OFF) return 0;
    if (huart7.Instance != UART7 || !huart7.hdmatx || huart7.hdmatx->Instance != DMA1_Stream1 ||
        huart7.hdmatx->Init.Mode != DMA_NORMAL || huart7.Init.BaudRate != 2000000u ||
        !tx_stopped()) return -1;
    bsp_dma_memory_enable();
    uint32_t saved = tx_lock();
    events = 0;
    uart7_stats.state = BSP_UART_IDLE;
    tx_unlock(saved);
    return 0;
}

int bsp_uart_send(uint8_t port, const void *data, size_t length)
{
    if (port != BSP_UART_PORT7) return -1;
    if (uart7_stats.state == BSP_UART_OFF) {
        uart7_stats.rejected_disabled++;
        return BSP_UART_DISABLED;
    }
    if (!data || !length || uart7_stats.state == BSP_UART_ABORTING || uart7_stats.state == BSP_UART_FAULT) {
        uart7_stats.rejected_error++;
        return -1;
    }
    if (length > BSP_UART_TX_CAPACITY - uart7_stats.queued_bytes) {
        uart7_stats.rejected_full++;
        return 0;
    }
    /* queued_bytes INCLUDES the in-flight interval. IRQs never move either cursor. */
    if (uart7_stats.queued_bytes == active_bytes) pending_since = HAL_GetTick();
    unsigned write_at = (read_at + uart7_stats.queued_bytes) % BSP_UART_TX_CAPACITY;
    size_t first = BSP_UART_TX_CAPACITY - write_at;
    if (first > length) first = length;
    memcpy(&uart7_dma_tx[write_at], data, first);
    if (first < length) memcpy(uart7_dma_tx, (const uint8_t *)data + first, length - first);
    uart7_stats.queued_bytes += (uint32_t)length;
    uart7_stats.enqueued++;
    uart7_stats.enqueued_bytes += (uint32_t)length;
    if (uart7_stats.queued_bytes > uart7_stats.peak_bytes) uart7_stats.peak_bytes = uart7_stats.queued_bytes;
    return 1;
}

static void latch_fault(void)
{
    uart7_stats.recovery_failures++;
    uart7_stats.state = BSP_UART_FAULT;
}

/* Called with TX IRQs masked. HAL may call AbortTransmitCplt before it returns. */
static void begin_abort(uint32_t now)
{
    uart7_stats.errors++;
    consecutive_errors++;
    events = 0;
    uart7_stats.state = BSP_UART_ABORTING;
    started_at = now;
    if (HAL_UART_AbortTransmit_IT(&huart7) != HAL_OK) latch_fault();
}

static void service_locked(uint32_t now)
{
    if (uart7_stats.state == BSP_UART_ABORTING) {
        if ((events & BSP_UART_TX_ABORTED) && tx_stopped()) {
            /* A wrap can split an application record. Drop the entire outstanding
             * queue, not just its uncertain DMA prefix. Never replay it. */
            __DMB();
            uart7_stats.dropped_bytes += uart7_stats.queued_bytes;
            uart7_stats.queued_bytes = 0;
            read_at = active_bytes = 0;
            events = 0;
            if (consecutive_errors >= FAILURE_LIMIT) latch_fault();
            else {
                uart7_stats.recoveries++;
                uart7_stats.state = BSP_UART_IDLE;
            }
        } else if (now - started_at >= ABORT_LIMIT_MS) {
            /* Keep all storage pinned for the rest of this boot. */
            latch_fault();
        }
        return;
    }
    if (events & BSP_UART_TX_ERROR) {
        begin_abort(now);
        return;
    }
    if (uart7_stats.state == BSP_UART_ACTIVE) {
        if (events & BSP_UART_TX_DONE) {
            if (!tx_stopped()) {
                begin_abort(now);
                return;
            }
            __DMB();
            uart7_stats.completions++;
            uart7_stats.completed_bytes += active_bytes;
            uart7_stats.queued_bytes -= active_bytes;
            read_at = (read_at + active_bytes) % BSP_UART_TX_CAPACITY;
            active_bytes = consecutive_errors = 0;
            uart7_stats.state = BSP_UART_IDLE;
        } else {
            if (now - started_at >= deadline_ms) {
                uart7_stats.timeouts++;
                begin_abort(now);
            }
            return;
        }
    }
    events = 0;
    if (!uart7_stats.queued_bytes || (uart7_stats.queued_bytes < BSP_UART_TX_THRESHOLD &&
                                now - pending_since < BSP_UART_TX_WAIT_MS)) return;

    active_bytes = BSP_UART_TX_CAPACITY - read_at;
    if (active_bytes > uart7_stats.queued_bytes) active_bytes = uart7_stats.queued_bytes;
    uart7_stats.state = BSP_UART_ACTIVE;
    started_at = now;
    /* 2 Mbps 8N1 = 200 wire bytes/ms, plus service/interrupt margin. */
    deadline_ms = (active_bytes + 199u) / 200u + TX_MARGIN_MS;
    __DMB();
    if (HAL_UART_Transmit_DMA(&huart7, uart7_dma_tx + read_at, (uint16_t)active_bytes) != HAL_OK) {
        uart7_stats.start_errors++;
        begin_abort(now);
        return;
    }
    uart7_stats.dma_starts++;
}

void bsp_uart_service(void)
{
    if (uart7_stats.state == BSP_UART_OFF || uart7_stats.state == BSP_UART_FAULT) return;
    uint32_t saved = tx_lock();
    service_locked(HAL_GetTick());
    tx_unlock(saved);
}

const bsp_uart_stats_t *bsp_uart_stats(uint8_t port)
{
    return port == BSP_UART_PORT7 ? &uart7_stats : NULL;
}
