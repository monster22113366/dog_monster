#ifndef BSP_UART_H
#define BSP_UART_H
#include <stdint.h>
#include <stddef.h>

/* Logical ports start at 0. UART5 RX belongs to SBUS and is not a TX port. */
enum { BSP_UART_PORT7 = 0, BSP_UART_PORT_NUM };
#define BSP_UART_MASK(port) (1u << (port))
#define BSP_UART_DISABLED (-2)

#ifndef BSP_UART_TX_CAPACITY
#define BSP_UART_TX_CAPACITY 4096u
#endif
#ifndef BSP_UART_TX_THRESHOLD
#define BSP_UART_TX_THRESHOLD 512u
#endif
#ifndef BSP_UART_TX_WAIT_MS
#define BSP_UART_TX_WAIT_MS 2u
#endif

typedef enum {
    BSP_UART_OFF, BSP_UART_IDLE, BSP_UART_ACTIVE, BSP_UART_ABORTING, BSP_UART_FAULT
} bsp_uart_state_t;

typedef struct {
    uint32_t enqueued, enqueued_bytes, rejected_full, rejected_error, rejected_disabled;
    uint32_t dma_starts, start_errors, completions, completed_bytes;
    uint32_t errors, timeouts, recoveries, recovery_failures, dropped_bytes;
    uint32_t queued_bytes, peak_bytes;
    bsp_uart_state_t state;
} bsp_uart_stats_t;

/* Main only, after CubeMX peripheral initialization. 0 success, -1 invalid/busy.
 * Same mask is idempotent. A latched fault requires a firmware restart. */
int bsp_uart_init(uint32_t enabled_mask);
/* Main only. 1 copied in full, 0 insufficient space, -1 invalid/error, -2 disabled. */
int bsp_uart_send(uint8_t port, const void *data, size_t length);
/* Main only. At most one contiguous DMA start per call. Call regularly. */
void bsp_uart_service(void);
/* Main-owned lifetime counters (mod 2^32). Invalid port returns NULL. */
const bsp_uart_stats_t *bsp_uart_stats(uint8_t port);
#endif
