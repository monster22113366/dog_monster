#ifndef BSP_DWT_H
#define BSP_DWT_H

#include <stdint.h>

typedef enum {
    BSP_DWT_UNINITIALIZED = 0,
    BSP_DWT_READY,
    BSP_DWT_NO_CLOCK,
    BSP_DWT_TRACE_DISABLED,
    BSP_DWT_NO_CYCCNT,
    BSP_DWT_ENABLE_FAILED,
    BSP_DWT_STALLED
} bsp_dwt_status_t;

/* 在时钟配置完成后调用。保留 CYCCNT 的当前值，重新验证使能及计数。 */
bsp_dwt_status_t bsp_dwt_init(void);
uint32_t bsp_dwt_now(void);

/* 两次采样间隔须小于 2^32 个内核周期，允许跨过零点。 */
static inline uint32_t bsp_dwt_elapsed_cycles(uint32_t start, uint32_t end)
{
    return end - start;
}

/* 初始化成功时的 SystemCoreClock 快照。失败或尚未初始化时为 0。 */
uint32_t bsp_dwt_clock_hz(void);
/* 向下取整到 us，结果超出 uint32_t 或无有效主频时返回 UINT32_MAX。 */
uint32_t bsp_dwt_cycles_to_us(uint32_t cycles);

#endif
