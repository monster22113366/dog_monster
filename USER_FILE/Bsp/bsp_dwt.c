#include "bsp_dwt.h"
#include "stm32h7xx.h"

/* 此版 CMSIS 提供 DWT->LSR/LAR，未命名 DWT 的 CoreSight 软件锁位及钥匙。 */
#define DWT_LSR_LOCK_PRESENT (1u << 0)
#define DWT_LSR_LOCKED       (1u << 1)
#define DWT_UNLOCK_KEY       0xC5ACCE55u

static uint32_t s_clock_hz;

bsp_dwt_status_t bsp_dwt_init(void)
{
    s_clock_hz = 0u;
    if (SystemCoreClock == 0u)
        return BSP_DWT_NO_CLOCK;

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    __DSB();
    __ISB();
    if ((CoreDebug->DEMCR & CoreDebug_DEMCR_TRCENA_Msk) == 0u)
        return BSP_DWT_TRACE_DISABLED;
    if ((DWT->CTRL & DWT_CTRL_NOCYCCNT_Msk) != 0u)
        return BSP_DWT_NO_CYCCNT;

    if ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) == 0u) {
        const uint32_t lock = DWT_LSR_LOCK_PRESENT | DWT_LSR_LOCKED;
        if ((DWT->LSR & lock) == lock) {
            DWT->LAR = DWT_UNLOCK_KEY;
            __DSB();
        }
        DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
        __DSB();
        __ISB();
        if ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) == 0u)
            return BSP_DWT_ENABLE_FAILED;
    }

    const uint32_t before = DWT->CYCCNT;
    for (unsigned i = 0; i < 8u; ++i)
        __NOP();
    if (DWT->CYCCNT == before)
        return BSP_DWT_STALLED;

    s_clock_hz = SystemCoreClock;
    return BSP_DWT_READY;
}

uint32_t bsp_dwt_now(void)
{
    return DWT->CYCCNT;
}

uint32_t bsp_dwt_clock_hz(void)
{
    return s_clock_hz;
}

uint32_t bsp_dwt_cycles_to_us(uint32_t cycles)
{
    if (s_clock_hz == 0u)
        return UINT32_MAX;
    const uint64_t us = (uint64_t)cycles * 1000000u / s_clock_hz;
    return us > UINT32_MAX ? UINT32_MAX : (uint32_t)us;
}
