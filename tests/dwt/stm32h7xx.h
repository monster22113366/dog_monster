/* Host-only CMSIS register model, selected by the offline test include path. */
#ifndef TEST_STM32H7XX_H
#define TEST_STM32H7XX_H

#include <stdint.h>

extern uint32_t SystemCoreClock;
extern struct mock_coredebug { uint32_t DEMCR; } mock_coredebug;
extern struct mock_dwt { uint32_t CTRL, CYCCNT, LAR, LSR; } mock_dwt;
#define CoreDebug (&mock_coredebug)
#define DWT (&mock_dwt)
#define CoreDebug_DEMCR_TRCENA_Msk (1u << 24)
#define DWT_CTRL_NOCYCCNT_Msk (1u << 25)
#define DWT_CTRL_CYCCNTENA_Msk 1u
void mock_sync(void);
void mock_nop(void);
#define __DSB() mock_sync()
#define __ISB() mock_sync()
#define __NOP() mock_nop()

#endif
