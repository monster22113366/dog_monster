/* CMSIS 寄存器替身；快照测试使用真实 bsp_critical.h。 */
#ifndef TEST_STM32H7XX_H
#define TEST_STM32H7XX_H
#include <stdint.h>
extern uint32_t test_primask, test_critical_entries;
static inline uint32_t __get_PRIMASK(void) { return test_primask; }
#ifdef TEST_CRITICAL_HOOK
void test_before_disable(void);
#endif
static inline void __disable_irq(void) {
#ifdef TEST_CRITICAL_HOOK
    test_before_disable();
#endif
    test_primask = 1u; ++test_critical_entries;
}
static inline void __enable_irq(void) { test_primask = 0u; }
#endif
