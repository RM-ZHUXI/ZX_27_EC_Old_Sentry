#ifndef NUC_NAVIGATION_HOST_TEST_MAIN_H
#define NUC_NAVIGATION_HOST_TEST_MAIN_H

#include <cstdint>

// 仅用于单线程桌面测试。
uint32_t HAL_GetTick();
inline uint32_t __get_PRIMASK() { return 0U; }
inline void __disable_irq() {}
inline void __set_PRIMASK(uint32_t) {}

#endif
