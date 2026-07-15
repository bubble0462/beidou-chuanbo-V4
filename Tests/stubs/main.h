/* Tests/stubs/main.h —— host 单测桩：HAL_GetTick 声明。
 * 真机经 main.h→stm32l4xx_hal.h 拉入；测试里由 test_bd2_tx.c 提供可控实现。 */
#pragma once
#include <stdint.h>
uint32_t HAL_GetTick(void);
