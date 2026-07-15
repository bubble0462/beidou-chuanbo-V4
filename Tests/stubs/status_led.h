/* Tests/stubs/status_led.h —— host 单测桩：仅声明 bd2_tx/bd2_parser 依赖的两个通知函数。
 * 真实实现在 Bsp/Src/status_led.c；测试里用计数器桩记录调用。 */
#pragma once
void StatusLed_NotifySafeDispatchFailed(void);
void StatusLed_NotifySosDispatchFailed(void);
void StatusLed_NotifyBdfkiResult(uint8_t result);
