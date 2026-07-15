#ifndef APP_H
#define APP_H

#ifdef __cplusplus
extern "C" {
#endif

#include "uart_line.h"
#include <stdint.h>

typedef enum
{
  APP_MODE_RD = 0,
  APP_MODE_RN
} app_mode_t;

/* 启动运行时（由 defaultTask 首先调用，完成上电自检/读卡/模式初始化）。 */
void App_StartRuntime(void);

/* 蓝牙命令消息处理（由 btTask 调用）。 */
void App_HandleBtMessage(const app_line_msg_t *msg);

/* 模块（RD/GNSS）消息处理（由 moduleTask 调用，含 RD 透传与 GNSS/围栏/定位上报编排）。 */
void App_ProcessModuleMessage(const app_line_msg_t *msg);

/* 模式切换（由 defaultTask 在收到模式信号量后调用）。 */
void App_SwitchMode(app_mode_t mode);

/* SAFE / SOS 动作（由 defaultTask 在收到按键信号量后调用）。 */
void App_HandleSafeAction(void);
void App_HandleSosAction(void);

/* 循环发送轮询（由 defaultTask 周期调用）。 */
void App_PollLoopSend(void);

/* 发送 BD2 短报文（fence_manager 报警与测试桩引用此符号）。 */
uint8_t App_SendBd2Message(const char *targetCardId, const char *text);

#ifdef __cplusplus
}
#endif

#endif /* APP_H */
