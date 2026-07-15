#ifndef UART_LINE_H
#define UART_LINE_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* 单行最大长度（含结尾 '\0' 的 +1 在结构体内追加）。 */
#define APP_MAX_LINE_SIZE 512U

/* UART 数据来源。 */
typedef enum
{
  APP_UART_SOURCE_BT = 0,
  APP_UART_SOURCE_RD,
  APP_UART_SOURCE_GNSS
} app_uart_source_t;

/* 一行已组装完成的消息：来源 + 长度 + 原始字节（以 '\0' 结尾）。 */
typedef struct
{
  uint8_t source;
  uint16_t length;
  uint8_t data[APP_MAX_LINE_SIZE + 1U];
} app_line_msg_t;

#ifdef __cplusplus
}
#endif

#endif /* UART_LINE_H */
