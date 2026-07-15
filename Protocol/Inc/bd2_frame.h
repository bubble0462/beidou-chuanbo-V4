#ifndef BD2_FRAME_H
#define BD2_FRAME_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* 北斗二号短报文单条文本最大长度（字节）。定位上报包同样按此长度设计。 */
#define APP_BD2_TEXT_MAX_LEN    78U
#define APP_BD2_HEX_MAX_LEN     (APP_BD2_TEXT_MAX_LEN * 2U)
#define APP_BD2_FRAME_MAX_LEN   220U

/*
 * 北二短报文协议组帧。
 * 最终格式：$CCTXA,<目标卡号>,1,1,<ASCII转HEX文本>*CS\r\n
 * 成功返回 1，参数非法或超长返回 0。
 */
uint8_t App_BuildBd2ShortMessage(const char *targetCardId,
                                 const char *text,
                                 uint8_t *frame,
                                 uint16_t *frameLength);

/* NMEA 校验和验证：校验 '$' 与 '*' 之间字节的 XOR 是否等于 '*' 后两位十六进制。 */
uint8_t App_IsValidNmeaChecksum(const char *sentence);

/* 单个十六进制字符转数值，非法字符返回 -1。 */
int8_t App_HexNibble(char value);

#ifdef __cplusplus
}
#endif

#endif /* BD2_FRAME_H */
