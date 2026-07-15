#ifndef BD2_PARSER_H
#define BD2_PARSER_H

#ifdef __cplusplus
extern "C" {
#endif

#include "uart_line.h"

/*
 * 解析 $BDFKI,<time>,TCQ,Y|N,<reason>,...*CS 应答帧。
 * 仅前缀 "$BDFKI," 且 NMEA 校验通过的帧才会终结当前 BD2 事务；
 * SAFE/SOS 事务的结果转发给状态灯。非 BDFKI 帧直接忽略。
 */
void App_ProcessBdfkiStatus(const app_line_msg_t *msg);

#ifdef __cplusplus
}
#endif

#endif /* BD2_PARSER_H */
