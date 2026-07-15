/*
 * bd2_parser.c
 * BD2 终端应答帧 $BDFKI 解析。从 freertos.c 抽出，行为不变。
 */

#include "bd2_parser.h"
#include "bd2_frame.h"
#include "bd2_tx.h"
#include "status_led.h"

#include <string.h>

void App_ProcessBdfkiStatus(const app_line_msg_t *msg)
{
  const char *frame;
  const char *cursor;
  uint8_t commaCount = 0U;
  uint8_t result;
  app_bd2_tx_kind_t kind;

  if ((msg == NULL) || (msg->source != APP_UART_SOURCE_RD))
  {
    return;
  }

  frame = (const char *)msg->data;
  while ((*frame == ' ') || (*frame == '\r') || (*frame == '\n'))
  {
    frame++;
  }

  if ((strncmp(frame, "$BDFKI,", 7U) != 0) ||
      (App_IsValidNmeaChecksum(frame) == 0U))
  {
    return;
  }

  /* $BDFKI,<time>,TCQ,Y|N,<reason>,...*CS.  The event is accepted only
   * for the single CCTXA transaction currently awaiting this response. */
  for (cursor = frame; (*cursor != '\0') && (*cursor != '*'); cursor++)
  {
    if (*cursor == ',')
    {
      commaCount++;
      if (commaCount == 3U)
      {
        cursor++;
        if (((*cursor == 'Y') || (*cursor == 'y')) &&
            ((*(cursor + 1) == ',') || (*(cursor + 1) == '*')))
        {
          result = 1U;
        }
        else if (((*cursor == 'N') || (*cursor == 'n')) &&
                 ((*(cursor + 1) == ',') || (*(cursor + 1) == '*')))
        {
          result = 0U;
        }
        else
        {
          return;
        }

        kind = App_FinishBd2Tx();
        if ((kind == APP_BD2_TX_SAFE) || (kind == APP_BD2_TX_SOS))
        {
          StatusLed_NotifyBdfkiResult(result);
        }
        return;
      }
    }
  }
}
