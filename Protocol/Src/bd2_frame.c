/*
 * bd2_frame.c
 * 北斗二号短报文 NMEA 组帧与校验（纯函数，无状态）。
 * 从 freertos.c 抽出，行为不变。
 */

#include "bd2_frame.h"

#include <stdio.h>
#include <string.h>

static uint8_t App_EncodeHexText(const char *text, char *hexBuffer, size_t hexBufferSize);
static uint8_t App_CalcXorChecksum(const char *text);

uint8_t App_BuildBd2ShortMessage(const char *targetCardId,
                                 const char *text,
                                 uint8_t *frame,
                                 uint16_t *frameLength)
{
  char hexPayload[APP_BD2_HEX_MAX_LEN + 1U];
  char body[APP_BD2_FRAME_MAX_LEN];
  int written = 0;
  uint8_t checksum = 0U;

  if ((targetCardId == NULL) || (text == NULL) || (frame == NULL) || (frameLength == NULL))
  {
    return 0U;
  }

  if (App_EncodeHexText(text, hexPayload, sizeof(hexPayload)) == 0U)
  {
    return 0U;
  }

  written = snprintf(body, sizeof(body), "CCTXA,%s,1,1,%s", targetCardId, hexPayload);
  if ((written <= 0) || ((size_t)written >= sizeof(body)))
  {
    return 0U;
  }

  checksum = App_CalcXorChecksum(body);

  written = snprintf((char *)frame, APP_BD2_FRAME_MAX_LEN, "$%s*%02X\r\n", body, checksum);
  if ((written <= 0) || ((size_t)written >= APP_BD2_FRAME_MAX_LEN))
  {
    return 0U;
  }

  *frameLength = (uint16_t)written;
  return 1U;
}

static uint8_t App_EncodeHexText(const char *text, char *hexBuffer, size_t hexBufferSize)
{
  size_t textLength = 0U;
  size_t i = 0U;
  int written = 0;

  if ((text == NULL) || (hexBuffer == NULL) || (hexBufferSize == 0U))
  {
    return 0U;
  }

  textLength = strlen(text);
  if ((textLength == 0U) ||
      (textLength > APP_BD2_TEXT_MAX_LEN) ||
      ((textLength * 2U + 1U) > hexBufferSize))
  {
    return 0U;
  }

  for (i = 0U; i < textLength; i++)
  {
    written = snprintf(&hexBuffer[i * 2U],
                       hexBufferSize - i * 2U,
                       "%02X",
                       (unsigned char)text[i]);
    if (written != 2)
    {
      return 0U;
    }
  }

  hexBuffer[textLength * 2U] = '\0';
  return 1U;
}

static uint8_t App_CalcXorChecksum(const char *text)
{
  uint8_t checksum = 0U;

  if (text == NULL)
  {
    return 0U;
  }

  while (*text != '\0')
  {
    checksum ^= (uint8_t)(*text);
    text++;
  }

  return checksum;
}

uint8_t App_IsValidNmeaChecksum(const char *sentence)
{
  const char *cursor;
  const char *asterisk;
  uint8_t checksum = 0U;
  int8_t high;
  int8_t low;

  if ((sentence == NULL) || (sentence[0] != '$'))
  {
    return 0U;
  }

  asterisk = strchr(sentence, '*');
  if ((asterisk == NULL) || (asterisk[1] == '\0') || (asterisk[2] == '\0'))
  {
    return 0U;
  }

  for (cursor = sentence + 1; cursor < asterisk; cursor++)
  {
    checksum ^= (uint8_t)(*cursor);
  }

  high = App_HexNibble(asterisk[1]);
  low = App_HexNibble(asterisk[2]);
  if ((high < 0) || (low < 0))
  {
    return 0U;
  }

  return (checksum == (uint8_t)(((uint8_t)high << 4) | (uint8_t)low)) ? 1U : 0U;
}

int8_t App_HexNibble(char value)
{
  if ((value >= '0') && (value <= '9'))
  {
    return (int8_t)(value - '0');
  }

  if ((value >= 'A') && (value <= 'F'))
  {
    return (int8_t)(value - 'A' + 10);
  }

  if ((value >= 'a') && (value <= 'f'))
  {
    return (int8_t)(value - 'a' + 10);
  }

  return -1;
}
