/*
 * test_bd2_frame.c
 * bd2_frame 协议组帧/校验单元测试（纯函数，无硬件依赖）。
 * 编译：
 *   gcc -std=c99 -Wall -Wextra -I Protocol/Inc \
 *       Tests/test_bd2_frame.c Protocol/Src/bd2_frame.c -o test_bd2_frame
 *
 * 设计：除被测函数外，另写一套最朴素的"参考实现"（hex 编码 + XOR），
 * 与被测输出逐字节比对；再配 round-trip（组帧结果须通过校验）和硬编码
 * 边界值，三层独立交叉验证，降低"被测代码与测试同源同错"的漏检概率。
 */
#include "bd2_frame.h"

#include <assert.h>
#include <ctype.h>
#include <stdio.h>
#include <string.h>
#include <stdint.h>

/* ==========================================================
 * 独立参考实现（刻意用最朴素写法，不照搬被测实现细节）
 * ========================================================== */
static void Ref_EncodeHex(const char *text, char *out)
{
  size_t n = strlen(text);
  size_t i;
  for (i = 0; i < n; i++)
  {
    sprintf(out + i * 2U, "%02X", (unsigned char)text[i]);
  }
  out[n * 2U] = '\0';
}

static uint8_t Ref_XorChecksum(const char *s)
{
  uint8_t cs = 0U;
  while (*s != '\0')
  {
    cs ^= (uint8_t)((unsigned char)*s);
    s++;
  }
  return cs;
}

/* 构造与 App_BuildBd2ShortMessage 同格式的预期完整帧，用于逐字节比对 */
static void Build_Expected(const char *card, const char *text, char *out, size_t outSize)
{
  char hex[APP_BD2_HEX_MAX_LEN + 1U];
  char body[APP_BD2_FRAME_MAX_LEN];
  Ref_EncodeHex(text, hex);
  snprintf(body, sizeof(body), "CCTXA,%s,1,1,%s", card, hex);
  snprintf(out, outSize, "$%s*%02X\r\n", body, Ref_XorChecksum(body));
}

/* ==========================================================
 * 组帧：App_BuildBd2ShortMessage
 * ========================================================== */

/* 测试 1：正常组帧（单字节文本）—— 结构 / hex / 校验和 / 长度全验证 */
static void test_build_normal_single_byte(void)
{
  uint8_t frame[APP_BD2_FRAME_MAX_LEN];
  uint16_t len = 0U;
  char expected[APP_BD2_FRAME_MAX_LEN];

  assert(App_BuildBd2ShortMessage("1234567", "A", frame, &len) == 1U);

  Build_Expected("1234567", "A", expected, sizeof(expected));
  assert(strcmp((const char *)frame, expected) == 0);

  /* round-trip：组帧结果必须能通过自身校验 */
  assert(App_IsValidNmeaChecksum((const char *)frame) == 1U);
  assert(len == (uint16_t)strlen((const char *)frame));
}

/* 测试 2：多字节文本 */
static void test_build_multibyte_text(void)
{
  uint8_t frame[APP_BD2_FRAME_MAX_LEN];
  uint16_t len = 0U;
  char expected[APP_BD2_FRAME_MAX_LEN];

  assert(App_BuildBd2ShortMessage("0362746", "SOS", frame, &len) == 1U);

  Build_Expected("0362746", "SOS", expected, sizeof(expected));
  assert(strcmp((const char *)frame, expected) == 0);
  assert(App_IsValidNmeaChecksum((const char *)frame) == 1U);
}

/* 测试 3：高 ASCII（>127）—— 验证 hex 编码无符号扩展
 * 0xFF 应输出 "FF" 而非 "FFFFFFFF"（漏写 (unsigned char) 转换的典型 bug） */
static void test_build_high_ascii_no_sign_extension(void)
{
  uint8_t frame[APP_BD2_FRAME_MAX_LEN];
  uint16_t len = 0U;

  assert(App_BuildBd2ShortMessage("1234567", "\xff\xfe", frame, &len) == 1U);

  assert(strstr((const char *)frame, ",FFFE*") != NULL);
  assert(strstr((const char *)frame, "FFFFFFFF") == NULL);
  assert(App_IsValidNmeaChecksum((const char *)frame) == 1U);
}

/* 测试 4：78 字节（APP_BD2_TEXT_MAX_LEN）最大文本成功 */
static void test_build_max_length_text(void)
{
  uint8_t frame[APP_BD2_FRAME_MAX_LEN];
  uint16_t len = 0U;
  char text[APP_BD2_TEXT_MAX_LEN + 1U];

  memset(text, 'x', APP_BD2_TEXT_MAX_LEN);
  text[APP_BD2_TEXT_MAX_LEN] = '\0';

  assert(App_BuildBd2ShortMessage("1234567", text, frame, &len) == 1U);
  assert(App_IsValidNmeaChecksum((const char *)frame) == 1U);
}

/* 测试 5：79 字节超长文本拒绝，且 frameLength 保持不变 */
static void test_build_overlong_text_rejected(void)
{
  uint8_t frame[APP_BD2_FRAME_MAX_LEN];
  uint16_t len = 999U;
  char text[APP_BD2_TEXT_MAX_LEN + 2U];

  memset(text, 'x', APP_BD2_TEXT_MAX_LEN + 1U);
  text[APP_BD2_TEXT_MAX_LEN + 1U] = '\0';

  assert(App_BuildBd2ShortMessage("1234567", text, frame, &len) == 0U);
  assert(len == 999U);  /* 失败路径不写 frameLength */
}

/* 测试 6：空文本拒绝 */
static void test_build_empty_text_rejected(void)
{
  uint8_t frame[APP_BD2_FRAME_MAX_LEN];
  uint16_t len = 0U;
  assert(App_BuildBd2ShortMessage("1234567", "", frame, &len) == 0U);
}

/* 测试 7：NULL 参数防御（四个参数逐一为 NULL） */
static void test_build_null_params_rejected(void)
{
  uint8_t frame[APP_BD2_FRAME_MAX_LEN];
  uint16_t len = 0U;
  assert(App_BuildBd2ShortMessage(NULL, "A", frame, &len) == 0U);
  assert(App_BuildBd2ShortMessage("1234567", NULL, frame, &len) == 0U);
  assert(App_BuildBd2ShortMessage("1234567", "A", NULL, &len) == 0U);
  assert(App_BuildBd2ShortMessage("1234567", "A", frame, NULL) == 0U);
}

/* ==========================================================
 * 校验：App_IsValidNmeaChecksum
 * ========================================================== */

/* 测试 8：正确校验和通过 */
static void test_checksum_valid(void)
{
  char buf[APP_BD2_FRAME_MAX_LEN];
  Build_Expected("1234567", "Hello", buf, sizeof(buf));
  assert(App_IsValidNmeaChecksum(buf) == 1U);
}

/* 测试 9：篡改一字节后校验失败 */
static void test_checksum_wrong(void)
{
  char buf[APP_BD2_FRAME_MAX_LEN];
  char *star = NULL;
  Build_Expected("1234567", "Hello", buf, sizeof(buf));
  star = strchr(buf, '*');
  assert(star != NULL);
  /* 翻转 * 前一字节的最低位，内容必变而校验和字段不变 → 不匹配 */
  *(star - 1) = (char)((*(star - 1)) ^ 0x01);
  assert(App_IsValidNmeaChecksum(buf) == 0U);
}

/* 测试 10：无 '$' 前缀拒绝 */
static void test_checksum_no_dollar_prefix(void)
{
  char buf[APP_BD2_FRAME_MAX_LEN];
  Build_Expected("1234567", "A", buf, sizeof(buf));
  buf[0] = 'X';
  assert(App_IsValidNmeaChecksum(buf) == 0U);
}

/* 测试 11：无 '*' 拒绝 */
static void test_checksum_no_asterisk(void)
{
  assert(App_IsValidNmeaChecksum("CCTXA,1,1,1") == 0U);
}

/* 测试 12：'*' 后不足两个字符拒绝 */
static void test_checksum_short_after_asterisk(void)
{
  assert(App_IsValidNmeaChecksum("$A*") == 0U);   /* 0 个 hex 字符 */
  assert(App_IsValidNmeaChecksum("$A*B") == 0U);  /* 仅 1 个 hex 字符 */
}

/* 测试 13：'*' 后非法 hex 字符拒绝 */
static void test_checksum_invalid_hex_rejected(void)
{
  assert(App_IsValidNmeaChecksum("$A*GG") == 0U);
  assert(App_IsValidNmeaChecksum("$A*1G") == 0U);
}

/* 测试 14：小写 hex 校验应被接受（与 App_HexNibble 支持 a-f 对应） */
static void test_checksum_lowercase_hex_accepted(void)
{
  char buf[APP_BD2_FRAME_MAX_LEN];
  char *star = NULL;
  Build_Expected("1234567", "A", buf, sizeof(buf));
  star = strchr(buf, '*');
  star[1] = (char)tolower((unsigned char)star[1]);
  star[2] = (char)tolower((unsigned char)star[2]);
  assert(App_IsValidNmeaChecksum(buf) == 1U);
}

/* 测试 15：空内容校验和边界 —— '$' 与 '*' 之间无字节，XOR=0，*00 通过 */
static void test_checksum_empty_body_zero(void)
{
  assert(App_IsValidNmeaChecksum("$*00") == 1U);
  assert(App_IsValidNmeaChecksum("$*01") == 0U);
}

/* ==========================================================
 * HexNibble：App_HexNibble
 * ========================================================== */

static void test_hexnibble_digits(void)
{
  int i;
  for (i = 0; i <= 9; i++)
  {
    assert(App_HexNibble((char)('0' + i)) == (int8_t)i);
  }
}

static void test_hexnibble_uppercase(void)
{
  int i;
  for (i = 0; i <= 5; i++)
  {
    assert(App_HexNibble((char)('A' + i)) == (int8_t)(10 + i));
  }
}

static void test_hexnibble_lowercase(void)
{
  int i;
  for (i = 0; i <= 5; i++)
  {
    assert(App_HexNibble((char)('a' + i)) == (int8_t)(10 + i));
  }
}

static void test_hexnibble_invalid_chars(void)
{
  assert(App_HexNibble('G') < 0);
  assert(App_HexNibble(' ') < 0);
  assert(App_HexNibble('\0') < 0);
  assert(App_HexNibble('@') < 0);
  assert(App_HexNibble(':') < 0);  /* '9' 的下一个字符 */
}

int main(void)
{
  test_build_normal_single_byte();          puts("[PASS] build_normal_single_byte");
  test_build_multibyte_text();              puts("[PASS] build_multibyte_text");
  test_build_high_ascii_no_sign_extension(); puts("[PASS] build_high_ascii_no_sign_extension");
  test_build_max_length_text();             puts("[PASS] build_max_length_text");
  test_build_overlong_text_rejected();      puts("[PASS] build_overlong_text_rejected");
  test_build_empty_text_rejected();         puts("[PASS] build_empty_text_rejected");
  test_build_null_params_rejected();        puts("[PASS] build_null_params_rejected");
  test_checksum_valid();                    puts("[PASS] checksum_valid");
  test_checksum_wrong();                    puts("[PASS] checksum_wrong");
  test_checksum_no_dollar_prefix();         puts("[PASS] checksum_no_dollar_prefix");
  test_checksum_no_asterisk();              puts("[PASS] checksum_no_asterisk");
  test_checksum_short_after_asterisk();     puts("[PASS] checksum_short_after_asterisk");
  test_checksum_invalid_hex_rejected();     puts("[PASS] checksum_invalid_hex_rejected");
  test_checksum_lowercase_hex_accepted();   puts("[PASS] checksum_lowercase_hex_accepted");
  test_checksum_empty_body_zero();          puts("[PASS] checksum_empty_body_zero");
  test_hexnibble_digits();                  puts("[PASS] hexnibble_digits");
  test_hexnibble_uppercase();               puts("[PASS] hexnibble_uppercase");
  test_hexnibble_lowercase();               puts("[PASS] hexnibble_lowercase");
  test_hexnibble_invalid_chars();           puts("[PASS] hexnibble_invalid_chars");

  puts("\n=== all 19 bd2_frame tests passed ===");
  return 0;
}
