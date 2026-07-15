#ifndef BD2_TX_H
#define BD2_TX_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/*
 * 单槽 BD2 CCTXA 事务追踪。
 * 同一时刻只允许一笔 CCTXA 等待终端应答，其 BDFKI 回包归属于该事务。
 *   NONE  = 空闲
 *   OTHER = 蓝牙原始命令 / 循环发送 / 定位上报
 *   SAFE  = 报平安按键
 *   SOS   = 求救按键
 */
typedef enum
{
  APP_BD2_TX_NONE = 0,
  APP_BD2_TX_OTHER,
  APP_BD2_TX_SAFE,
  APP_BD2_TX_SOS
} app_bd2_tx_kind_t;

/* 申请开始一笔事务。成功（原为空闲）返回 1；已有事务在进行返回 0。 */
uint8_t App_BeginBd2Tx(app_bd2_tx_kind_t kind);

/* 结束当前事务并返回其类型（原子）。若无事务在进行返回 APP_BD2_TX_NONE。 */
app_bd2_tx_kind_t App_FinishBd2Tx(void);

/* 只读查询当前事务类型（原子读）。不改变状态。 */
app_bd2_tx_kind_t App_CurrentBd2TxKind(void);

/* 轮询超时：当前事务超过 ACK 超时仍未结束时，结束它并通知 LED 失败。
 * check+finish 合并在同一临界区，避免 TOCTOU 误杀新事务。由 defaultTask 周期调用。 */
void App_ExpireBd2Tx(void);

#ifdef __cplusplus
}
#endif

#endif /* BD2_TX_H */
