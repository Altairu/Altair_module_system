#ifndef MDD_H
#define MDD_H

#include "main.h"

/* MDD CAN プロトコルバージョン (v2: 29bit 拡張ID + float) */
#define MDD_PROTOCOL_VERSION 2U

/* MDD1 / MDD2 / MDD3 / MDD4 のように複数台で使う場合は下の MDD_NODE_ID の1行だけ変更する。
 * ここを変えるだけで全送受信 CAN ID とハードウェア受信フィルタが自動で切り替わる。
 * 使える範囲は 1U〜254U (0xFF はブロードキャスト予約)。
 *
 * 例:
 *   MDD1: #define MDD_NODE_ID 1U   -> 0x1E01xxxx
 *   MDD2: #define MDD_NODE_ID 2U   -> 0x1E02xxxx
 *   MDD3: #define MDD_NODE_ID 3U   -> 0x1E03xxxx
 *   MDD4: #define MDD_NODE_ID 4U   -> 0x1E04xxxx
 */
#ifndef MDD_NODE_ID
#define MDD_NODE_ID 1U
#endif

void MDD_Init(void);
void MDD_Update(void);

#endif /* MDD_H */