#ifndef MDD_H
#define MDD_H

#include "main.h"

/* MDD CAN プロトコルバージョン (v2: 29bit 拡張ID + float) */
#define MDD_PROTOCOL_VERSION 2U

/* モジュール Node ID (1..254 / 変更すると全送受信IDとフィルタが切り替わる) */
#ifndef MDD_NODE_ID
#define MDD_NODE_ID 1U
#endif

void MDD_Init(void);
void MDD_Update(void);

#endif /* MDD_H */