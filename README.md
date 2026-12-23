# Altair Module System

CAN バスで統一された、ロボット向けアクチュエータ制御モジュール群です。  
ROS2 PC から USB-to-CAN アダプタを介し、**モータ（MDD）・サーボ（Servo）・電磁弁（Solenoid Valve）** の 3 種類のモジュールを制御します。

すべてのモジュールは **STM32F446** をコントローラとし、**CAN1 (1 Mbps)** で通信を行います。

## 目次

- [Altair Module System](#altair-module-system)
  - [目次](#目次)
  - [システム全体像](#システム全体像)
  - [CAN ID マップ](#can-id-マップ)
  - [MDD (モータドライバードライバ)](#mdd-モータドライバードライバ)
    - [概要](#概要)
    - [ピン割り当て](#ピン割り当て)
    - [メインループ処理フロー](#メインループ処理フロー)
    - [CAN 通信仕様 (すべて CAN1, 1 Mbps)](#can-通信仕様-すべて-can1-1-mbps)
      - [A. パラメータ設定 (PC → MDD)](#a-パラメータ設定-pc--mdd)
      - [B. 目標値指令 (PC → MDD)](#b-目標値指令-pc--mdd)
      - [C. ステータス返信 (MDD → PC)](#c-ステータス返信-mdd--pc)
    - [エラーコード](#エラーコード)
      - [D. エンコーダデータ送信 (MDD → PC)](#d-エンコーダデータ送信-mdd--pc)
  - [Servo (サーボモータ)](#servo-サーボモータ)
    - [概要](#概要-1)
    - [サーボ出力ピン](#サーボ出力ピン)
    - [PWM 制御仕様](#pwm-制御仕様)
    - [CAN 受信仕様 (PC → MCU)](#can-受信仕様-pc--mcu)
    - [通信時の動作](#通信時の動作)
  - [Solenoid Valve (電磁弁)](#solenoid-valve-電磁弁)
    - [概要](#概要-2)
    - [出力ピン割り当て](#出力ピン割り当て)
    - [CAN 受信仕様 (PC → MCU)](#can-受信仕様-pc--mcu-1)
    - [通信時の動作](#通信時の動作-1)
  - [GUIツール一覧](#guiツール一覧)
    - [1. モジュール個別 GUI (Python)](#1-モジュール個別-gui-python)
      - [依存環境の準備](#依存環境の準備)
      - [使い方](#使い方)
    - [2. 統合 GUI (Altair Unified GUI — Python)](#2-統合-gui-altair-unified-gui--python)
      - [特徴](#特徴)
      - [使い方](#使い方-1)
    - [3. Altair_module_system_control (Windows アプリ)](#3-altair_module_system_control-windows-アプリ)
      - [ダウンロードと導入](#ダウンロードと導入)
      - [対応環境](#対応環境)
      - [主な機能](#主な機能)
      - [使い方](#使い方-2)
  - [ライセンス](#ライセンス)

---

## システム全体像

```
┌──────────────┐    USB-to-CAN     CAN Bus (1 Mbps)
│  ROS2 PC     │◄──────────────►═══════════════════════════
│  (GUI/制御)  │                   ║         ║          ║
└──────────────┘                   ▼         ▼          ▼
                              ┌────────┐ ┌───────┐ ┌──────────┐
                              │  MDD   │ │ Servo │ │ Solenoid │
                              │ 4ch DC │ │ 6ch   │ │  12ch    │
                              │ Motor  │ │ PWM   │ │  Valve   │
                              └────────┘ └───────┘ └──────────┘
```

---

## CAN ID マップ

MDD は **プロトコル v2 (29bit 拡張 ID / IEEE 754 float / DLC=8 固定)** を採用しています。
Servo と Solenoid Valve は従来の 11bit 標準 ID です。

| CAN ID | 種別 | 方向 | モジュール | 内容 |
|---|---|---|---|---|
| `0x100` | 標準 11bit | PC → MCU | Servo | 6ch 角度指令 (6B) |
| `0x1E<NN>0100`–`0103` | 拡張 29bit | PC → MCU | MDD | Motor1-4 PID ゲイン P/I (`float` × 2, 8B) |
| `0x1E<NN>0200`–`0203` | 拡張 29bit | PC → MCU | MDD | Motor1-4 PID ゲイン D (`float`) / 方向 (`int8`) / 最大 PWM (`uint8`) (8B) |
| `0x1E<NN>0300` | 拡張 29bit | PC → MCU | MDD | 4ch 制御モード (`0`=PWM, `1`=速度, `2`=角度) + enable (8B) |
| `0x1E<NN>0400` | 拡張 29bit | PC → MCU | MDD | 制御コマンド (エンコーダリセット / PIDリセット / 同時リセット / 緊急停止, 8B) |
| `0x1E<NN>1000`–`1001` | 拡張 29bit | PC → MCU | MDD | 目標値指令 M1/M2, M3/M4 (`float` × 2, 各 8B) |
| `0x1E<NN>2000` | 拡張 29bit | MCU → PC | MDD | ステータス返信 (Limit SW1-4, エラー, 状態, 現在モードパック, 8B) |
| `0x1E<NN>2100`–`2101` | 拡張 29bit | MCU → PC | MDD | エンコーダ角度 M1/M2, M3/M4 (`float [deg]` × 2, 各 8B) |
| `0x1E<NN>2200`–`2201` | 拡張 29bit | MCU → PC | MDD | エンコーダ回転速度 M1/M2, M3/M4 (`float [rps]` × 2, 各 8B) |
| `0x300` | 標準 11bit | PC → MCU | Solenoid Valve | 12ch 電磁弁 ON/OFF (2B) |

> `<NN>` は MDD の Node ID (`0x01`–`0xFE` / `0xFF` はブロードキャスト予約)。MDD1 は `0x01` (`0x1E01xxxx`)、MDD2 は `0x02` (`0x1E02xxxx`) です。

---

## MDD (モータドライバードライバ)

回路名: **Altair_MDD_V3**

CAN1 で ROS2 からパラメータ/目標値を受信し、STM32F446 でエンコーダフィードバック付き PID 制御を実行するモータドライバモジュールです。

### 概要

| 項目 | 内容 |
|---|---|
| MCUプロジェクト | `MDD/` |
| 対象MCU | STM32F446 |
| モータ出力数 | 4ch |
| 制御モード | パラメータ設定モード / 制御実行モード |
| 使用CAN | CAN1 のみ |
| 状態LED | PA5 |

### ピン割り当て

| 区分 | 信号 | ピン / タイマ |
|---|---|---|
| LED | STATUS LED | PA5 |
| Encoder | Encoder1 | PA0 / PA1 (TIM5) |
| Encoder | Encoder2 | PB6 / PB7 (TIM4) |
| Encoder | Encoder3 | PC6 / PC7 (TIM3) |
| Encoder | Encoder4 | PB3 / PA15 (TIM2) |
| Motor | Motor1 | PB14 (TIM12 CH1), PB15 (TIM12 CH2) |
| Motor | Motor2 | PA8 (TIM1 CH1), PA9 (TIM1 CH2) |
| Motor | Motor3 | PA6 (TIM13 CH1), PA7 (TIM14 CH1) |
| Motor | Motor4 | PB8 (TIM10 CH1), PB9 (TIM11 CH1) |
| Limit SW | SW1–SW4 | PC0, PC1, PC2, PC3 |
| Serial | USART2 | TX=PA2, RX=PA3 |
| Serial | USART3 | TX=PB10, RX=PC5 |
| CAN | CAN1 | TX=PA12, RX=PA11 |
| CAN | CAN2 | TX=PB13, RX=PB12 (本仕様では未使用) |

### メインループ処理フロー

1. **初期化** — HAL/CubeMX 初期化後、Altair_library_for_CubeIDE を用いて MotorDriver/Encoder/CAN1 を初期化し、32bit マスクフィルタで自局 (`0x1E<NN>0000`) とブロードキャスト (`0x1EFF0000`) のみを受信するよう設定して待機モード (`MDD_MODE_PARAM_SET`) で起動。
2. **待機モード** — CAN 拡張 ID `MSG=0x01` (P/I) / `MSG=0x02` (D/方向/最大PWM) の計 8 フレーム (4 モータ分) をすべて受信したうえで、`MSG=0x03` で `enable=1` を受信すると `MDD_MODE_CONTROL` へ移行。
3. **制御実行モード** — 1ms 周期 (1000Hz) で制御モード (`0`=PWM, `1`=速度[rps], `2`=角度[deg]) に応じて出力を更新し、最大 PWM 制限でクランプしてモータへ反映。運転中も `MSG=0x01`〜`0x04` を常時受け付け、PID ゲイン・方向・最大 PWM・制御モードの動的変更およびエンコーダ/PID リセットに対応。
4. **フェイルセーフ** — `ERR_CAN_RX_TIMEOUT` (1000ms 無受信) が発生した場合、エラーフラグを立てると同時に全軸の出力を PWM 0・目標値 0・PID リセットへ落とす。
5. **フィードバック返信** — 2ms 間隔のラウンドロビンで、エンコーダ角度 2 フレーム (`MSG=0x21`)、回転速度 2 フレーム (`MSG=0x22`)、ステータス 1 フレーム (`MSG=0x20`) を常時送信 (約 10〜15ms 周期)。
6. **LED 制御** — 制御実行モード時に ON、待機モード時に OFF。

### CAN 通信仕様 (MDD v2: 29bit 拡張 ID, 1 Mbps, DLC=8 固定, リトルエンディアン)

ID 算出式: `(0x1E << 24) | (node_id << 16) | (msg_type << 8) | sub_id`

#### A. PID パラメータおよび出力設定 (PC → MDD)

* `MSG = 0x01`, `SUB = 0..3` (M1〜M4 P/I): `Byte0-3` = `kp (float)`, `Byte4-7` = `ki (float)`
* `MSG = 0x02`, `SUB = 0..3` (M1〜M4 D/出力設定): `Byte0-3` = `kd (float)`, `Byte4` = `dir (int8: +1 / -1)`, `Byte5` = `max_pwm (uint8: 0..99)`, `Byte6-7` = 予約 (`0`)

#### B. 制御モード設定 / 運転状態 (PC → MDD)

* `MSG = 0x03`, `SUB = 0x00`: `Byte0-3` = M1〜M4 モード (`0`=PWM, `1`=速度[rps], `2`=角度[deg]), `Byte4` = `enable` (`1`=制御開始・維持, `0`=待機停止), `Byte5-7` = 予約 (`0`)

#### C. 制御コマンド (PC → MDD)

* `MSG = 0x04`, `SUB = 0x00`: `Byte0` = コマンド種別 (`0x01`=エンコーダリセット, `0x02`=PIDリセット, `0x03`=同時リセット, `0x04`=緊急停止・待機復帰), `Byte1` = チャンネルマスク (`bit0..3`), `Byte2-5` = プリセット角度 [deg] (`float`), `Byte6-7` = 予約 (`0`)

#### D. 目標値指令 (PC → MDD)

* `MSG = 0x10`, `SUB = 0x00`: `Byte0-3` = M1 目標 (`float`), `Byte4-7` = M2 目標 (`float`)
* `MSG = 0x10`, `SUB = 0x01`: `Byte0-3` = M3 目標 (`float`), `Byte4-7` = M4 目標 (`float`)

#### E. ステータスおよびエンコーダデータ返信 (MDD → PC)

* `MSG = 0x20`, `SUB = 0x00`: `Byte0-3` = Limit SW1〜SW4, `Byte4` = エラーコード, `Byte5` = システム状態 (`0`=待機, `1`=制御実行), `Byte6` = 現在制御モードパック (`M1<<0 | M2<<2 | M3<<4 | M4<<6`), `Byte7` = 予約 (`0`)
* `MSG = 0x21`, `SUB = 0x00 / 0x01`: エンコーダ角度 M1/M2, M3/M4 (`float [deg]` × 2)
* `MSG = 0x22`, `SUB = 0x00 / 0x01`: エンコーダ速度 M1/M2, M3/M4 (`float [rps]` × 2)

### エラーコード

| 値 | 名称 | 内容 |
|---|---|---|
| `0x00` | NORMAL | 正常 |
| `0x01` | INIT_TIMEOUT | 初期化タイムアウト |
| `0x02` | CAN_RX_TIMEOUT | 1000ms 以上 CAN 受信なし (全軸 PWM 0 フェイルセーフ発動) |
| `0x04` | CAN_TX_FAIL | フィードバック送信失敗 |

> エラーコードはビットフラグで、同時に複数立つ場合があります。

---

## Servo (サーボモータ)

回路名: **ALTAIR_SERVO_MODULE_V6**

ROS2 PC から USB-to-CAN を介して目標角度を送信し、STM32 が 6ch のサーボ PWM を生成するモジュールです。

### 概要

| 項目 | 内容 |
|---|---|
| MCUプロジェクト | `Servo/` |
| 対象MCU | STM32F446 |
| サーボ出力数 | 6ch |
| 使用CAN | CAN1 (受信) |
| 搭載CANポート | 2 系統 |
| 状態LED | PA5 |

### サーボ出力ピン

PIN 設定  
![PIN設定](images/image.png)

| サーボ | ピン | タイマ |
|---|---|---|
| Servo1 | PA6 | TIM3 CH1 |
| Servo2 | PA7 | TIM3 CH2 |
| Servo3 | PA8 | TIM1 CH1 |
| Servo4 | PA9 | TIM1 CH2 |
| Servo5 | PB8 | TIM2 CH1 |
| Servo6 | PB9 | TIM2 CH2 |

### PWM 制御仕様

| 項目 | 値 |
|---|---|
| 制御周期 | 20ms (50Hz) |
| パルス幅範囲 | 0.5ms ～ 2.5ms |
| 角度入力範囲 | 0 ～ 180 度 |
| 角度-パルス幅変換 | `pulse_us = 500 + (2000 × angle_deg / 180)` |

### CAN 受信仕様 (PC → MCU)

| 項目 | 値 |
|---|---|
| 使用CAN | CAN1 |
| CAN ID | `0x100` (標準ID) |
| DLC | 6 |

Payload (6B): Byte0–Byte5 = Servo1–Servo6 角度 [0..180]

注記:
- Byte 値が 180 を超える場合は MCU 側で 180 にクリップ
- 受信ノイズ対策として各軸にデッドバンド 2deg を適用
- 同一候補値が 3 回連続したときのみ目標値へ反映

### 通信時の動作

| 条件 | 動作 |
|---|---|
| CAN フレーム受信時 | LED(PA5) を ON |
| 200ms 以上無受信時 | LED(PA5) を OFF |
| 通信途絶時 | 最後の反映済み目標角度を保持して出力継続 |
| 起動直後 | 全軸 90deg で PWM 開始 |

---

## Solenoid Valve (電磁弁)

回路名: **ALTAIR_SOLENOID_VALVE_MODULE**

ROS2 PC から USB-to-CAN を介して ON/OFF 指令を送信し、STM32 が最大 12 個の電磁弁（ソレノイドバルブ）を駆動するモジュールです。

### 概要

![ソレノイドバルブモジュール](images/sole.png)

| 項目 | 内容 |
|---|---|
| MCUプロジェクト | `solenoid_valve/` |
| 対象MCU | STM32F446 |
| 出力数 | 12ch (GPIO) |
| 使用CAN | CAN1 (受信) |
| CAN ID | `0x300` (標準ID) |
| 状態LED | PA5 |

### 出力ピン割り当て

| 電磁弁 | ピン |
|---|---|
| Valve 1 | PA0 |
| Valve 2 | PA1 |
| Valve 3 | PA6 |
| Valve 4 | PA7 |
| Valve 5 | PA8 |
| Valve 6 | PA9 |
| Valve 7 | PA15 |
| Valve 8 | PB3 |
| Valve 9 | PB6 |
| Valve 10 | PB7 |
| Valve 11 | PB8 |
| Valve 12 | PB9 |

### CAN 受信仕様 (PC → MCU)

| 項目 | 値 |
|---|---|
| 使用CAN | CAN1 |
| CAN ID | `0x300` (標準ID) |
| DLC | 2 以上 |

Payload (2B): 12 個の電磁弁の ON/OFF をビットで割り当て

- **Byte0** (Valve 1–8):
  - bit0: Valve 1 (PA0) ～ bit7: Valve 8 (PB3)
- **Byte1** (Valve 9–12):
  - bit0: Valve 9 (PB6) ～ bit3: Valve 12 (PB9)
  - bit4-7: 未使用

### 通信時の動作

| 条件 | 動作 |
|---|---|
| `0x300` 受信時 | ビット状態に従い GPIO 出力を設定、LED ON |
| 200ms 以上無受信時 | LED OFF（ピン出力状態は保持） |

---

## GUIツール一覧

Altair Module System では、用途に応じて **3 種類** の制御ツールを用意しています。

| ツール | 環境 | 対応モジュール | 特徴 |
|---|---|---|---|
| モジュール個別 GUI | Python (Ubuntu/Windows) | 各 1 種類 | シンプル。単一モジュールのテストに最適 |
| 統合 GUI (Unified/Advanced) | Python (Ubuntu/Windows) | MDD + Servo + Solenoid | タブ切替で全モジュール一括操作 |
| Altair_module_system_control | Windows 11 ネイティブアプリ (Rust + Tauri v2) | MDD v2 / Servo / Solenoid / RoboMaster / RobStride | Ethernet-CAN / USB-to-CAN 両対応、Blockly 自動化、ゲームコントローラー、自動アップデート対応 |

### 1. モジュール個別 GUI (Python)

各モジュールのディレクトリに、UbuntuとWindows用のGUIスクリプトが用意されています。単一モジュールの動作テストに最適です。

| モジュール | Ubuntu | Windows | ディレクトリ |
|---|---|---|---|
| MDD | `mdd_gui_ubuntu.py` | `mdd_gui_win.py` | `MDD/` |
| Servo | `servo_gui_ubuntu.py` | `servo_gui_win.py` | `Servo/` |
| Solenoid Valve | `solenoid_valve_gui_ubuntu.py` | `solenoid_valve_gui_win.py` | `solenoid_valve/` |

#### 依存環境の準備

**Ubuntu:**
```bash
sudo apt install python3-tk
pip install python-can
```

**Windows:**
```powershell
pip install python-can pyserial
```
> 使用する CAN インターフェースに応じたドライバ（PCAN ドライバ等）をあらかじめインストールしてください。  
> slcan（COM ポート経由の CAN アダプタ）を使用する場合は `pyserial` が必須です。

#### 使い方

```bash
# Ubuntu の例 (MDD)
cd MDD
python3 mdd_gui_ubuntu.py

# Windows の例 (Solenoid Valve)
cd solenoid_valve
python solenoid_valve_gui_win.py
```

1. **接続**: CAN インターフェース・チャネル・ビットレートを指定して接続
2. **操作**: 各モジュール固有の制御 UI で操作
   - **MDD**: PID パラメータ設定 → 制御実行モード → スライダーで目標値送信
   - **Servo**: スライダーで 0–180 度の角度を設定、単発/周期送信
   - **Solenoid Valve**: チェックボックスで 12ch の ON/OFF を設定、単発/周期送信

---

### 2. 統合 GUI (Altair Unified GUI — Python)

MDD・Servo・Solenoid Valve の 3 モジュールを **1 つの画面でタブ切り替え** して操作できる統合ツールです。1 回の CAN 接続操作で、すべてのモジュールの送信テストを一括して行えます。

| スクリプト | 対応OS | デフォルト設定 |
|---|---|---|
| `Altair_module_system_Ubuntu.py` | Ubuntu | socketcan / can0 |
| `Altair_module_system_win.py` | Windows | slcan / COM3 |
| `Altair_module_system_advanced_Ubuntu.py` | Ubuntu (拡張版) | socketcan / can0 |

#### 特徴

- **タブ切り替え**: MDD / Servo / Solenoid Valve の各画面をシームレスに切り替え
- **独立周期送信**: MDD・Servo は 10ms 周期、Solenoid Valve は 100ms 周期（それぞれ独立して ON/OFF 可能）
- **共有ログ**: 全モジュールの送受信ログを画面下部で一元管理
- **拡張版 (Advanced)**: 動的モジュール追加、可変 CAN ID、マクロ・トリガー制御に対応

#### 使い方

**Ubuntu:**
```bash
pip install python-can
python3 Altair_module_system_Ubuntu.py
```

**Windows:**
```powershell
pip install python-can pyserial
python Altair_module_system_win.py
```

接続後、Interface / Channel / Bitrate を指定して「接続」ボタンを押してください。

---

### 3. Altair_module_system_control (Windows アプリ)

> 別リポジトリ: [Altair_module_system_control](https://github.com/Altairu/Altair_module_system_control)

Rust と Tauri v2 で作成された Windows 11 向けの軽量ネイティブ統合制御アプリです。Windows 標準の WebView2 上で動作する単一の実行ファイル `altair_module_system_control.exe` として提供され、Node.js や npm、ROS 2 環境は不要です。

#### ダウンロードと導入

[GitHub Releases](https://github.com/Altairu/Altair_module_system_control/releases) の最新リリースから `altair_module_system_control_setup.exe` をダウンロードして実行します。管理者権限は不要です。アプリ起動時に新バージョンを自動確認し、画面左下のボタンからワンクリックで自己更新できます。

#### 対応環境

| 項目 | 要件 |
|---|---|
| OS | Windows 11 (WebView2 標準搭載) |
| CAN インターフェース | Ethernet-CAN 変換基板 (TCP 192.168.2.123:5000 / 推奨) または USB-to-CAN (slcan) |
| モバイル版 | Android 8.0 以上向けのネイティブアプリ (Beta) を同リポジトリに収録 |

#### 主な機能

| 機能 | 説明 |
|---|---|
| ダッシュボード | MDD v2 / Servo / Solenoid / RoboMaster / RobStride のモジュールカードを動的に追加しリアルタイム制御 |
| MDD v2 クイック操作 | Node ID 指定、PWM / 速度 / 角度 モード切替、最大 PWM 設定、運転中の PID / モード即時反映、チャンネル別および全軸のエンコーダ / PID リセット、待機停止 (E-Stop) |
| Automation (Blockly) | Google Blockly によるビジュアルプログラミングから Python コードを生成して実行 (MDD リセット / モード変更 / PID 変更ブロック対応) |
| Game Controller | PS3 / PS5 コントローラーを含むゲームパッド入力で各モジュールを操作 |
| プロファイル管理 | モジュール構成を JSON プロファイルとして保存・切替・インポート・エクスポート |
| システムログ | 送受信 CAN フレームや動作ログをリアルタイム表示 |

#### 使い方

1. インストールした `Altair_module_system_control` を起動する
2. 画面左上の `CAN Connection` で `Ethernet` (推奨) または `USB (slcan)` を選択して接続する
3. `Manage Modules` の `Add Module` からモジュールを追加する (MDD の初期値は Node ID `1`)
4. `Send Params` で各 MDD へパラメータと制御モードを送信して制御を開始する
5. 各モジュールカード上部の `UI操作送信` トグルを ON にしてスライダーやリセットボタンで操作する

---

## ライセンス

MIT License — 詳細は [LICENSE](LICENSE) を参照してください。
