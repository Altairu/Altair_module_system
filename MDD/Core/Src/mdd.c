#include "mdd.h"
#include "Altair_library_for_CubeIDE/altair.h"
#include <math.h>
#include <stdint.h>
#include <string.h>

typedef enum { MDD_MODE_PARAM_SET = 0, MDD_MODE_CONTROL = 1 } MDD_Mode_t;

/* 制御モード定義 (v2: 0=PWM, 1=速度, 2=角度) */
typedef enum {
  MDD_CTRL_PWM = 0,
  MDD_CTRL_SPEED = 1,
  MDD_CTRL_ANGLE = 2
} MDD_CtrlMode_t;

/* 定期送信ステップ (5フレームをラウンドロビン送信) */
typedef enum {
  MDD_TX_STEP_DEG_01 = 0,
  MDD_TX_STEP_DEG_23 = 1,
  MDD_TX_STEP_RPS_01 = 2,
  MDD_TX_STEP_RPS_23 = 3,
  MDD_TX_STEP_STATUS = 4
} MDD_TxStep_t;

extern CAN_HandleTypeDef hcan1;
extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim4;
extern TIM_HandleTypeDef htim5;
extern TIM_HandleTypeDef htim10;
extern TIM_HandleTypeDef htim11;
extern TIM_HandleTypeDef htim12;
extern TIM_HandleTypeDef htim13;
extern TIM_HandleTypeDef htim14;

#define MOTOR_COUNT 4

#define ENCODER_PPR 8192
#define ENCODER_PERIOD_MS 1
/* 制御周期 [ms] (1ms = 1000Hz) */
#define CONTROL_PERIOD_MS 1

/* 定期送信の1フレーム間隔 [ms] (LANtoCANの5ms受信仕様に合わせ5ms間隔 / 5フレームで25ms周期) */
#define TX_STEP_PERIOD_MS 5
#define INIT_WAIT_TIMEOUT_MS 2000
#define CAN_RX_TIMEOUT_MS 1000
#define LED_BLINK_HALF_PERIOD_MS 250U /* 0.5秒周期点滅 (250ms ON / 250ms OFF) */

/* 29bit 拡張ID 構造:
 * bit 28..24: プロトコル識別子 (0x1E = Altair MDD 固定)
 * bit 23..16: Node ID (0x01..0xFE, 0xFF=ブロードキャスト)
 * bit 15..8 : メッセージ種別 (MSG_TYPE)
 * bit 7..0  : サブID / チャンネル (SUB_ID)
 */
/* MDD1〜MDD4 など台数を増やすときは mdd.h の MDD_NODE_ID を変更する (このファイルは編集不要) */
#define MDD_CAN_PREFIX 0x1EU
#define MDD_NODE_ID_BROADCAST 0xFFU

#define MDD_MSG_PARAM_PI 0x01U  /* PC -> MCU: Kp/Ki (float x 2), SUB=0..3 */
#define MDD_MSG_PARAM_D 0x02U   /* PC -> MCU: Kd (float), dir (i8), max_pwm (u8), SUB=0..3 */
#define MDD_MSG_MODE 0x03U      /* PC -> MCU: 4ch 制御モード + enable, SUB=0 */
#define MDD_MSG_COMMAND 0x04U   /* PC -> MCU: リセット/緊急停止コマンド, SUB=0 */
#define MDD_MSG_TARGET 0x10U    /* PC -> MCU: 目標値 (float x 2), SUB=0(M1/M2), 1(M3/M4) */
#define MDD_MSG_STATUS 0x20U    /* MCU -> PC: ステータス + 現在モードパック, SUB=0 */
#define MDD_MSG_DEG 0x21U       /* MCU -> PC: エンコーダ角度 [deg] (float x 2), SUB=0, 1 */
#define MDD_MSG_RPS 0x22U       /* MCU -> PC: エンコーダ速度 [rps] (float x 2), SUB=0, 1 */

/* 制御コマンド種別 (MSG=0x04 Byte0) */
#define MDD_CMD_ENC_RESET 0x01U
#define MDD_CMD_PID_RESET 0x02U
#define MDD_CMD_ALL_RESET 0x03U
#define MDD_CMD_ESTOP 0x04U

#define ERR_NORMAL 0x00U
#define ERR_INIT_TIMEOUT 0x01U
#define ERR_CAN_RX_TIMEOUT 0x02U
#define ERR_CAN_TX_FAIL 0x04U

#define LIMIT_SW_COUNT 4
#define LIMIT_SW_DEBOUNCE_COUNT 3U

static MDD_Mode_t g_mode = MDD_MODE_PARAM_SET;
static MDD_CtrlMode_t g_ctrl_mode[MOTOR_COUNT] = {
    MDD_CTRL_PWM, MDD_CTRL_PWM, MDD_CTRL_PWM, MDD_CTRL_PWM};

static MotorDriver g_motor[MOTOR_COUNT];
static Encoder g_encoder[MOTOR_COUNT];
static EncoderData g_encoder_data[MOTOR_COUNT];
static Pid g_pid[MOTOR_COUNT];

static double g_target_val[MOTOR_COUNT] = {0.0, 0.0, 0.0, 0.0};
static int g_output_dir[MOTOR_COUNT] = {1, 1, 1, 1};
static uint8_t g_max_pwm[MOTOR_COUNT] = {99U, 99U, 99U, 99U};
static uint8_t g_param_pi_received[MOTOR_COUNT] = {0U, 0U, 0U, 0U};
static uint8_t g_param_d_received[MOTOR_COUNT] = {0U, 0U, 0U, 0U};

static uint8_t g_error_code = ERR_NORMAL;

static uint32_t boot_tick = 0U;
static uint32_t last_can_rx_tick = 0U;
static uint32_t last_can_link_tick = 0U;
static uint32_t last_control_tick = 0U;
static uint8_t g_can_linked = 0U;
static uint32_t last_tx_tick = 0U;
static MDD_TxStep_t g_tx_step = MDD_TX_STEP_DEG_01;

static uint8_t g_limit_sw_state[LIMIT_SW_COUNT] = {0U, 0U, 0U, 0U};
static uint8_t g_limit_sw_diff_count[LIMIT_SW_COUNT] = {0U, 0U, 0U, 0U};

static uint32_t MDD_MakeCanId(uint8_t node_id, uint8_t msg_type, uint8_t sub_id) {
  return ((uint32_t)MDD_CAN_PREFIX << 24) | ((uint32_t)node_id << 16) |
         ((uint32_t)msg_type << 8) | (uint32_t)sub_id;
}

/* アライメント例外回避のため memcpy で float を読み書きする */
static float MDD_ReadF32Le(const uint8_t *data) {
  float v = 0.0f;
  memcpy(&v, data, sizeof(float));
  return v;
}

static void MDD_WriteF32Le(uint8_t *data, float val) {
  memcpy(data, &val, sizeof(float));
}

static int MDD_ClampPwm(double in, uint8_t max_pwm) {
  int limit = (int)max_pwm;
  if (limit > 99) {
    limit = 99;
  }
  if (limit < 0) {
    limit = 0;
  }
  int v = (int)in;
  if (v > limit) {
    v = limit;
  }
  if (v < -limit) {
    v = -limit;
  }
  return v;
}

static uint8_t MDD_AllParamsReceived(void) {
  for (int i = 0; i < MOTOR_COUNT; i++) {
    if ((g_param_pi_received[i] == 0U) || (g_param_d_received[i] == 0U)) {
      return 0U;
    }
  }
  return 1U;
}

static uint8_t MDD_ReadLimitSw(uint8_t index) {
  uint16_t pin = GPIO_PIN_0;
  switch (index) {
  case 0:
    pin = GPIO_PIN_0;
    break;
  case 1:
    pin = GPIO_PIN_1;
    break;
  case 2:
    pin = GPIO_PIN_2;
    break;
  default:
    pin = GPIO_PIN_3;
    break;
  }

  return (HAL_GPIO_ReadPin(GPIOC, pin) == GPIO_PIN_SET) ? 1U : 0U;
}

static void MDD_UpdateLimitSwDebounce(void) {
  for (uint8_t i = 0U; i < LIMIT_SW_COUNT; i++) {
    uint8_t raw = MDD_ReadLimitSw(i);

    if (raw == g_limit_sw_state[i]) {
      g_limit_sw_diff_count[i] = 0U;
    } else {
      if (g_limit_sw_diff_count[i] < LIMIT_SW_DEBOUNCE_COUNT) {
        g_limit_sw_diff_count[i]++;
      }
      if (g_limit_sw_diff_count[i] >= LIMIT_SW_DEBOUNCE_COUNT) {
        g_limit_sw_state[i] = raw;
        g_limit_sw_diff_count[i] = 0U;
      }
    }
  }
}

static void MDD_EnterStandby(void) {
  g_mode = MDD_MODE_PARAM_SET;
  for (int i = 0; i < MOTOR_COUNT; i++) {
    g_target_val[i] = 0.0;
    Pid_reset(&g_pid[i]);
    MotorDriver_setSpeed(&g_motor[i], 0);
  }
#ifdef LED_Pin
  HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_RESET);
#endif
}

static void MDD_ProcessParamPiFrame(uint8_t sub_id, const uint8_t *data,
                                    uint8_t dlc) {
  if ((sub_id >= MOTOR_COUNT) || (dlc != 8U)) {
    return;
  }

  float kp = MDD_ReadF32Le(&data[0]);
  float ki = MDD_ReadF32Le(&data[4]);
  if (!isfinite(kp) || !isfinite(ki)) {
    return;
  }

  /* 運転中の動的ゲイン変更では積分項を維持したまま kp / ki だけ差し替える */
  g_pid[sub_id].kp = (double)kp;
  g_pid[sub_id].ki = (double)ki;
  g_pid[sub_id].time_constant = 0.01;
  g_pid[sub_id].integral_limit = 100.0;
  g_param_pi_received[sub_id] = 1U;
}

static void MDD_ProcessParamDFrame(uint8_t sub_id, const uint8_t *data,
                                   uint8_t dlc) {
  if ((sub_id >= MOTOR_COUNT) || (dlc != 8U)) {
    return;
  }

  float kd = MDD_ReadF32Le(&data[0]);
  if (!isfinite(kd)) {
    return;
  }

  int8_t dir = (int8_t)data[4];
  uint8_t max_pwm = data[5];
  if (max_pwm > 99U) {
    max_pwm = 99U;
  }

  g_pid[sub_id].kd = (double)kd;
  g_pid[sub_id].time_constant = 0.01;
  g_pid[sub_id].integral_limit = 100.0;
  g_output_dir[sub_id] = (dir < 0) ? -1 : 1;
  g_max_pwm[sub_id] = max_pwm;
  g_param_d_received[sub_id] = 1U;
}

static void MDD_ProcessModeFrame(const uint8_t *data, uint8_t dlc) {
  if (dlc < 5U) {
    return;
  }

  uint8_t enable = data[4];
  if (enable == 0U) {
    for (int i = 0; i < MOTOR_COUNT; i++) {
      if (data[i] == (uint8_t)MDD_CTRL_PWM) {
        g_ctrl_mode[i] = MDD_CTRL_PWM;
      } else if (data[i] == (uint8_t)MDD_CTRL_SPEED) {
        g_ctrl_mode[i] = MDD_CTRL_SPEED;
      } else if (data[i] == (uint8_t)MDD_CTRL_ANGLE) {
        g_ctrl_mode[i] = MDD_CTRL_ANGLE;
      }
    }
    MDD_EnterStandby();
    return;
  }

  /* 制御開始には4軸分の P/I および D/出力設定の計8フレーム受信が必須 */
  if (MDD_AllParamsReceived() == 0U) {
    return;
  }

  uint8_t was_standby = (g_mode == MDD_MODE_PARAM_SET);

  for (int i = 0; i < MOTOR_COUNT; i++) {
    MDD_CtrlMode_t new_mode = g_ctrl_mode[i];
    if (data[i] == (uint8_t)MDD_CTRL_PWM) {
      new_mode = MDD_CTRL_PWM;
    } else if (data[i] == (uint8_t)MDD_CTRL_SPEED) {
      new_mode = MDD_CTRL_SPEED;
    } else if (data[i] == (uint8_t)MDD_CTRL_ANGLE) {
      new_mode = MDD_CTRL_ANGLE;
    }

    if (was_standby || (new_mode != g_ctrl_mode[i])) {
      g_ctrl_mode[i] = new_mode;
      Pid_reset(&g_pid[i]);
      if (new_mode == MDD_CTRL_ANGLE) {
        /* 角度モード切替時は現在角度を初期目標にして急発進を防ぐ */
        g_target_val[i] = g_encoder_data[i].deg;
      } else {
        g_target_val[i] = 0.0;
      }
    }
  }

  g_mode = MDD_MODE_CONTROL;
#ifdef LED_Pin
  HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_SET);
#endif
}

static void MDD_ProcessCommandFrame(const uint8_t *data, uint8_t dlc) {
  if (dlc < 6U) {
    return;
  }

  uint8_t cmd_type = data[0];
  uint8_t ch_mask = data[1];
  float preset_val = MDD_ReadF32Le(&data[2]);

  if (cmd_type == MDD_CMD_ESTOP) {
    MDD_EnterStandby();
    return;
  }

  if ((cmd_type == MDD_CMD_ENC_RESET) || (cmd_type == MDD_CMD_ALL_RESET)) {
    if (!isfinite(preset_val)) {
      return;
    }
  }

  for (int i = 0; i < MOTOR_COUNT; i++) {
    if ((ch_mask & (uint8_t)(1U << i)) == 0U) {
      continue;
    }

    if ((cmd_type == MDD_CMD_ENC_RESET) || (cmd_type == MDD_CMD_ALL_RESET)) {
      Encoder_SetAngleDeg(&g_encoder[i], &g_encoder_data[i], (double)preset_val);
      if (g_ctrl_mode[i] == MDD_CTRL_ANGLE) {
        /* 角度制御中のエンコーダリセット時は目標値も同期させて急変を防ぐ */
        g_target_val[i] = (double)preset_val;
      }
    }

    if ((cmd_type == MDD_CMD_PID_RESET) || (cmd_type == MDD_CMD_ALL_RESET)) {
      Pid_reset(&g_pid[i]);
    }
  }
}

static void MDD_ProcessTargetFrame(uint8_t sub_id, const uint8_t *data,
                                   uint8_t dlc) {
  if ((dlc != 8U) || (sub_id > 1U)) {
    return;
  }

  float t0 = MDD_ReadF32Le(&data[0]);
  float t1 = MDD_ReadF32Le(&data[4]);
  int base_ch = (int)sub_id * 2;

  if (isfinite(t0)) {
    g_target_val[base_ch] = (double)t0;
  }
  if (isfinite(t1)) {
    g_target_val[base_ch + 1] = (double)t1;
  }
}

static void MDD_ProcessCan(void) {
  CanRxData rx;

  /* 受信キューに溜まった全フレームを順番に処理する */
  while (Can_Receive(&g_can1_rx_queue, &rx) != 0U) {
    if (rx.is_extended == 0U) {
      continue;
    }

    uint32_t ext_id = rx.ext_id;
    uint8_t prefix = (uint8_t)((ext_id >> 24) & 0x1FU);
    uint8_t node_id = (uint8_t)((ext_id >> 16) & 0xFFU);
    uint8_t msg_type = (uint8_t)((ext_id >> 8) & 0xFFU);
    uint8_t sub_id = (uint8_t)(ext_id & 0xFFU);

    if (prefix != MDD_CAN_PREFIX) {
      continue;
    }
    if ((node_id != MDD_NODE_ID) && (node_id != MDD_NODE_ID_BROADCAST)) {
      continue;
    }

    last_can_rx_tick = HAL_GetTick();
    last_can_link_tick = last_can_rx_tick;
    g_can_linked = 1U;

    switch (msg_type) {
    case MDD_MSG_PARAM_PI:
      MDD_ProcessParamPiFrame(sub_id, rx.data, rx.dlc);
      break;
    case MDD_MSG_PARAM_D:
      MDD_ProcessParamDFrame(sub_id, rx.data, rx.dlc);
      break;
    case MDD_MSG_MODE:
      MDD_ProcessModeFrame(rx.data, rx.dlc);
      break;
    case MDD_MSG_COMMAND:
      MDD_ProcessCommandFrame(rx.data, rx.dlc);
      break;
    case MDD_MSG_TARGET:
      if ((g_mode == MDD_MODE_CONTROL) && (node_id == MDD_NODE_ID)) {
        MDD_ProcessTargetFrame(sub_id, rx.data, rx.dlc);
      }
      break;
    default:
      break;
    }
  }
}

static void MDD_UpdateCanLink(uint32_t now) {
  uint32_t tsr = hcan1.Instance->TSR;
  uint32_t esr = hcan1.Instance->ESR;

  /* バスオフ/エラーパッシブでなく、直近の送信で相手ノードのACKが返っていればリンク確立とみなす */
  if (((esr & (CAN_ESR_BOFF | CAN_ESR_EPVF)) == 0U) &&
      ((tsr & (CAN_TSR_TXOK0 | CAN_TSR_TXOK1 | CAN_TSR_TXOK2)) != 0U)) {
    g_can_linked = 1U;
    last_can_link_tick = now;
  }

  if (((esr & (CAN_ESR_BOFF | CAN_ESR_EPVF)) != 0U) ||
      ((now - last_can_link_tick) >= CAN_RX_TIMEOUT_MS)) {
    g_can_linked = 0U;
  }
}

static void MDD_UpdateLed(uint32_t now) {
#ifdef LED_Pin
  if ((g_mode == MDD_MODE_CONTROL) &&
      ((g_error_code & ERR_CAN_RX_TIMEOUT) == 0U)) {
    /* 制御実行中は常時点灯 */
    HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_SET);
  } else if (g_can_linked != 0U) {
    /* CAN接続中は0.5s周期で点滅 */
    GPIO_PinState state =
        (((now / LED_BLINK_HALF_PERIOD_MS) & 1U) == 0U) ? GPIO_PIN_SET
                                                        : GPIO_PIN_RESET;
    HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, state);
  } else {
    /* CAN未接続時は消灯 */
    HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_RESET);
  }
#else
  (void)now;
#endif
}

static void MDD_UpdateErrorFlags(uint32_t now) {
  g_error_code &= (uint8_t)~ERR_INIT_TIMEOUT;
  g_error_code &= (uint8_t)~ERR_CAN_RX_TIMEOUT;

  if ((g_mode == MDD_MODE_PARAM_SET) && (MDD_AllParamsReceived() == 0U) &&
      ((now - boot_tick) >= INIT_WAIT_TIMEOUT_MS)) {
    g_error_code |= ERR_INIT_TIMEOUT;
  }

  if ((now - last_can_rx_tick) >= CAN_RX_TIMEOUT_MS) {
    g_error_code |= ERR_CAN_RX_TIMEOUT;
  }
}

static void MDD_RunControlStep(void) {
  if (g_mode != MDD_MODE_CONTROL) {
    for (int i = 0; i < MOTOR_COUNT; i++) {
      MotorDriver_setSpeed(&g_motor[i], 0);
      Pid_reset(&g_pid[i]);
    }
    return;
  }

  /* 通信途絶タイムアウト時はフェイルセーフとして全軸PWM 0・目標値0・PIDリセット */
  if ((g_error_code & ERR_CAN_RX_TIMEOUT) != 0U) {
    for (int i = 0; i < MOTOR_COUNT; i++) {
      g_target_val[i] = 0.0;
      Pid_reset(&g_pid[i]);
      MotorDriver_setSpeed(&g_motor[i], 0);
    }
    return;
  }

  for (int i = 0; i < MOTOR_COUNT; i++) {
    double out = 0.0;

    if (g_ctrl_mode[i] == MDD_CTRL_PWM) {
      out = g_target_val[i];
    } else if (g_ctrl_mode[i] == MDD_CTRL_SPEED) {
      out = Pid_control(&g_pid[i], g_target_val[i], g_encoder_data[i].rps,
                        CONTROL_PERIOD_MS);
    } else if (g_ctrl_mode[i] == MDD_CTRL_ANGLE) {
      out = Pid_control(&g_pid[i], g_target_val[i], g_encoder_data[i].deg,
                        CONTROL_PERIOD_MS);
    }

    out *= (double)g_output_dir[i];
    MotorDriver_setSpeed(&g_motor[i], MDD_ClampPwm(out, g_max_pwm[i]));
  }
}

static void MDD_SendStatus(void) {
  uint8_t tx_data[8] = {0};
  MDD_UpdateLimitSwDebounce();

  tx_data[0] = g_limit_sw_state[0];
  tx_data[1] = g_limit_sw_state[1];
  tx_data[2] = g_limit_sw_state[2];
  tx_data[3] = g_limit_sw_state[3];
  tx_data[4] = g_error_code;
  tx_data[5] = (uint8_t)g_mode;
  tx_data[6] = (uint8_t)(((uint8_t)g_ctrl_mode[0] & 0x03U) |
                         (((uint8_t)g_ctrl_mode[1] & 0x03U) << 2) |
                         (((uint8_t)g_ctrl_mode[2] & 0x03U) << 4) |
                         (((uint8_t)g_ctrl_mode[3] & 0x03U) << 6));
  tx_data[7] = 0U;

  uint32_t id = MDD_MakeCanId(MDD_NODE_ID, MDD_MSG_STATUS, 0U);
  if (Can_TransmitExt(&hcan1, id, tx_data, 8U) != HAL_OK) {
    g_error_code |= ERR_CAN_TX_FAIL;
  } else {
    g_error_code &= (uint8_t)~ERR_CAN_TX_FAIL;
  }
}

static void MDD_SendEncoderDegPair(uint8_t sub_id) {
  uint8_t deg_data[8] = {0};
  int base_ch = (int)sub_id * 2;

  MDD_WriteF32Le(&deg_data[0], (float)g_encoder_data[base_ch].deg);
  MDD_WriteF32Le(&deg_data[4], (float)g_encoder_data[base_ch + 1].deg);

  uint32_t id = MDD_MakeCanId(MDD_NODE_ID, MDD_MSG_DEG, sub_id);
  if (Can_TransmitExt(&hcan1, id, deg_data, 8U) != HAL_OK) {
    g_error_code |= ERR_CAN_TX_FAIL;
  } else {
    g_error_code &= (uint8_t)~ERR_CAN_TX_FAIL;
  }
}

static void MDD_SendEncoderRpsPair(uint8_t sub_id) {
  uint8_t rps_data[8] = {0};
  int base_ch = (int)sub_id * 2;

  MDD_WriteF32Le(&rps_data[0], (float)g_encoder_data[base_ch].rps);
  MDD_WriteF32Le(&rps_data[4], (float)g_encoder_data[base_ch + 1].rps);

  uint32_t id = MDD_MakeCanId(MDD_NODE_ID, MDD_MSG_RPS, sub_id);
  if (Can_TransmitExt(&hcan1, id, rps_data, 8U) != HAL_OK) {
    g_error_code |= ERR_CAN_TX_FAIL;
  } else {
    g_error_code &= (uint8_t)~ERR_CAN_TX_FAIL;
  }
}

static void MDD_SendPeriodicCan(uint32_t now) {
  if ((now - last_tx_tick) < TX_STEP_PERIOD_MS) {
    return;
  }

  last_tx_tick = now;

  switch (g_tx_step) {
  case MDD_TX_STEP_DEG_01:
    MDD_SendEncoderDegPair(0U);
    g_tx_step = MDD_TX_STEP_DEG_23;
    break;
  case MDD_TX_STEP_DEG_23:
    MDD_SendEncoderDegPair(1U);
    g_tx_step = MDD_TX_STEP_RPS_01;
    break;
  case MDD_TX_STEP_RPS_01:
    MDD_SendEncoderRpsPair(0U);
    g_tx_step = MDD_TX_STEP_RPS_23;
    break;
  case MDD_TX_STEP_RPS_23:
    MDD_SendEncoderRpsPair(1U);
    g_tx_step = MDD_TX_STEP_STATUS;
    break;
  case MDD_TX_STEP_STATUS:
  default:
    MDD_SendStatus();
    g_tx_step = MDD_TX_STEP_DEG_01;
    break;
  }
}

void MDD_Init(void) {
  g_mode = MDD_MODE_PARAM_SET;
  g_error_code = ERR_NORMAL;

#ifdef LED_Pin
  HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_RESET);
#endif

  for (int i = 0; i < MOTOR_COUNT; i++) {
    g_ctrl_mode[i] = MDD_CTRL_PWM;
    g_target_val[i] = 0.0;
    g_output_dir[i] = 1;
    g_max_pwm[i] = 99U;
    g_param_pi_received[i] = 0U;
    g_param_d_received[i] = 0U;
    g_limit_sw_state[i] = 0U;
    g_limit_sw_diff_count[i] = 0U;

    Pid_Init(&g_pid[i]);
    Pid_setGainWithLimit(&g_pid[i], 0.0, 0.0, 0.0, 0.01, 100.0);
  }

  /* 自局宛てとブロードキャスト(0xFF)の拡張IDのみを受信するようフィルタ設定 */
  Can_ConfigExtFilter(&hcan1, 0U, MDD_MakeCanId(MDD_NODE_ID, 0U, 0U),
                      0x1FFF0000U, CAN_FILTER_FIFO0);
  Can_ConfigExtFilter(&hcan1, 1U, MDD_MakeCanId(MDD_NODE_ID_BROADCAST, 0U, 0U),
                      0x1FFF0000U, CAN_FILTER_FIFO0);

  MotorDriver_Init(&g_motor[0], &htim12, TIM_CHANNEL_1, &htim12, TIM_CHANNEL_2);
  MotorDriver_Init(&g_motor[1], &htim1, TIM_CHANNEL_1, &htim1, TIM_CHANNEL_2);
  MotorDriver_Init(&g_motor[2], &htim14, TIM_CHANNEL_1, &htim13, TIM_CHANNEL_1);
  MotorDriver_Init(&g_motor[3], &htim11, TIM_CHANNEL_1, &htim10, TIM_CHANNEL_1);

  Encoder_Init(&g_encoder[0], &htim5, 100.0, ENCODER_PPR, ENCODER_PERIOD_MS);
  Encoder_Init(&g_encoder[1], &htim4, 100.0, ENCODER_PPR, ENCODER_PERIOD_MS);
  Encoder_Init(&g_encoder[2], &htim3, 100.0, ENCODER_PPR, ENCODER_PERIOD_MS);
  Encoder_Init(&g_encoder[3], &htim2, 100.0, ENCODER_PPR, ENCODER_PERIOD_MS);

  uint32_t now = HAL_GetTick();
  boot_tick = now;
  last_can_rx_tick = now;
  last_can_link_tick = 0U;
  last_control_tick = now;
  last_tx_tick = now;
  g_can_linked = 0U;
  g_tx_step = MDD_TX_STEP_DEG_01;
}

void MDD_Update(void) {
  uint32_t now = HAL_GetTick();
  MDD_ProcessCan();
  MDD_UpdateErrorFlags(now);
  MDD_UpdateCanLink(now);
  MDD_UpdateLed(now);

  for (int i = 0; i < MOTOR_COUNT; i++) {
    Encoder_Interrupt(&g_encoder[i], &g_encoder_data[i]);
  }

  if ((now - last_control_tick) >= CONTROL_PERIOD_MS) {
    last_control_tick = now;
    MDD_RunControlStep();
  }

  /* 角度2フレーム、速度2フレーム、ステータス1フレームを順番に送信する */
  MDD_SendPeriodicCan(now);
}
