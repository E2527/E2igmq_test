/*
 * 各アプリ(app.c / app_swerve.c / app_led.c)で共通に使う処理
 */
#ifndef APP_COMMON_H
#define APP_COMMON_H

#include <stdbool.h>
#include <stdint.h>

#include "encoder_guard.h"
#include "motor.h"
#include "param_store.h"

/* モーター 2 個を app_config.h の設定(ピン、向き、PID、エンコーダ)で初期化して動かし始める */
void app_motors_init(motor_t motors[2]);

/* ゲインを保存する場所(Flash の最後のページ)。書く前に、2 個のモーターの力を抜く */
const param_storage_t *app_param_storage(motor_t motors[2]);

/* 2 個のモーターが止まっているか(ゲインを保存してよいか)。speed は測った速さ [rad/s] */
bool app_motors_idle(float speed1, float speed2);

/* 出したデューティ比と測った回転を見比べて、エンコーダの故障を見張る(motor_control のあとに呼ぶ) */
void app_guard_update(encoder_guard_t *guard, const motor_t motors[2], float dt);

/* Pi に状態を送る。故障で止めているときは [NaN, 故障したモーター(1 / 2 / 3 = 両方)] を送る */
void app_send_state(const encoder_guard_t *guard, const float state[2]);

/* エンコーダの故障で止めているときの LED: 短く 2 回光って休む(1 秒ごと) */
void app_fault_led(uint32_t now);

/* 状態 LED(LD3)を点滅させる。running: ゆっくり(指令あり)、そうでなければ速く(指令なし) */
void app_status_led(uint32_t now, bool running);

#endif /* APP_COMMON_H */
