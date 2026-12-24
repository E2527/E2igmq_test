/*
 * エンコーダ付き DC モーター 1 個の速度制御(STM32 HAL 用)
 *
 * エンコーダのタイマーで速度を測り、speed_pid でデューティ比を決めて、モータードライバーに出す。
 * motor_update() を一定の周期(1 ms ごとなど)で呼ぶ。
 *
 * モータードライバーは 2 つの形に対応する:
 *   - PWM 1 本 + 方向ピン(rev_tim = NULL): 大きさを PWM に、向きを方向ピンに出す
 *   - 前進 PWM + 後進 PWM(rev_tim を設定): 回したい向きの PWM だけを出し、反対側は 0 にする。
 *     向きが変わるときは、1 回だけ両方 0 にしてから切り替える(両方が同時にオンになって、
 *     H ブリッジがショートしないように)。方向ピンは使わない(dir_port = NULL でよい)
 *
 * CubeMX の設定(F303K8 の例):
 *   - エンコーダ: TIM2 / TIM3 を Combined Channels = Encoder Mode(TI1 and TI2)、
 *                 Counter Period = 65535 にする(TIM2 は 32 ビットだが 16 ビットとして使う)
 *   - PWM:        TIM1 の CH1 / CH2 を PWM Generation にする。
 *                 例: タイマーのクロック 64 MHz、Prescaler = 0、Counter Period = 3199 → 20 kHz
 *   - 方向ピン:   GPIO_Output(モータードライバーの DIR / PHASE ピンへ)。前進 PWM + 後進 PWM なら要らない
 */
#ifndef MOTOR_H
#define MOTOR_H

#include <stdbool.h>
#include <stddef.h>

#include "main.h"
#include "speed_pid.h"

typedef struct {
    /* 配線(初期化前に設定する) */
    TIM_HandleTypeDef *pwm_tim;     /* PWM(前進 PWM + 後進 PWM のときは、前進の PWM) */
    uint32_t pwm_channel;
    TIM_HandleTypeDef *rev_tim;     /* 後進の PWM。PWM 1 本 + 方向ピンのときは NULL */
    uint32_t rev_channel;
    GPIO_TypeDef *dir_port;
    uint16_t dir_pin;
    TIM_HandleTypeDef *enc_tim;
    int8_t enc_sign;        /* 正転でカウントが減るなら -1 */
    int8_t dir_sign;        /* 正のデューティ比で逆に回るなら -1 */

    /* 制御(初期化前に設定する) */
    speed_pid_t pid;
    enc_speed_t speed;
    bool open_loop;         /* true ならエンコーダを使わず、見込みだけで回す(speed と delta も見込みの値) */
    float open_loop_max;    /* そのときのデューティ比の上限(0〜1) */

    /* 内部の状態 */
    uint16_t last_count;
    float delta;            /* 前回の motor_measure() から回った角度 [rad] */
    float duty;             /* 最後に出したデューティ比(-1〜1) */
    int8_t out_dir;         /* 前進 PWM + 後進 PWM のとき、今オンにしている側(1 = 前進、-1 = 後進、0 = なし) */
} motor_t;

/* PWM とエンコーダのタイマーを開始する。デューティ比 0 から始める */
void motor_start(motor_t *m);

/* 速度を測り、enabled なら target [rad/s] に向けて PID 制御する。enabled でなければ止める。
 * dt は前回の呼び出しからの時間 [s]。測った速度 [rad/s] を返す(motor_measure + motor_control) */
float motor_update(motor_t *m, float target, bool enabled, float dt);

/* 速度だけを測る。測った速度 [rad/s] を返し、回った角度を m->delta に入れる。
 * 2 個のモーターの測定結果から目標を決めたいとき(スワーブなど)は、先に両方を測ってから motor_control() を呼ぶ */
float motor_measure(motor_t *m, float dt);

/* 最後に測った速度を使って、enabled なら target [rad/s] に向けて PID 制御する。enabled でなければ止める */
void motor_control(motor_t *m, float target, bool enabled, float dt);

/* デューティ比(-1〜1)を直接出す(動作確認用) */
void motor_set_duty(motor_t *m, float duty);

#endif /* MOTOR_H */
