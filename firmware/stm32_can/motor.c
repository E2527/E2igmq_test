/*
 * エンコーダ付き DC モーター 1 個の速度制御(使い方と CubeMX の設定は motor.h)
 *
 * 1 回の制御(motor_update)の流れ:
 *   1. motor_measure  … エンコーダのカウントの増え方から、今の速度 [rad/s] を求める
 *   2. motor_control  … 目標の速度との差から、speed_pid でデューティ比(-1〜1)を決める
 *   3. motor_set_duty … デューティ比の符号を方向ピンに、大きさを PWM に出す
 */
#include "motor.h"

void motor_set_duty(motor_t *m, float duty)
{
    if (duty > 1.0f) {
        duty = 1.0f;
    } else if (duty < -1.0f) {
        duty = -1.0f;
    }
    m->duty = duty;

    /* 配線の向き(dir_sign)を反映してから、符号 → 方向ピン、大きさ → PWM に分ける */
    float out = duty * (float)m->dir_sign;
    HAL_GPIO_WritePin(m->dir_port, m->dir_pin, out >= 0.0f ? GPIO_PIN_SET : GPIO_PIN_RESET);
    float mag = out >= 0.0f ? out : -out;
    /* PWM の比較値 = デューティ比 × タイマーの周期(Counter Period)。+0.5 は四捨五入 */
    uint32_t period = __HAL_TIM_GET_AUTORELOAD(m->pwm_tim);
    __HAL_TIM_SET_COMPARE(m->pwm_tim, m->pwm_channel, (uint32_t)(mag * (float)period + 0.5f));
}

void motor_start(motor_t *m)
{
    /* 向きの設定を書き忘れて 0 のままなら、+1(そのまま)とみなす */
    if (m->enc_sign == 0) {
        m->enc_sign = 1;
    }
    if (m->dir_sign == 0) {
        m->dir_sign = 1;
    }
    /* 止まった状態から始める(前の積分が残っていると、いきなり回り出すため) */
    speed_pid_reset(&m->pid);
    motor_set_duty(m, 0.0f);
    HAL_TIM_PWM_Start(m->pwm_tim, m->pwm_channel);
    HAL_TIM_Encoder_Start(m->enc_tim, TIM_CHANNEL_ALL);
    /* 今のカウントを基準にする(最初の motor_measure で大きな差が出ないように) */
    m->last_count = (uint16_t)__HAL_TIM_GET_COUNTER(m->enc_tim);
}

float motor_measure(motor_t *m, float dt)
{
    /* 前回からカウントがいくつ進んだか(0〜65535 の一周をまたいでも正しく求める)。
     * enc_sign で、正転でカウントが増える向きにそろえる */
    uint16_t now = (uint16_t)__HAL_TIM_GET_COUNTER(m->enc_tim);
    int32_t delta = enc_delta16(now, m->last_count) * m->enc_sign;
    m->last_count = now;
    m->delta = (float)delta * m->speed.rad_per_count;     /* 回った角度 [rad](スワーブの向きに使う) */
    return enc_speed_update(&m->speed, delta, dt);
}

void motor_control(motor_t *m, float target, bool enabled, float dt)
{
    if (!enabled) {     /* 止めるとき: 積分も捨てる(次に動かすとき、前の積分で急に回らないように) */
        speed_pid_reset(&m->pid);
        motor_set_duty(m, 0.0f);
        return;
    }
    motor_set_duty(m, speed_pid_update(&m->pid, target, m->speed.speed, dt));
}

float motor_update(motor_t *m, float target, bool enabled, float dt)
{
    float measured = motor_measure(m, dt);
    motor_control(m, target, enabled, dt);
    return measured;
}
