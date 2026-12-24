/*
 * エンコーダ付き DC モーター 1 個の速度制御(使い方と CubeMX の設定は motor.h)
 *
 * 1 回の制御(motor_update)の流れ:
 *   1. motor_measure  … エンコーダのカウントの増え方から、今の速度 [rad/s] を求める
 *   2. motor_control  … 目標の速度との差から、speed_pid でデューティ比(-1〜1)を決める
 *   3. motor_set_duty … デューティ比の符号を方向ピン(または前進 / 後進の PWM)に、大きさを PWM に出す
 */
#include "motor.h"

/* デューティ比の大きさ(0〜1)を、そのタイマーの PWM の比較値にして出す */
static void set_pwm(TIM_HandleTypeDef *tim, uint32_t channel, float mag)
{
    /* PWM の比較値 = デューティ比 × タイマーの周期(Counter Period)。+0.5 は四捨五入 */
    uint32_t period = __HAL_TIM_GET_AUTORELOAD(tim);
    __HAL_TIM_SET_COMPARE(tim, channel, (uint32_t)(mag * (float)period + 0.5f));
}

/* 前進 PWM + 後進 PWM のドライバーに出す。out は向きを合わせたあとのデューティ比 */
static void set_two_pwm(motor_t *m, float out)
{
    float mag = out >= 0.0f ? out : -out;
    int8_t want = mag > 0.0f ? (out > 0.0f ? 1 : -1) : 0;
    if (want != 0 && m->out_dir != 0 && want != m->out_dir) {
        /* 向きが変わる: 今回は両方 0 にして、次の呼び出し(1 ms あと)で反対側をオンにする。
         * PWM の比較値は、タイマーの次の周期から効く。2 つのタイマーの周期はそろっていないので、
         * 同じ回で切り替えると、一瞬だけ両方オンになることがあるため */
        set_pwm(m->pwm_tim, m->pwm_channel, 0.0f);
        set_pwm(m->rev_tim, m->rev_channel, 0.0f);
        m->out_dir = 0;
        return;
    }
    /* 先に反対側を 0 にしてから、回したい側を出す */
    if (want >= 0) {
        set_pwm(m->rev_tim, m->rev_channel, 0.0f);
        set_pwm(m->pwm_tim, m->pwm_channel, mag);
    } else {
        set_pwm(m->pwm_tim, m->pwm_channel, 0.0f);
        set_pwm(m->rev_tim, m->rev_channel, mag);
    }
    m->out_dir = want;
}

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
    if (m->rev_tim != NULL) {
        set_two_pwm(m, out);
        return;
    }
    HAL_GPIO_WritePin(m->dir_port, m->dir_pin, out >= 0.0f ? GPIO_PIN_SET : GPIO_PIN_RESET);
    set_pwm(m->pwm_tim, m->pwm_channel, out >= 0.0f ? out : -out);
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
    m->out_dir = 0;
    motor_set_duty(m, 0.0f);
    HAL_TIM_PWM_Start(m->pwm_tim, m->pwm_channel);
    if (m->rev_tim != NULL) {
        HAL_TIM_PWM_Start(m->rev_tim, m->rev_channel);
    }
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
    enc_speed_update(&m->speed, delta, dt);
    if (m->open_loop) {     /* エンコーダを使わない: 最後に出したデューティ比から見込む */
        m->speed.speed = open_loop_speed(&m->pid, m->duty);
        m->delta = m->speed.speed * dt;
    }
    return m->speed.speed;
}

void motor_control(motor_t *m, float target, bool enabled, float dt)
{
    if (!enabled) {     /* 止めるとき: 積分も捨てる(次に動かすとき、前の積分で急に回らないように) */
        speed_pid_reset(&m->pid);
        motor_set_duty(m, 0.0f);
        return;
    }
    if (m->open_loop) {
        speed_pid_reset(&m->pid);
        motor_set_duty(m, open_loop_duty(&m->pid, target, m->open_loop_max));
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
