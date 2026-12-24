/*
 * モーターの速度の求め方と、速度の PID 制御(説明は speed_pid.h)。
 * HAL を使わないので、PC でテストできる(test/ の make)
 */
#include "speed_pid.h"

#define TWO_PI 6.28318530718f

/* v を lo〜hi の範囲に収める */
static float clampf(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

void enc_speed_init(enc_speed_t *s, float counts_per_rev, float alpha)
{
    s->rad_per_count = TWO_PI / counts_per_rev;
    s->alpha = clampf(alpha, 0.0f, 1.0f);
    s->speed = 0.0f;
    for (int i = 0; i < ENC_SPEED_WINDOW; i++) {
        s->window_counts[i] = 0;
        s->window_dt[i] = 0.0f;
    }
    s->window_index = 0;
}

/* 求め方: 直近 ENC_SPEED_WINDOW 回のカウントの合計 ÷ その時間 → ローパスフィルタ(alpha) */

float enc_speed_update(enc_speed_t *s, int32_t delta_counts, float dt)
{
    if (dt <= 0.0f) {       /* 時間が進んでいなければ、前の値のまま(0 で割らないように) */
        return s->speed;
    }
    /* 輪のように使う配列(window_index の場所に上書きして、1 つ進める) */
    s->window_counts[s->window_index] = delta_counts;
    s->window_dt[s->window_index] = dt;
    s->window_index = (uint8_t)((s->window_index + 1u) % ENC_SPEED_WINDOW);

    /* 直近 ENC_SPEED_WINDOW 回分のカウントの合計 ÷ その時間(起動直後は、まだ届いた分だけ) */
    int32_t counts = 0;
    float time = 0.0f;
    for (int i = 0; i < ENC_SPEED_WINDOW; i++) {
        counts += s->window_counts[i];
        time += s->window_dt[i];
    }
    float raw = (float)counts * s->rad_per_count / time;
    /* ローパスフィルタ: 新しい値に alpha の割合だけ近づける(ノイズでがたつかないように) */
    s->speed += s->alpha * (raw - s->speed);
    return s->speed;
}

int32_t enc_delta16(uint16_t now, uint16_t last)
{
    /* 16 ビットで引き算して符号付きに読み直すと、65535 → 0 と一周しても +1 になる */
    return (int16_t)(uint16_t)(now - last);
}

void speed_pid_reset(speed_pid_t *p)
{
    p->integral = 0.0f;
}

float speed_pid_update(speed_pid_t *p, float target, float measured, float dt)
{
    float error = target - measured;                    /* 誤差 = 目標 − 実際 */
    /* 見込み(フィードフォワード)+ 比例。積分は、ここで一度足してみてから決める */
    float base = p->kff * target + p->kp * error;
    float integral = p->integral + p->ki * error * dt;
    float out = base + integral;

    /* アンチワインドアップ: 出力が上限に張り付いている間は、さらに張り付く向きには積分しない */
    if ((out > p->max_duty && error > 0.0f) || (out < -p->max_duty && error < 0.0f)) {
        integral = p->integral;
        out = base + integral;
    }
    /* 積分も、出力の上限より大きくはしない(大きくなりすぎると、止まるまで時間がかかる) */
    p->integral = clampf(integral, -p->max_duty, p->max_duty);
    return clampf(out, -p->max_duty, p->max_duty);
}

float open_loop_duty(const speed_pid_t *p, float target, float limit)
{
    float max = p->max_duty < limit ? p->max_duty : limit;
    return clampf(p->kff * target, -max, max);
}

float open_loop_speed(const speed_pid_t *p, float duty)
{
    return p->kff > 0.0f ? duty / p->kff : 0.0f;    /* 0 で割らないように */
}
