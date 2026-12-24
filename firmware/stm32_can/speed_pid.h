/*
 * モーターの速度制御の計算部分(HAL に依存しないので PC でもテストできる)
 *
 *   enc_speed … エンコーダのカウントの増え方から速度 [rad/s] を求める
 *               直近 ENC_SPEED_WINDOW 回分のカウントの合計で求め(1 回分だと低速で 1 カウントの差が
 *               大きく出る)、さらにローパスフィルタでなめらかにする
 *   speed_pid … 目標速度と実際の速度から、デューティ比(-max_duty〜max_duty)を求める
 *
 *   duty = kff * 目標 + kp * 誤差 + 積分項
 *
 * kff(フィードフォワード)は「この速度ならだいたいこのデューティ比」という見込み。
 * 例: デューティ比 1.0 で無負荷 30 rad/s のモーターなら kff = 1 / 30。
 * これを入れると、PID は差分だけを補正すればよいので調整が楽になる。
 */
#ifndef SPEED_PID_H
#define SPEED_PID_H

#include <stdint.h>

/* 速度を求めるのに使う回数。1 ms ごとに呼ぶなら、直近 8 ms のカウントで速度を求める
 * (例: 1 回転 1440 カウントなら、1 カウントの差は 1 ms だと 4.4 rad/s、8 ms だと 0.55 rad/s) */
#ifndef ENC_SPEED_WINDOW
#define ENC_SPEED_WINDOW 8
#endif

typedef struct {
    float rad_per_count;    /* 2π / (1 回転あたりのカウント数。減速比と 4 逓倍を含める) */
    float alpha;            /* ローパスフィルタの強さ(0〜1。1 でフィルタなし、小さいほどなめらか) */
    float speed;            /* 求めた速度 [rad/s] */
    /* 内部で使う: 直近のカウントの変化と経過時間 */
    int32_t window_counts[ENC_SPEED_WINDOW];
    float window_dt[ENC_SPEED_WINDOW];
    uint8_t window_index;
} enc_speed_t;

typedef struct {
    float kp;
    float ki;
    float kff;
    float max_duty;         /* デューティ比の上限(0〜1) */
    float integral;         /* 積分項(内部で使う) */
} speed_pid_t;

void enc_speed_init(enc_speed_t *s, float counts_per_rev, float alpha);

/* 前回からのカウントの変化と経過時間 [s] から速度を更新して返す */
float enc_speed_update(enc_speed_t *s, int32_t delta_counts, float dt);

/* 16 ビットのカウンタ(0〜65535 で一周する)の差を、一周をまたいでも正しく求める */
int32_t enc_delta16(uint16_t now, uint16_t last);

void speed_pid_reset(speed_pid_t *p);

/* デューティ比(-max_duty〜max_duty)を返す */
float speed_pid_update(speed_pid_t *p, float target, float measured, float dt);

/*
 * エンコーダを使わないとき(速さを測れない): 目標の速さから、見込み(kff)だけでデューティ比を決める。
 * 測った速さで直さないので、線が抜けていても出力が上がり続けることはない。limit … 上限(0〜1。max_duty も守る)
 */
float open_loop_duty(const speed_pid_t *p, float target, float limit);

/* エンコーダを使わないときの、出したデューティ比から見込んだ速さ [rad/s](本当の速さではない) */
float open_loop_speed(const speed_pid_t *p, float duty);

#endif /* SPEED_PID_H */
