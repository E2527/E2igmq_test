/*
 * エンコーダの線が抜けたときに、モーターを止めるための見張り(HAL に依存しないので PC でもテストできる)
 *
 * 速度の PID は、エンコーダが動かないと「まだ回っていない」と思って、出力を上限まで上げ続ける。
 * そこで「強く回そうとしているのに、その向きに回ったと測れない」が lost_s 秒続いたら、故障とみなす。
 *
 * 見つけられるもの(どれかは区別できない):
 *   ・エンコーダの線が抜けた(片方の相だけ抜けると、1 カウントの行ったり来たりになる)
 *   ・エンコーダかモーターの配線の向きが逆(ENC_SIGN / DIR_SIGN のまちがい)
 *   ・モーターが引っかかって回らない、モーターの線が抜けた、モーターの電源が入っていない
 *
 * 一度故障とみなしたら、encoder_guard_clear() を呼ぶかリセットするまで、そのまま覚えておく。
 * 自動で直ったことにすると、線が抜けたまま「回る → 止まる」を繰り返すため。
 */
#ifndef ENCODER_GUARD_H
#define ENCODER_GUARD_H

#include <stdint.h>

/* これ以上のデューティ比なら「強く回そうとしている」とみなす(上限を下げて使うときは、上限の 9 割) */
#define ENCODER_GUARD_DUTY 0.5f
/* 回そうとした向きにこれだけ [rad] 進んだら、エンコーダは動いているとみなす */
#define ENCODER_GUARD_MOVE 0.2f
/* 逆向きに回っていても、これだけ [rad/s] 遅くなるたびに「ブレーキが効いている」とみなす */
#define ENCODER_GUARD_SLOW 0.5f

typedef struct {
    float lost_s;           /* これだけ [s] 続いたら故障とみなす。0 以下なら見張らない */
    /* 内部で使う(モーターごと) */
    float time[2];          /* 回ったと測れないまま、強く回そうとしている時間 [s] */
    float moved[2];         /* その間に、回そうとした向きに進んだ角度 [rad] */
    float back[2];          /* 逆向きに回っている速さ [rad/s](ブレーキが効いているかを見る) */
    int8_t dir[2];          /* 回そうとしている向き(1 / -1。0 = 強くは回そうとしていない) */
    uint8_t fault;          /* 故障とみなしたモーター(1 = モーター1、2 = モーター2、3 = 両方。0 = なし) */
} encoder_guard_t;

void encoder_guard_init(encoder_guard_t *g, float lost_s);

/*
 * モーター index(0 か 1)を制御するたびに呼ぶ。
 * duty … 出したデューティ比、max_duty … その上限、speed … 測った速さ [rad/s]、
 * delta … 前回から回った角度 [rad]、dt … 経過時間 [s]
 */
void encoder_guard_update(encoder_guard_t *g, int index, float duty, float max_duty, float speed,
                          float delta, float dt);

/* 故障を消して、見張りを始めからやり直す(人が線を直してから呼ぶ) */
void encoder_guard_clear(encoder_guard_t *g);

#endif /* ENCODER_GUARD_H */
