/*
 * エンコーダの線が抜けたときに、モーターを止めるための見張り(説明は encoder_guard.h)
 */
#include "encoder_guard.h"

void encoder_guard_init(encoder_guard_t *g, float lost_s)
{
    g->lost_s = lost_s;
    encoder_guard_clear(g);
}

void encoder_guard_clear(encoder_guard_t *g)
{
    for (int i = 0; i < 2; i++) {
        g->time[i] = 0.0f;
        g->moved[i] = 0.0f;
        g->back[i] = 0.0f;
        g->dir[i] = 0;
    }
    g->fault = 0;
}

void encoder_guard_update(encoder_guard_t *g, int index, float duty, float max_duty, float speed,
                          float delta, float dt)
{
    if (g->lost_s <= 0.0f) {
        return;
    }
    /* 上限を下げて使っていると 0.5 に届かないので、上限の 9 割でも「強く回そうとしている」とみなす */
    float strong = 0.9f * max_duty < ENCODER_GUARD_DUTY ? 0.9f * max_duty : ENCODER_GUARD_DUTY;
    int8_t dir = 0;
    if (strong > 0.0f && duty >= strong) {
        dir = 1;
    } else if (strong > 0.0f && duty <= -strong) {
        dir = -1;
    }
    float back = -speed * (float)dir;           /* 回そうとしている向きの、逆に回っている速さ */
    if (dir == 0 || dir != g->dir[index]) {     /* 弱い出力・向きが変わった: 数え直す */
        g->dir[index] = dir;
        g->time[index] = 0.0f;
        g->moved[index] = 0.0f;
        g->back[index] = back;
        return;
    }
    /* 重いロボットが急に逆向きになるときは、止まるまで長くかかる。だんだん遅くなっているなら正常。
     * 配線の向きが逆のときは、逆に速くなっていくので、ここには入らない */
    if (g->back[index] > 0.0f && back < g->back[index] - ENCODER_GUARD_SLOW) {
        g->back[index] = back;
        g->time[index] = 0.0f;
    }
    /* 逆向きに進んだ分は、0 より下には引かない(勢いで逆に回っていたのが止まり、
     * 向きが変わってから回り出したことに、すぐ気づけるように) */
    g->moved[index] += delta * (float)dir;
    if (g->moved[index] < 0.0f) {
        g->moved[index] = 0.0f;
    }
    if (g->moved[index] >= ENCODER_GUARD_MOVE) {    /* ちゃんと回っている */
        g->time[index] = 0.0f;
        g->moved[index] = 0.0f;
        return;
    }
    g->time[index] += dt;
    if (g->time[index] >= g->lost_s) {
        g->fault |= (uint8_t)(1u << index);
    }
}
