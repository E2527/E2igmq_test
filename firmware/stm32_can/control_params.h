/*
 * 速度の PID とスワーブの向きの制御の設定値を、通信で読み書きできるようにする一覧(params.h)
 * (HAL に依存しないので、ファームウェアでも PC のシミュレーション firmware/sim でも同じものを使う)
 *
 *   control_params_init(&table, &ctx);   ctx にモーター 2 個の PID と(スワーブなら)モジュールを入れる
 *   control_params_load(&ctx);           保存したゲインがあれば使う(ctx.storage を入れたとき)
 *   can_node_set_params(&table);         通信に渡す
 *   毎回 ctx.idle = モーターが止まっているか      保存は止まっているときだけ(フラッシュを書く間は制御が止まる)
 */
#ifndef CONTROL_PARAMS_H
#define CONTROL_PARAMS_H

#include <stdbool.h>
#include <stdint.h>

#include "encoder_guard.h"
#include "param_store.h"
#include "params.h"
#include "speed_pid.h"
#include "swerve_module.h"

#define CONTROL_FIRMWARE_MOTORS 1.0f    /* モーター 2 個の速度制御 */
#define CONTROL_FIRMWARE_SWERVE 2.0f    /* スワーブのモジュール */

typedef struct {
    speed_pid_t *pid[2];        /* 2 個のモーターの PID(同じ値にそろえる) */
    swerve_module_t *module;    /* スワーブのモジュール(なければ NULL) */
    bool *open_loop[2];         /* 2 個のモーターの「エンコーダを使わない」(なければ NULL) */
    encoder_guard_t *guard;     /* エンコーダの見張り(なければ NULL) */
    const param_storage_t *storage;     /* ゲインを保存する場所(なければ NULL。保存できない) */
    volatile bool idle;                 /* モーターが止まっているか(アプリが毎回入れる) */

    /* 中で使う(control_params_init / control_params_load が入れる) */
    const param_table_t *table;
    uint32_t defaults_crc;      /* 起動したときの(app_config.h の)値の CRC */
    uint32_t saved_crc;         /* 保存した値の CRC */
    bool has_saved;             /* 保存した値がある */
    float store_result;         /* 保存を頼まれたときの結果(返事で 1 回だけ返す。0 ならなし) */
} control_params_ctx_t;

/* ctx に合った一覧を table に作る(ctx は table を使う間、なくさないこと) */
void control_params_init(param_table_t *table, control_params_ctx_t *ctx);

/* 保存したゲインがあれば使う(control_params_init のあと、ゲインを app_config.h の値にしてから呼ぶ)。
 * param_store_load の結果を返す(使った数、PARAM_STORE_EMPTY / PARAM_STORE_STALE) */
int control_params_load(control_params_ctx_t *ctx);

#endif /* CONTROL_PARAMS_H */
