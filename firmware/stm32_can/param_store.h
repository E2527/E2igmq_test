/*
 * ゲインを、電源を切っても消えない場所(STM32 のフラッシュ)に保存する形(HAL に依存しないので PC でもテストできる)
 *
 * 保存するのは、通信で書ける番号のうち、PARAM_ID_ANGLE より小さいもの(速度の PID、向きのゲイン)。
 * 今の向き(PARAM_ID_ANGLE)と保存の番号(PARAM_ID_STORE)は保存しない。
 *
 * 保存する中身(32 ビットの数の並び。リトルエンディアン):
 *   [0]           PARAM_STORE_MAGIC
 *   [1]           保存したときの app_config.h の値の CRC
 *                 (app_config.h を書き換えて書き込み直したら、保存した値は使わずに app_config.h の値にする)
 *   [2]           値の数 n
 *   [3 .. 3+2n)   (番号, float の値) × n
 *   [3+2n]        ここまでの CRC-32
 *
 * 読み込むとき、その基板にない番号や範囲の外の値は使わない(ファームウェアを変えても壊れない)。
 */
#ifndef PARAM_STORE_H
#define PARAM_STORE_H

#include <stdint.h>

#include "params.h"

#define PARAM_STORE_MAGIC 0x31475250u      /* "PRG1" */
#define PARAM_STORE_MAX 16u                /* 保存できる値の数 */
#define PARAM_STORE_BYTES ((4u + 2u * PARAM_STORE_MAX) * 4u)

/* param_store_load の結果(0 以上なら、使った値の数) */
#define PARAM_STORE_EMPTY (-1)      /* 何も保存していない、または壊れている */
#define PARAM_STORE_STALE (-2)      /* 保存したあとに app_config.h が変わった */

/* 保存する場所(フラッシュ。PC のテストやシミュレーションでは RAM で真似する) */
typedef struct {
    const uint8_t *(*read)(void *ctx);                      /* 保存場所の先頭(PARAM_STORE_BYTES バイト) */
    int (*write)(void *ctx, const uint8_t *data, uint32_t len);  /* 消してから書く。0 = 成功 */
    int (*erase)(void *ctx);                                /* 消す。0 = 成功 */
    void *ctx;                                              /* 上の関数に渡す(基板が何枚もあるシミュレーション用) */
} param_storage_t;

/* その番号を保存するか */
int param_store_keeps(const param_entry_t *e);

uint32_t param_store_crc32(const uint8_t *data, uint32_t len);

/* 保存する値(今の値)の CRC。起動したとき(app_config.h の値)に呼ぶと、保存のときの [1] になる */
uint32_t param_store_values_crc(const param_table_t *table);

/* 今の値を buf に詰める。詰めたバイト数を返す(入らなければ 0) */
uint32_t param_store_pack(const param_table_t *table, uint32_t defaults_crc, uint8_t *buf,
                          uint32_t size);

/* buf の値を使う。使った値の数か、PARAM_STORE_EMPTY / PARAM_STORE_STALE を返す */
int param_store_load(const param_table_t *table, uint32_t defaults_crc, const uint8_t *buf,
                     uint32_t size);

#endif /* PARAM_STORE_H */
