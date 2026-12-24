/*
 * 通信で読み書きできる設定値の一覧(番号 → 読む関数・書く関数・範囲)。
 * 2 モーター基板とスワーブ基板で一覧が違う(スワーブには向きの制御のゲインが増える)
 */
#include "control_params.h"

#include <stddef.h>

#define CTX(p) ((control_params_ctx_t *)(p))

/* どちらのファームウェアか(Pi 側が、使える番号を知るのに使う。読むだけ) */
static float get_firmware(void *ctx)
{
    return CTX(ctx)->module != NULL ? CONTROL_FIRMWARE_SWERVE : CONTROL_FIRMWARE_MOTORS;
}

/* 速度の PID: 1 個目のモーターの値を読み、2 個とも同じ値にする */
#define PID_PARAM(name)                                         \
    static float get_##name(void *ctx)                          \
    {                                                           \
        return CTX(ctx)->pid[0]->name;                          \
    }                                                           \
    static void set_##name(void *ctx, float v)                  \
    {                                                           \
        CTX(ctx)->pid[0]->name = v;                             \
        CTX(ctx)->pid[1]->name = v;                             \
    }
PID_PARAM(kp)
PID_PARAM(ki)
PID_PARAM(kff)
PID_PARAM(max_duty)

/* スワーブの向きの制御 */
#define SWERVE_PARAM(name)                                      \
    static float get_##name(void *ctx)                          \
    {                                                           \
        return CTX(ctx)->module->cfg.name;                      \
    }                                                           \
    static void set_##name(void *ctx, float v)                  \
    {                                                           \
        CTX(ctx)->module->cfg.name = v;                         \
    }
SWERVE_PARAM(angle_kp)
SWERVE_PARAM(angle_kd)
SWERVE_PARAM(angle_ff)
SWERVE_PARAM(max_steer_rate)

/* ゲインの保存(param_store.h) */
static float get_store(void *ctx)
{
    control_params_ctx_t *c = CTX(ctx);
    if (c->store_result != 0.0f) {             /* 保存を頼まれた直後の返事: 失敗の理由 */
        float result = c->store_result;
        c->store_result = 0.0f;
        return result;
    }
    if (c->storage == NULL) {
        return PARAM_STORE_NONE;
    }
    uint32_t now = param_store_values_crc(c->table);
    if (c->has_saved) {
        return now == c->saved_crc ? PARAM_STORE_SAVED : PARAM_STORE_CHANGED;
    }
    return now == c->defaults_crc ? PARAM_STORE_DEFAULTS : PARAM_STORE_CHANGED;
}

/* 1 を書く → 今のゲインをフラッシュに保存 / 0 を書く → 保存を消す(次の起動から app_config.h の値) */
static void set_store(void *ctx, float v)
{
    control_params_ctx_t *c = CTX(ctx);
    if (c->storage == NULL) {
        c->store_result = PARAM_STORE_NONE;
        return;
    }
    if (!c->idle) {                             /* 書く間は制御が止まるので、回っているときは書かない */
        c->store_result = PARAM_STORE_BUSY;
        return;
    }
    if (v >= 0.5f) {
        uint8_t buf[PARAM_STORE_BYTES];
        uint32_t len = param_store_pack(c->table, c->defaults_crc, buf, sizeof(buf));
        if (len == 0u || c->storage->write(c->storage->ctx, buf, len) != 0) {
            c->store_result = PARAM_STORE_FAILED;
            return;
        }
        c->has_saved = true;
        c->saved_crc = param_store_values_crc(c->table);
    } else {
        if (c->storage->erase(c->storage->ctx) != 0) {
            c->store_result = PARAM_STORE_FAILED;
            return;
        }
        c->has_saved = false;
    }
}

/* スワーブの向き(rad)。書くと、その向きに回す(調整・テスト用。保存はしない) */
static float get_angle(void *ctx)
{
    return CTX(ctx)->module->angle;
}

static void set_angle(void *ctx, float v)
{
    swerve_set_angle(CTX(ctx)->module, v);
}

/* エンコーダを使うか(1 / 0)。回っている途中で変えると急に速さが変わるので、止まっているときだけ変える
 * (変えられなかったときは、返事の「今の値」が前のままになる) */
static float get_use_encoder(void *ctx)
{
    control_params_ctx_t *c = CTX(ctx);
    return c->open_loop[0] != NULL && *c->open_loop[0] ? 0.0f : 1.0f;
}

static void set_use_encoder(void *ctx, float v)
{
    control_params_ctx_t *c = CTX(ctx);
    for (int i = 0; i < 2 && c->idle; i++) {
        if (c->open_loop[i] != NULL) {
            *c->open_loop[i] = v < 0.5f;
        }
    }
}

/* エンコーダの故障で止めたモーター。0 を書くと、故障を消してまた動けるようにする(線を直してから) */
static float get_fault(void *ctx)
{
    return CTX(ctx)->guard != NULL ? (float)CTX(ctx)->guard->fault : 0.0f;
}

static void set_fault(void *ctx, float v)
{
    (void)v;                                    /* 範囲が 0〜0 なので、いつも 0 */
    if (CTX(ctx)->guard != NULL) {
        encoder_guard_clear(CTX(ctx)->guard);
    }
}

/* 番号、下限、上限。上限は「まちがえて大きな数を送っても暴れない」くらいにしてある */
#define MOTOR_ENTRIES                                                           \
    {PARAM_ID_FIRMWARE, 0.0f, 0.0f, get_firmware, NULL},                        \
    {PARAM_ID_SPEED_KP, 0.0f, 5.0f, get_kp, set_kp},                            \
    {PARAM_ID_SPEED_KI, 0.0f, 50.0f, get_ki, set_ki},                           \
    {PARAM_ID_SPEED_KFF, 0.0f, 1.0f, get_kff, set_kff},                         \
    {PARAM_ID_MAX_DUTY, 0.0f, 1.0f, get_max_duty, set_max_duty},                \
    {PARAM_ID_USE_ENCODER, 0.0f, 1.0f, get_use_encoder, set_use_encoder},       \
    {PARAM_ID_FAULT, 0.0f, 0.0f, get_fault, set_fault},                         \
    {PARAM_ID_STORE, 0.0f, 1.0f, get_store, set_store}

static const param_entry_t k_motor_entries[] = {MOTOR_ENTRIES};

static const param_entry_t k_swerve_entries[] = {
    MOTOR_ENTRIES,
    {PARAM_ID_ANGLE_KP, 0.0f, 100.0f, get_angle_kp, set_angle_kp},
    {PARAM_ID_ANGLE_KD, 0.0f, 10.0f, get_angle_kd, set_angle_kd},
    {PARAM_ID_ANGLE_FF, 0.0f, 2.0f, get_angle_ff, set_angle_ff},
    {PARAM_ID_MAX_STEER_RATE, 0.0f, 50.0f, get_max_steer_rate, set_max_steer_rate},
    {PARAM_ID_ANGLE, -3.2f, 3.2f, get_angle, set_angle},
};

/* 基板に合わせて一覧を選ぶ(module があればスワーブ) */
void control_params_init(param_table_t *table, control_params_ctx_t *ctx)
{
    table->ctx = ctx;
    ctx->table = table;
    if (ctx->module != NULL) {
        table->entries = k_swerve_entries;
        table->count = (uint8_t)(sizeof(k_swerve_entries) / sizeof(k_swerve_entries[0]));
    } else {
        table->entries = k_motor_entries;
        table->count = (uint8_t)(sizeof(k_motor_entries) / sizeof(k_motor_entries[0]));
    }
}

/* 起動のときに 1 回: フラッシュに保存したゲインがあれば読み込む(結果は param_store_load と同じ) */
int control_params_load(control_params_ctx_t *ctx)
{
    ctx->defaults_crc = param_store_values_crc(ctx->table);
    ctx->has_saved = false;
    ctx->store_result = 0.0f;
    if (ctx->storage == NULL) {
        return PARAM_STORE_EMPTY;
    }
    int used = param_store_load(ctx->table, ctx->defaults_crc, ctx->storage->read(ctx->storage->ctx),
                                PARAM_STORE_BYTES);
    if (used >= 0) {
        ctx->has_saved = true;
        ctx->saved_crc = param_store_values_crc(ctx->table);
    }
    return used;
}
