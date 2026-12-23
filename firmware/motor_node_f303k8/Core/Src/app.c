/*
 * アプリケーション本体: CAN(または USB シリアル)の指令でモーター 2 個を速度制御する
 *
 *   通信は make のときに選ぶ: make → CAN(can_node.c)、make LINK=uart → USB シリアル(uart_node.c)
 *
 *   1 ms ごと   … エンコーダで速度を測り、PID でデューティ比を決める(motor.c)
 *   10 ms ごと  … 実際の速度を Pi に送る
 *
 * 状態 LED(PB3、Nucleo の LD3):
 *   ゆっくり点滅(1 秒周期)  … 指令を受け取って制御中
 *   速く点滅(0.2 秒周期)   … 指令が届いていない(止まっている)
 *   短く 2 回光って休む     … エンコーダが動かないので止めている(encoder_guard.h)
 *   とても速い点滅         … Error_Handler(初期化の失敗など)
 */
#include "app.h"

#include <math.h>
#include <stdbool.h>

#include "app_common.h"
#include "app_config.h"
#include "control_params.h"
#include "link.h"
#include "main.h"
#include "motor.h"

static motor_t s_motors[2];
static encoder_guard_t s_guard;     /* エンコーダの線が抜けたら止める */
static control_params_ctx_t s_params_ctx;
static param_table_t s_params;      /* ゲインを通信で読み書きする(ロボットコンソールの「調整」タブ) */
static uint32_t s_last_tick;
static bool s_running;

/* 起動のときに 1 回: モーター・通信・設定値を準備する */
void app_init(void)
{
    app_motors_init(s_motors);
    encoder_guard_init(&s_guard, APP_ENCODER_LOST_MS / 1000.0f);
    if (link_init() != HAL_OK) {
        Error_Handler();
    }
    s_params_ctx = (control_params_ctx_t){.pid = {&s_motors[0].pid, &s_motors[1].pid}, .module = NULL,
                                          .open_loop = {&s_motors[0].open_loop, &s_motors[1].open_loop},
                                          .guard = &s_guard,
                                          .idle = true,     /* 起動したときは止まっている */
                                          .storage = app_param_storage(s_motors)};
    control_params_init(&s_params, &s_params_ctx);
    control_params_load(&s_params_ctx);    /* 「調整」タブで保存したゲインがあれば使う */
    link_set_params(&s_params);
    s_last_tick = HAL_GetTick();
}

/* main の while から何度も呼ぶ。1 ms たつごとに 1 回、制御を進める */
void app_loop(void)
{
    uint32_t now = HAL_GetTick();
    if (now != s_last_tick) {
        float dt = (float)(now - s_last_tick) / 1000.0f;
        s_last_tick = now;

        float target[2] = {0.0f, 0.0f};
#if APP_TEST_MODE
        target[0] = APP_TEST_SPEED;
        target[1] = APP_TEST_SPEED;
        s_running = true;
#else
        s_running = link_get_command(target, 2, APP_COMMAND_TIMEOUT_MS) == 2
                    && isfinite(target[0]) && isfinite(target[1]);   /* NaN / inf は止まる */
#endif
        if (s_guard.fault != 0u) {      /* 片方だけ止めると勝手に曲がるので、2 個とも止める */
            s_running = false;
        }
        float speed[2];
        for (int i = 0; i < 2; i++) {
            speed[i] = motor_update(&s_motors[i], target[i], s_running, dt);
        }
        app_guard_update(&s_guard, s_motors, dt);
        s_params_ctx.idle = app_motors_idle(speed[0], speed[1]);
        app_send_state(&s_guard, speed);
        if (s_guard.fault != 0u) {
            app_fault_led(now);
        } else {
            app_status_led(now, s_running);
        }
    }
    link_update();
}
