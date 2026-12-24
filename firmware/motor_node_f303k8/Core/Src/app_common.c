/*
 * どのアプリ(app.c / app_swerve.c)でも使う部分:
 *   モーター 2 個の準備、ゲインをフラッシュの最後のページに保存する読み書き、状態の LED
 */
#include "app_common.h"

#include <math.h>
#include <string.h>

#include "app_config.h"
#include "link.h"
#include "main.h"

/* リンカスクリプト(STM32F303K8Tx_FLASH.ld)の、ゲインの保存用のページ */
extern const uint8_t _param_store_start[];

/* モーター 1 個の設定(ピン・タイマー・向き・ゲイン)を入れて、回せる状態にする。
 * rev_tim が NULL なら PWM 1 本 + 方向ピン、そうでなければ前進 PWM + 後進 PWM */
static void setup_motor(motor_t *m, uint32_t pwm_channel, TIM_HandleTypeDef *rev_tim,
                        uint32_t rev_channel, GPIO_TypeDef *dir_port, uint16_t dir_pin,
                        TIM_HandleTypeDef *enc_tim, int8_t dir_sign, int8_t enc_sign)
{
    *m = (motor_t){
        .pwm_tim = &htim1,
        .pwm_channel = pwm_channel,
        .rev_tim = rev_tim,
        .rev_channel = rev_channel,
        .dir_port = dir_port,
        .dir_pin = dir_pin,
        .enc_tim = enc_tim,
        .enc_sign = enc_sign,
        .dir_sign = dir_sign,
        .pid = {.kp = APP_KP, .ki = APP_KI, .kff = APP_KFF, .max_duty = APP_MAX_DUTY},
        .open_loop = !APP_USE_ENCODER,
        .open_loop_max = APP_OPEN_LOOP_MAX_DUTY,
    };
    enc_speed_init(&m->speed, APP_COUNTS_PER_REV, APP_SPEED_FILTER);
    motor_start(m);
}

/* モーター 2 個を準備する(ピンとタイマーの割り当ては README の「ピンの割り当て」) */
void app_motors_init(motor_t motors[2])
{
#if APP_DRIVER_TWO_PWM
    /* モーター1: 前進 TIM1_CH1(PA8)/ 後進 TIM1_CH2(PA9)
     * モーター2: 前進 TIM1_CH3(PA10)/ 後進 TIM17_CH1(PA7) */
    setup_motor(&motors[0], TIM_CHANNEL_1, &htim1, TIM_CHANNEL_2, NULL, 0, &htim2,
                APP_MOTOR1_DIR_SIGN, APP_MOTOR1_ENC_SIGN);
    setup_motor(&motors[1], TIM_CHANNEL_3, &htim17, TIM_CHANNEL_1, NULL, 0, &htim3,
                APP_MOTOR2_DIR_SIGN, APP_MOTOR2_ENC_SIGN);
#else
    setup_motor(&motors[0], TIM_CHANNEL_1, NULL, 0, MOTOR1_DIR_GPIO_Port, MOTOR1_DIR_Pin, &htim2,
                APP_MOTOR1_DIR_SIGN, APP_MOTOR1_ENC_SIGN);
    setup_motor(&motors[1], TIM_CHANNEL_2, NULL, 0, MOTOR2_DIR_GPIO_Port, MOTOR2_DIR_Pin, &htim3,
                APP_MOTOR2_DIR_SIGN, APP_MOTOR2_ENC_SIGN);
#endif
}

/* ---- ゲインの保存(Flash の最後のページ) ---- */

static motor_t *s_store_motors;

/* 保存用のページの中身(フラッシュはそのまま読める) */
static const uint8_t *store_read(void *ctx)
{
    (void)ctx;
    return _param_store_start;
}

/* 保存用のページを消す(消すと全部 0xFF になる)。0 = 成功、-1 = 失敗 */
static int store_erase(void *ctx)
{
    (void)ctx;
    FLASH_EraseInitTypeDef erase = {
        .TypeErase = FLASH_TYPEERASE_PAGES,
        .PageAddress = (uint32_t)_param_store_start,
        .NbPages = 1,
    };
    uint32_t bad_page = 0;
    HAL_FLASH_Unlock();
    HAL_StatusTypeDef status = HAL_FLASHEx_Erase(&erase, &bad_page);
    HAL_FLASH_Lock();
    return status == HAL_OK ? 0 : -1;
}

/* ページを消してから、4 バイトずつ書く。0 = 成功、-1 = 失敗 */
static int store_write(void *ctx, const uint8_t *data, uint32_t len)
{
    /* 書いている間は(Flash から命令を読めないので)制御が止まる。止まる前に力を抜いておく */
    for (int i = 0; s_store_motors != NULL && i < 2; i++) {
        motor_set_duty(&s_store_motors[i], 0.0f);
    }
    if (store_erase(ctx) != 0) {
        return -1;
    }
    HAL_StatusTypeDef status = HAL_OK;
    HAL_FLASH_Unlock();
    for (uint32_t i = 0; i < len && status == HAL_OK; i += 4u) {
        uint32_t word = 0xFFFFFFFFu;
        memcpy(&word, &data[i], len - i < 4u ? len - i : 4u);
        status = HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, (uint32_t)_param_store_start + i, word);
    }
    HAL_FLASH_Lock();
    if (status != HAL_OK || memcmp(_param_store_start, data, len) != 0) {    /* 書けたか読んで確かめる */
        return -1;
    }
    return 0;
}

static const param_storage_t k_flash_storage = {store_read, store_write, store_erase, NULL};

/* フラッシュに保存する口を返す(書く前に力を抜くモーターも覚えておく) */
const param_storage_t *app_param_storage(motor_t motors[2])
{
    s_store_motors = motors;
    return &k_flash_storage;
}

/* 2 個とも止まっていれば true(回っている間は、フラッシュに書かない) */
bool app_motors_idle(float speed1, float speed2)
{
    return fabsf(speed1) < APP_STORE_IDLE_SPEED && fabsf(speed2) < APP_STORE_IDLE_SPEED;
}

/* 基板の LED: 指令が届いていればゆっくり(0.5 秒)、届いていなければ速く(0.1 秒)点滅 */
void app_status_led(uint32_t now, bool running)
{
    static uint32_t s_last_toggle;
    uint32_t half_period = running ? 500u : 100u;
    if (now - s_last_toggle >= half_period) {
        s_last_toggle = now;
        HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
    }
}

void app_guard_update(encoder_guard_t *guard, const motor_t motors[2], float dt)
{
    for (int i = 0; i < 2; i++) {
        encoder_guard_update(guard, i, motors[i].duty, motors[i].pid.max_duty,
                             motors[i].speed.speed, motors[i].delta, dt);
    }
}

void app_send_state(const encoder_guard_t *guard, const float state[2])
{
    if (guard->fault != 0u) {
        /* エンコーダの値は信じられないので、NaN にする。Pi の足回りは NaN を「状態が届いていない」と
         * みなして、ほかのモジュールも止める(1 つだけ止まると、ロボットが勝手に曲がるため) */
        const float broken[2] = {NAN, (float)guard->fault};
        link_set_state(broken, 2);
        return;
    }
    link_set_state(state, 2);
}

void app_fault_led(uint32_t now)
{
    uint32_t phase = now % 1000u;
    bool on = phase < 100u || (phase >= 200u && phase < 300u);
    HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}
