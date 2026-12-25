/*
 * 基板ごと・モーターごとに変える設定はここにまとめる
 */
#ifndef APP_CONFIG_H
#define APP_CONFIG_H

/* この基板の ID(1〜255)。基板ごとに変える。Pi の bridge.yaml の device_ids と合わせる */
#ifndef APP_NODE_ID
#define APP_NODE_ID 1
#endif

/* 通信の線: 0 = CAN、1 = USB シリアル(USART2)。make LINK=uart で 1 になる */
#ifndef APP_LINK_UART
#define APP_LINK_UART 0
#endif

/* 指令がこの時間 [ms] 以上届かなければモーターを止める */
#define APP_COMMAND_TIMEOUT_MS 100u

/* ホイール 1 回転あたりのエンコーダのカウント数 = エンコーダの分解能(PPR)× 4 逓倍 × 減速比
 * 例: 12 PPR、減速比 30 → 12 × 4 × 30 = 1440
 * 今の値は、スワーブのモーター(RS-555VC-5524、減速比 1:72)の後ろの軸に AMT103-V を付けて、
 * 基板のスイッチを 512 PPR にしたとき: 512 × 4 × 72 = 147456。
 * スイッチは出荷のとき 2048 になっているので、必ず 512 に変える(2048 のままだと毎分 7500 回転までで、
 * モーターの無負荷 約 9070 回転に足りない。512 なら 15000 回転まで。README の「AMT103-V をつなぐ」) */
#define APP_COUNTS_PER_REV 147456.0f

/* 速度のローパスフィルタ(0〜1。小さいほどなめらかだが遅れる) */
#define APP_SPEED_FILTER 0.2f

/* 速度制御のゲイン(README の「動かし始めるときの順番」で調整する)
 * KFF = 1 / (デューティ比 1.0 のときの速度 [rad/s])
 * ゲインは、ロボットコンソールの「調整」タブで、書き込み直さずに試せる。「STM32 に保存」を押すと
 * フラッシュに保存して、次の起動からもその値を使う(ここの値を書き換えて書き込み直すと、ここの値にもどる)
 * 今の KFF は、マブチ RS-555VC-5524(減速比 1:72)を 12 V で回したときの無負荷の速さ、約 13 rad/s
 * (約 126 rpm)から決めた。カタログの値なので、実機で「調整」タブを使って合わせる */
#define APP_KFF (1.0f / 13.0f)
#define APP_KP 0.02f
#define APP_KI 0.5f
#define APP_MAX_DUTY 0.95f

/* ゲインの保存は、2 個のモーターがこの速さ [rad/s] より遅いとき(止まっているとき)だけする
 * (フラッシュを書く 20〜40 ms の間は、制御が止まるため) */
#define APP_STORE_IDLE_SPEED 0.5f

/* エンコーダを使うか: 1 = 使う(速さを測って PID で合わせる)、0 = 使わない。make ENCODER=0 で 0 になる。
 * 使わないときは、目標の速さから見込み(APP_KFF)だけで出力を決める。Pi に返す速さと向きも見込みの値なので、
 * 本当の動きとはだんだんずれる(モーターとドライバーの確認用。走らせるのには使わない)。
 * ロボットコンソールの「調整」タブでも、止まっているときに変えられる */
#ifndef APP_USE_ENCODER
#define APP_USE_ENCODER 1
#endif
/* エンコーダを使わないときのデューティ比の上限(測れないので、小さくしておく) */
#define APP_OPEN_LOOP_MAX_DUTY 0.3f

/* 強く回そうとしているのに、エンコーダで「回った」と測れない時間がこれだけ [ms] 続いたら、2 個とも止める
 * (線が抜けると、PID が出力を上限まで上げ続けるため。encoder_guard.h)。0 で見張らない。
 * 短くすると早く止まるが、重いものを動かし始めるときに、まちがって止まりやすくなる */
#define APP_ENCODER_LOST_MS 500

/* モータードライバーの入力の形(README の「ピンの割り当て」)
 *   1 = 前進 PWM + 後進 PWM(チームの自作ドライバー。1 枚でモーター 1 個)
 *   0 = PWM 1 本 + 方向ピン(DIR / PHASE)
 * make DRIVER=dir なら 0、make DRIVER=pwm2 なら 1 になる(書かなければ、ここの値) */
#ifndef APP_DRIVER_TWO_PWM
#define APP_DRIVER_TWO_PWM 1
#endif

/* 回る向き・数える向きが逆なら -1 にする */
#define APP_MOTOR1_DIR_SIGN 1
#define APP_MOTOR1_ENC_SIGN 1
#define APP_MOTOR2_DIR_SIGN 1
#define APP_MOTOR2_ENC_SIGN 1

/* 1 にすると、CAN を使わずに起動時から目標速度 APP_TEST_SPEED [rad/s] で回す(配線の確認用) */
#ifndef APP_TEST_MODE
#define APP_TEST_MODE 0
#endif
#define APP_TEST_SPEED 5.0f

/* ---- スワーブのモジュール(make APP=swerve)。機構に合わせて書き換える ----
 * モーターの速さと回転は「差動ギアに入る軸」で測る。APP_COUNTS_PER_REV は、この軸 1 回転あたりの
 * エンコーダのカウント数にする(モーターの軸ではなく、減速したあとの軸)。
 * 符号が逆(向きが反対に回る、タイヤが後ろに転がる)なら、その比をマイナスにする。
 * 今の値は 3 輪の足回りの CAD から求めた: モーター側 40 歯 → リングギアの外側 60 歯(上下 2 枚)、
 * リングギアの内側のかさ歯車 80 歯 → タイヤの軸のかさ歯車 17 歯。
 *   STEER = 40/60 = 0.6667、WHEEL = 40/60 × 80/17 = 3.1373(符号は実機で確かめる)
 * モーターはマブチ RS-555VC-5524 + 減速比 1:72 のギアヘッド(電池は 12 V)。減速したあとの軸が
 * 40 歯の歯車を回す。12 V での無負荷の最高速は約 13 rad/s なので、上限は少し下の 11 rad/s にする
 * (電池が減ったときや、PID が速さを足す分の余裕)。APP_COUNTS_PER_REV はエンコーダを変えたら直す */
#define APP_SWERVE_STEER_RATIO 0.6667f      /* 2 個が同じ向きに 1 rad 回ると、モジュールが何 rad 回るか */
#define APP_SWERVE_WHEEL_RATIO 3.1373f      /* 2 個が逆向きに 1 rad ずつ回ると、タイヤが何 rad 回るか */
#define APP_SWERVE_COUPLING 0.0f            /* モジュールだけが 1 rad 回ると、タイヤが何 rad 回るか */
#define APP_SWERVE_ANGLE_KP 8.0f            /* 向きのずれ 1 rad → 向きを変える速さ 8 rad/s */
#define APP_SWERVE_ANGLE_KD 0.0f            /* ブレーキ: 向きの変わる速さの差にかける(行き過ぎるとき 0.1〜0.5) */
#define APP_SWERVE_ANGLE_FF 1.0f            /* 目標の向きの変わる速さを先に足す割合(0〜1。遅れるとき 1) */
#define APP_SWERVE_MAX_STEER_RATE 6.0f      /* 向きを変える最大の速さ [rad/s] */
#define APP_SWERVE_MAX_MOTOR_SPEED 11.0f    /* モーター 1 個の最大の速さ [rad/s](無負荷の最高速より少し下) */
#define APP_SWERVE_TEST_WHEEL_SPEED 3.0f    /* TEST_MODE で前に転がす速さ [rad/s] */

#endif /* APP_CONFIG_H */
