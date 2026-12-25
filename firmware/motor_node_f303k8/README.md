# STM32F303K8 モーター制御ノード

Nucleo-F303K8(STM32F303K8)用の、そのままビルドして書き込めるプロジェクトです。CAN(または USB シリアル)で Pi / PC の `stm_bridge` から目標速度を受け取り、エンコーダ付き DC モーター 2 個を PID で速度制御して、実際の速度を返します。

- 通信と制御の中身は `../stm32_can/`(`can_node`、`motor`、`speed_pid`)を使います。
- ST の HAL と CMSIS は `../lib/` に git サブモジュールとして入っています。
- CubeMX が生成するのと同じ形で初期化を書いてあるので、CubeIDE なしで `make` だけでビルドできます。

## ピンの割り当て

| 機能 | ピン | Nucleo-F303K8 | つなぐ先 |
|---|---|---|---|
| CAN_RX / CAN_TX | PA11 / PA12 | D10 / D2 | CAN トランシーバーの R / D |
| モーター1 前進 PWM | PA8 | D9 | モータードライバー1 の前進の入力 |
| モーター1 後進 PWM | PA9 | D1 | モータードライバー1 の後進の入力 |
| モーター2 前進 PWM | PA10 | D0 | モータードライバー2 の前進の入力 |
| モーター2 後進 PWM | PA7 | A6 | モータードライバー2 の後進の入力(TIM17。TIM1 の 4 本目の PA11 は CAN と重なるため) |
| エンコーダ1 A / B | PA0 / PA1 | A0 / A1 | エンコーダ1 |
| エンコーダ2 A / B | PB4 / PB5 | D12 / D11 | エンコーダ2 |
| 状態 LED | PB3 | D13(LD3、基板上の緑 LED) | — |
| 外付け LED | PA4 | A3 | `make APP=led` のときに点滅させる LED |
| USB シリアル TX / RX | PA2 / PA15 | (基板の中で ST-LINK につながっている) | `make LINK=uart` のときの通信 |

- Nucleo の表記(D9 など)は、念のため UM1956(Nucleo-32 のユーザーマニュアル)のピン配置図で確認してください。
- 足回りのエンコーダは **AMT103-V** を使う方針です([AMT103-V をつなぐ](#amt103-v-をつなぐ))。
- エンコーダの入力は内部でプルアップしています。5 V 出力のエンコーダは、つなぐ前にピンが 5 V に耐えられるか(データシートの FT)確認するか、レベル変換を入れてください。
- PWM は 20 kHz です。モータードライバーは、チームの自作ドライバーと同じ「前進 PWM + 後進 PWM」(1 枚でモーター 1 個、信号は 3.3 V)を想定しています。
  - 回したい向きの PWM だけを出し、反対側は 0 にします。向きが変わるときは 1 ms だけ両方 0 にしてから切り替えます(両方が同時にオンになって、H ブリッジがショートしないように)。
  - STM32 が起動するまでの間、ピンはどこにもつながっていない状態です。ドライバーの入力に 10kΩ くらいのプルダウン(GND への抵抗)を付けると、電源を入れた瞬間に勝手に回りません。
- 「PWM 1 本 + 方向ピン」のドライバーを使うときは、`make DRIVER=dir` でビルドします(`build/…-dir/` にできます)。そのときのピンは次のとおりです。

  | 機能 | ピン | Nucleo-F303K8 | つなぐ先 |
  |---|---|---|---|
  | モーター1 PWM / 方向 | PA8 / PB0 | D9 / D3 | モータードライバー1 の PWM / DIR(PHASE) |
  | モーター2 PWM / 方向 | PA9 / PB1 | D1 / D6 | モータードライバー2 の PWM / DIR(PHASE) |

## ビルド

最初に一度だけ、HAL(サブモジュール)を取ってきます(WSL で、リポジトリの一番上で)。

```bash
cd ~/e2igmq_test
git submodule update --init
```

ビルドは dev コンテナの中で行います(ARM 用のコンパイラが入っています)。

```bash
docker exec -it ros_dev bash
cd /root/firmware/motor_node_f303k8
make -j4                  # ID 1 の基板用 → build/node1/motor_node.elf(.hex、.bin も)
make NODE_ID=2 -j4        # ID 2 の基板用 → build/node2/
make TEST_MODE=1 -j4      # CAN なしで回る配線確認用 → build/node1-test/
make LINK=uart -j4        # CAN の代わりに USB シリアルで通信 → build/node1-uart/
make LINK=uart APP=led -j4  # 送った値で LED を点滅させるデモ → build/node1-uart-led/
make APP=swerve LINK=uart NODE_ID=1 -j4  # スワーブのモジュール(前)。USB シリアル → build/node1-uart-swerve/
make APP=swerve LINK=uart NODE_ID=1 ENCODER=0 -j4  # エンコーダを使わない → build/node1-uart-swerve-noenc/
```

最後に Flash と RAM の使用量が表示されます(Flash 約 14〜24 KB / 62 KB、RAM 約 2 KB / 12 KB。Flash の最後の 2 KB(`PARAMS`)は、ゲインの保存用に空けてある)。

## 書き込み

Windows の **STM32CubeProgrammer** を使います(CubeIDE を入れていれば一緒に入っています)。

1. Nucleo を USB で PC につなぎます。
2. CubeProgrammer の右上で「ST-LINK」を選び、**Connect** を押します。
3. 左の「Erasing & programming」で、ファイルに次を指定します(エクスプローラーのアドレス欄に貼り付けて開けます)。
   ```
   \\wsl$\Ubuntu\home\souta\e2igmq_test\firmware\motor_node_f303k8\build\node1\motor_node.elf
   ```
4. **Start Programming** を押します。終わったら Disconnect して、Nucleo のリセットボタンを押します。

### コンテナの中から書き込む(`make flash`)

dev コンテナには openocd が入っているので、Nucleo が USB で見えていれば(Linux の PC ならそのまま、WSL なら usbipd で attach したあと)、ビルドと書き込みを 1 行でできます。CubeProgrammer も detach もいりません。

```bash
make LINK=uart APP=led flash      # ビルドして書き込む(ビルドの指定は make と同じ)
```

最後に `** Verified OK **` と出れば成功です。`Error: open failed` は ST-LINK が見えていない(USB をつなぐ / attach する)、消去や書き込みに失敗するときは `make flash OPENOCD_RESET=connect_assert_srst`(リセットしながらつなぐ)を試します。

- **Pi と USB ケーブルでつなぐなら、`LINK=uart` を必ず付けます**(例:`make APP=swerve LINK=uart NODE_ID=1 flash`)。付けないと CAN 用のプログラムになり、USB には何も送りません(Pi の `stm_bridge` のログが `stm1: 0` のまま)。
- ビルドの名前は、付けた指定でフォルダが分かれます(`build/node1-uart-swerve/` など)。

### ファイルをコピーして書き込む(`make flash` で書き込めないとき)

Nucleo を PC につなぐと、**USB メモリのようなドライブ**(`NODE_F303K8`)として見えます。ここに `.bin` をコピーするだけで書き込めます(ST-LINK が自分で書き込む。openocd は使わない)。

`make flash` が `Error: error writing to flash at address 0x08000000` で失敗したことがあり(フラッシュを全部消しても同じ)、このやり方では書き込めました。

```bash
# PC(Fedora)のホストで。ビルドは今までどおり(make ... -j4 か、失敗した make ... flash のビルド分がそのまま使える)
udisksctl mount -b /dev/sdX            # ドライブが開いていなければマウントする(sdX は lsblk で NODE_F303K8 のもの)
cp ~/e2igmq_test/firmware/motor_node_f303k8/build/node1-uart-swerve/motor_node.bin /run/media/$USER/NODE_F303K8/
```

- コピーすると LD1 が点滅して書き込みます。**終わるまで USB を抜かない**。終わるとドライブが一度消えて、また出てきます。
- 成功すると LD3 が点滅します([LED の意味](#led-の意味))。失敗するとドライブに `FAIL.TXT` ができるので、中身を見ます。
- `.bin` は、作ったフォルダ(`build/node1-uart-swerve/` など)のものを選びます。ちがう ID や CAN 用のものをコピーしないように気をつけます。

## USB シリアルで PC とつなぐ(CAN の部品がないとき)

Nucleo の USB には ST-LINK が入っていて、書き込みだけでなく USB シリアル(仮想 COM ポート)にもなります。STM32 の USART2(PA2 / PA15)がこれにつながっているので、**USB ケーブル 1 本で**、CAN と同じ中身の通信ができます。

```
PC(WSL の dev コンテナ)── USB ──▶ ST-LINK(/dev/ttyACM0)── USART2 ──▶ STM32
```

1. **USB シリアル版を書き込む**:`make LINK=uart -j4` でビルドし、`build/node1-uart/motor_node.elf` を CubeProgrammer で書き込みます。LD3 が速く点滅(指令待ち)すれば OK です。
2. **Windows の USB を WSL に渡す**(usbipd-win。Windows の PowerShell で)
   ```powershell
   winget install usbipd                # 初回だけ。インストール後に PowerShell を開き直す
   usbipd list                                      # 「ST-Link」(0483:374b)の行があるか確認
   usbipd bind --hardware-id 0483:374b              # 初回だけ。管理者の PowerShell で
   usbipd attach --wsl --hardware-id 0483:374b      # 挿し直すたびに実行(WSL を開いておく)
   ```
   - BUSID(`1-4` など)で指定してもよいですが、ST-LINK はつなぎ直すと番号が変わり「There is no device with busid」になることがあるので、ID(`0483:374b`)で指定するほうが確実です。
   - `usbipd list` の ST-Link の行が `Attached` になり、WSL で `ls /dev/ttyACM*` を実行して `/dev/ttyACM0` が出れば OK です。
3. **dev コンテナでブリッジを起動する**(dev コンテナは `/dev` を共有しているので、そのまま見えます)
   ```bash
   ros2 run stm_bridge bridge --ros-args -p can_interface:=serial:/dev/ttyACM0
   ```
   `can_interface:=` の `=` を忘れると「Couldn't parse parameter override rule」になります。5 秒ごとに `状態の受信数(5 秒間) stm1: 500` と出れば、STM からの状態が 100 Hz で届いています(0 なら USB シリアル版が書き込まれていない)。

   別のターミナルで指令を送ると、LD3 が「ゆっくり点滅」に変わり、`stm1/state` に速度が返ってきます。
   ```bash
   ros2 topic pub -r 20 stm1/command std_msgs/msg/Float32MultiArray "{data: [1.0, 1.0]}"
   ros2 topic echo stm1/state
   ```

**注意**:USB を WSL に渡している間は、Windows の CubeProgrammer から ST-LINK が見えません。書き込むときは、先に PowerShell で `usbipd detach --hardware-id 0483:374b` を実行します。

## LED デモ:送った値で LED を点滅させる(`make APP=led`)

モーターの代わりに、ROS 2 から送った値 [Hz] の速さで、外付けの LED を点滅させます。通信を試すのにちょうどよいデモです。

**配線**:`A3(PA4)── 330 Ω の抵抗 ── LED の長い足(+)`、`LED の短い足(−)── GND`

1. `make LINK=uart APP=led -j4` でビルドし、`build/node1-uart-led/motor_node.elf` を書き込みます(書き込む前に `usbipd detach`、終わったら `usbipd attach`)。
2. ブリッジを起動します(USB シリアルのときと同じ)。
3. 別のターミナルで、点滅の速さ [Hz] を送ります。
   ```bash
   ros2 topic pub -r 10 stm1/command std_msgs/msg/Float32MultiArray "{data: [2.0]}"   # 1 秒に 2 回
   ros2 topic pub -r 10 stm1/command std_msgs/msg/Float32MultiArray "{data: [10.0]}"  # 速く
   ros2 topic pub -r 10 stm1/command std_msgs/msg/Float32MultiArray "{data: [0.0]}"   # 消灯
   ```
   - 0 以下で消灯、50 Hz より大きい値は 50 Hz になります。
   - 送るのを止めると(Ctrl+C)、0.5 秒ほどで消灯します。`--once` で 1 回だけ送っても、すぐに消えます。
   - `ros2 topic echo stm1/state` で `[使っている速さ, LED(1 = 点灯、0 = 消灯)]` が返ってきます。

## オムニホイールで使う(通常版のまま)

オムニホイールの足回り(Pi の `omni_drive`)では、**この通常版(`APP` なし)をそのまま使います**。
オムニホイールは向きを変える動きがないので、STM32 は「タイヤ 2 個を、言われた速さで回す」だけです。どのタイヤをどの速さで回すかは、Pi の `omni_drive` が計算します。

```
Pi(omni_drive)─ stm1/command [ホイールの速さ × 2] ─▶ STM32 ID 1(通常版)─▶ モーター × 2(速度 PID)
                ─ stm2/command [ホイールの速さ × 2] ─▶ STM32 ID 2(通常版)─▶ モーター × 2(速度 PID)
```

| 足回り | 基板 | ビルド |
|---|---|---|
| 4 輪 | 2 枚(1 枚でホイール 2 個) | `make NODE_ID=1`、`make NODE_ID=2` |
| 3 輪 | 2 枚(1 枚はモーター 1 個だけ使う) | 同上 |

- どのホイールをどの基板のどのモーター(1 か 2)につなぐかは、Pi の `ros2_ws/src/omni_drive/config/omni.yaml`(`device_ids` と `channels`)で決めます。
- 速度は**タイヤの軸**で測るので、`APP_COUNTS_PER_REV` は「タイヤ 1 回転あたりのカウント数」(エンコーダの PPR × 4 × 減速比)にします。
- 初めて動かすときは、下の「初めて動かすときの順番」のとおり、`TEST_MODE=1` で 2 個のモーターが前向きに回るか、`APP_MOTOR1_DIR_SIGN` などで合わせます。そのあと、Pi で `omni_drive` を起動して W を押し、ロボットが前に進む向きに回らないタイヤは、Pi の `omni.yaml` の `wheel_sign` で `-1` にします(STM32 を書き換えなくてよい)。

## スワーブのモジュール(`make APP=swerve`)

差動式(同軸差動ギア)の独立ステアリングのモジュール 1 個を、STM32 1 枚で動かします。Pi の `swerve_drive`(`ros2_ws/src/swerve_drive`)と組み合わせて使います。

```
Pi ──[目標の向き rad, タイヤの速さ rad/s]──▶ STM32 ─┬─ 向きの制御 ─┐
                                                      └─ タイヤ ─────┴─ 差動ミキシング ─▶ モーター1、モーター2(速度 PID)
   ◀─[今の向き rad, 今のタイヤの速さ rad/s]──
```

- **2 個のモーターが同じ向きに回るとモジュールが回り、逆向きに回るとタイヤが転がる**機構を想定しています。
- 向きは、近いほうの回り方で合わせます。向きを変える速さ = **フィードフォワード**(目標の向きの変わる速さを先に足す)+ **P**(ずれに比例)+ **D**(向きの変わる速さの差。ブレーキ)です。向きがずれている間はタイヤを遅くし、モーターの上限を超えるときは向きを優先します。
- 計算の中身は `../stm32_can/swerve_module.c`(PC でテストできる)、アプリ本体は `Core/Src/app_swerve.c` です。

**ID**:モジュールごとに `NODE_ID` を変えて書き込みます(Pi の `config/swerve.yaml` の `device_ids` と合わせる)。

| モジュール | ビルド |
|---|---|
| 前(`front`) | `make APP=swerve LINK=uart NODE_ID=1` |
| 左後(`rear_left`) | `make APP=swerve LINK=uart NODE_ID=2` |
| 右後(`rear_right`) | `make APP=swerve LINK=uart NODE_ID=3` |

**向きの基準**:今は、**電源を入れた(リセットした)ときの向きを「まっすぐ前」**とします。起動する前に、モジュールを手でまっすぐ前に向けてください。起動したあとにずれたときは、モジュールを手でまっすぐ前に向けてから、ロボットコンソールの「調整」タブの **「今の向きを 0(前)にする」** を押すと、合わせ直せます(書き込み直しも、電源の入れ直しもいらない)。絶対角度センサーを付けたら、`app_swerve.c` の `update_module_angle()` でセンサーを読むように書き換えます(Pi 側は変えなくてよい)。

**機構に合わせる設定**(`Core/Inc/app_config.h`)

| 設定 | 中身 |
|---|---|
| `APP_COUNTS_PER_REV` | **差動ギアに入る軸** 1 回転あたりのエンコーダのカウント数(モーターの軸ではなく、減速したあと) |
| `APP_SWERVE_STEER_RATIO` | 2 個のモーターが同じ向きに 1 rad 回ると、モジュールが何 rad 回るか |
| `APP_SWERVE_WHEEL_RATIO` | 2 個のモーターが逆向きに 1 rad ずつ回ると、タイヤが何 rad 回るか |
| `APP_SWERVE_COUPLING` | モジュールだけを回したときに、タイヤが一緒に回る割合(ふつうは 0) |
| `APP_SWERVE_MAX_MOTOR_SPEED` | モーター 1 個の最大の速さ [rad/s] |
| `APP_SWERVE_ANGLE_KP` / `APP_SWERVE_MAX_STEER_RATE` | 向きを合わせる強さと、最大の速さ |
| `APP_SWERVE_ANGLE_FF` | 目標の向きの変わる速さを先に足す割合(0〜1)。ロボットが回りながら走るときに、向きが遅れるなら 1 |
| `APP_SWERVE_ANGLE_KD` | ブレーキ。向きが行き過ぎて揺れるなら 0.1〜0.5 くらい(0 で使わない) |

ゲインは、ロボットコンソールの「調整」タブで、書き込み直さずに試せます。「調整」タブの「**STM32 に保存**」を押すと、STM32 のフラッシュ(最後の 2 KB のページ)に保存して、電源を切っても残ります(ロボットを止めているときだけ。書く間、約 0.04 秒、制御が止まるため)。`app_config.h` を書き換えて書き込み直すと、保存した値ではなく `app_config.h` の値になります(「保存を消す」でも、次の起動から `app_config.h` の値にもどる)。

**初めて動かすとき**(タイヤを浮かせて)

1. まず `make TEST_MODE=1`(`APP` なし)で、2 個のモーターがそれぞれ正しい向きに回り、速度制御できることを確認します(上の「初めて動かすときの順番」)。
2. 次に `make APP=swerve TEST_MODE=1` を書き込みます。通信なしで、2 秒ごとに次の動きを繰り返します。
   1. 向きは前のまま、**タイヤが前に転がる** → 後ろに転がるなら `APP_SWERVE_WHEEL_RATIO` をマイナスに
   2. **上から見て反時計回りに 90° 回る**(左を向く)→ 逆に回るなら `APP_SWERVE_STEER_RATIO` をマイナスに
   3. 前に戻る
   4. 時計回りに 90° 回る(右を向く)
   - 90° より多く・少なく回るなら、`APP_SWERVE_STEER_RATIO` の大きさ(ギア比)を見直します。
3. 最後に、通常のビルド(`make APP=swerve NODE_ID=1` など)を書き込み、Pi で `swerve_drive` を起動して操縦します。

## PC のシミュレーションで試す(`./sim.sh fw`)

このファームウェアの計算部分(速度の測り方と PID、スワーブの向きの制御と差動ミキシング)と `app_config.h` の設定は、PC のシミュレーションでもそのまま動かせます(`../sim/firmware_sim.c`)。モーターと機構は計算の模型で真似します。

```bash
./sim.sh fw          # スワーブ(APP=swerve)
./sim.sh omni fw     # オムニ(APP なしの通常版)
```

`app_config.h` を変えたら、起動し直すだけで反映されます。実機の前に、ゲインのだいたいの値や、ギア比の符号を確かめるのに使えます。

## CAN を実機で使う前に(クロックの精度)

今は STM32 の**内蔵クロック(HSI)**で動かしています。HSI の精度は常温で ±1% くらいですが、今の CAN の設定(1 Mbps、`main.c` の `MX_CAN_Init`)で許されるずれは**約 0.3%** しかありません。このままだと、**CAN の実機で通信エラーが出やすい**と考えられます(USB シリアルは許されるずれが大きいので、今の動作には影響しません)。

CAN を使う前に、どちらかにします。

- **外部の正確なクロック(HSE)を使う**:Nucleo-F303K8 は、ST-LINK の 8 MHz を STM32 の OSC_IN に入れられます。UM1956(Nucleo-32 のユーザーマニュアル)で、そのためのはんだブリッジがつながっているかを確認し、`SystemClock_Config` を HSE(バイパス)に変えます。自作基板なら水晶を載せます。
- **応急処置**:`MX_CAN_Init` の `TimeSeg1 = 11`、`TimeSeg2 = 4`、`SyncJumpWidth = 4` にすると、許されるずれが約 1% まで広がります(サンプル点 75%)。HSI のままでも動きやすくなりますが、温度が変わると外れることがあります。

## LED の意味

| 点滅 | 状態 |
|---|---|
| ゆっくり(1 秒周期) | Pi から指令を受け取って制御中 |
| 速い(0.2 秒周期) | 指令が届いていない(モーターは止まっている) |
| 短く 2 回光って休む(1 秒ごと) | エンコーダが動かないので、モーターを止めている([エンコーダの線が抜けたとき](#エンコーダの線が抜けたとき)) |
| とても速い | エラー(初期化の失敗など)。CAN のトランシーバーや配線を確認 |

## 設定(`Core/Inc/app_config.h`)

| 設定 | 内容 |
|---|---|
| `APP_NODE_ID` | 基板の ID。`make NODE_ID=2` でも変えられる。Pi の `bridge.yaml` の `device_ids` と合わせる |
| `APP_COUNTS_PER_REV` | ホイール 1 回転あたりのカウント数 = エンコーダの PPR × 4 × 減速比 |
| `APP_SPEED_FILTER` | 速度のなめらかさ(0〜1)。速度は直近 8 ms のカウントから求め(`ENC_SPEED_WINDOW`)、さらにこれでなめらかにする |
| `APP_KFF` / `APP_KP` / `APP_KI` | 速度制御のゲイン |
| `APP_USE_ENCODER` | 1 = エンコーダを使う、0 = 使わない。`make ENCODER=0` でも変えられる([エンコーダを使わないとき](#エンコーダを使わないとき)) |
| `APP_OPEN_LOOP_MAX_DUTY` | エンコーダを使わないときの出力の上限(はじめは 0.3 = 30 %) |
| `APP_ENCODER_LOST_MS` | 強く回そうとしても「回った」と測れない時間が、これだけ [ms] 続いたら止める(はじめは 500。0 で見張らない) |
| `APP_MOTOR1_DIR_SIGN` など | 回る向き・数える向きが逆なら -1 |

## AMT103-V をつなぐ

足回りは、モーター(RS-555VC-5524)の**後ろの軸**に AMT103-V(A/B 相のエンコーダ)を 1 個ずつ、全部で 6 個付ける方針です(2026-12-25 決定。まだ実物では確かめていない)。

**1. 細かさのスイッチを 512 にする**(6 個とも)

出荷のときは 2048 PPR になっています。資料では、2048 は毎分 7,500 回転まで、**512 は 15,000 回転まで**です。モーターは無負荷で毎分約 9,070 回転(126 × 72)するので、2048 のままだと数えそこねます。スイッチの並びは、メーカーのデータシートの表で確かめます。

変えたら `app_config.h` の `APP_COUNTS_PER_REV` も合わせます(512 × 4 × 72 = 147456)。スイッチだけ 2048 のままだと、4 倍速く回っていると思って、頼んだ速さの 4 分の 1 でしか回りません。

**2. 信号の電圧を下げてからつなぐ**

電源は 5 V で、信号も 4.2〜5 V になります。PA0 / PA1 は 5 V に耐えられないので、**直接つながない**でください。信号 1 本ごとに、2 本の抵抗で約 3 V に下げます。

```
エンコーダの A ──[2.2 kΩ]──┬── STM32 のピン
                            [3.3 kΩ]
                            └── GND
```

| エンコーダ | 信号 | つなぐ先(抵抗を通して) |
|---|---|---|
| モーター1 | A / B | PA0(A0)/ PA1(A1) |
| モーター2 | A / B | PB4(D12)/ PB5(D11) |
| 両方 | 5V / G | Nucleo の 5V / GND(抵抗は通さない) |
| 両方 | X(1 回転に 1 回の信号) | つながない |

つなぐ前に、抵抗を通したあとの電圧がテスターで 3.3 V より低いことを確かめます。

**3. 確かめる順番**(タイヤを浮かせて、モーターの電源は切ったまま)

1. `ENCODER=0` を**付けずに**ビルドして書き込む。
2. 手で車輪の向きをゆっくり左に回し(ギアが重くて回らなければ、無理に回さず、2 個のモーターの後ろの軸を同じ向きに回す)、コンソールの「調整」タブの「今の向き」が増えるか見る。何も変わらなければ、配線かスイッチを見直す。
3. 30° 回して、約 30° と出るか見る。約 120° と出るなら、スイッチが 2048 のまま(向きは ±180° で折り返すので、大きく回して確かめない)。
4. 数える向きが逆なら `APP_MOTOR1_ENC_SIGN` / `APP_MOTOR2_ENC_SIGN` を -1 にする。
5. 全部合ってから、モーターの電源を入れて、低い速さで試す(下の「初めて動かすときの順番」)。

## エンコーダを使わないとき

エンコーダがまだないときに、**モーターとドライバーの配線、回る向きを確かめる**ための設定です。速さを測って直すのをやめて、目標の速さから「この速さなら、だいたいこの出力」という見込み(`APP_KFF`)だけで回します。出力は 30 % まで(`APP_OPEN_LOOP_MAX_DUTY`)です。

| 切り替え方 | いつ使うか |
|---|---|
| `make ENCODER=0` で書き込む | **エンコーダがついていない間はこちら。** 電源を入れ直しても「使わない」のまま |
| ロボットコンソールの「調整」タブの「エンコーダを使う・使わない」 | 書き込み直さずに切り替えたいとき。モーターが止まっているときだけ変えられる。「STM32 に保存」を押さないと、電源を切ったときに書き込んだときの設定にもどる |

- **走らせるのには使えません。** Pi に返す速さと向きは、測った値ではなく見込みです。スワーブの向きは、電池の減り具合や重さで、本当の向きとだんだんずれます。
- モーターが回らない・線が抜けた、も分かりません(下の見張りも働かない)。
- モーターは回るので、タイヤを浮かせてから試します。30 % で回り出さないときは、`APP_OPEN_LOOP_MAX_DUTY` を少しずつ上げます。
- エンコーダをつないだら、`ENCODER=0` を付けずに書き込み直します。

## エンコーダの線が抜けたとき

速度をエンコーダで測っているので、線が抜けると、STM32 は「まだ回っていない」と思って出力を上げ続けます。そのまま暴走しないように、**強く回そうとしている(デューティ比 0.5 以上)のに「回った」と測れない時間が 0.5 秒続いたら、その基板のモーターを 2 個とも止めます**(`../stm32_can/encoder_guard.c`)。

- 止まると、LED が短く 2 回ずつ光ります。Pi には `[NaN, 故障したモーターの番号]` を送り、`stm_bridge` がログと `/diagnostics` にエラーを出します。足回りのほかのモジュールも、`stop_when_lost` で止まります。
- **見つかる原因**(どれかは区別できない):エンコーダの線が抜けた、エンコーダやモーターの配線の向きが逆、モーターの線が抜けた、**モーターの電源が入っていない**、モーターが引っかかって回らない。
- **もどし方**:線を直して、操縦をやめてから、どちらかをします。勝手にはもどりません(抜けたまま「回る → 止まる」を繰り返さないように)。
  - ロボットコンソールの「調整」タブの「**止まった STM32 をもどす**」を押す。スワーブは向きがずれていることがあるので、先にモジュールを手で前に向けて「今の向きを 0(前)にする」を押す。
  - モジュールを手で前に向けてから、STM32 をリセットする(黒いボタン)。
- **見つけられないとき**:出力が 0.5 より小さい間は見張りません。シミュレーションでは、線が抜けてから止まるまで 0.5〜1 秒、ゆっくり動かしているときは出力が上がるまで待つので 2 秒ほどでした。その間は回るので、動かすときはタイヤを浮かせるか、まわりを空けておきます。

## 初めて動かすときの順番

> **エンコーダをつなぐまでは、必ず `ENCODER=0` を付けたプログラムで試してください([エンコーダを使わないとき](#エンコーダを使わないとき))。付けないまま、`TEST_MODE` や操縦でモーターを回さないでください。** 速度をエンコーダで測っているので、つながっていないと「回っていない」と判断して、約 0.2 秒で出力を上限(95 %)まで上げます。下の見張りが止めますが、止まるまでの約 0.5〜1 秒は、ほぼ全力で回ります。

1. **配線の確認**:ホイールを浮かせて `make TEST_MODE=1` を書き込みます。CAN なしで両方のモーターが前向きに 5 rad/s で回るはずです。
   - 逆に回る → `APP_MOTOR1_DIR_SIGN` を -1
   - すごい勢いで回って 1 秒ほどで止まる(LED が短く 2 回ずつ光る)、または止まりかけて震える → エンコーダの向きが逆か、線が抜けている。向きが逆なら `APP_MOTOR1_ENC_SIGN` を -1
2. **CAN の確認**:通常のビルドを書き込み、Pi で `stm_bridge` を起動します。LED が「速い点滅」から「ゆっくり点滅」に変われば、指令が届いています。`candump can0` で `101` と `201` が流れていることも確認できます。
3. **PID の調整**:`../stm32_can/README.md` の「動かし始めるときの順番」を見ながら、`APP_KFF` → `APP_KP` → `APP_KI` の順に調整します。ロボットコンソールの「調整」タブを使うと、書き込み直さずに試せます。良い値が見つかったら `app_config.h` に書いて、書き込み直します。

## CubeIDE で開きたい場合

デバッガ(ブレークポイントなど)を使いたいときは、CubeIDE の **File → Import → C/C++ → Existing Code as Makefile Project** で、このフォルダを読み込めます(ツールチェーンは「MCU ARM GCC」を選びます)。CubeMX の `.ioc` はないので、ピンやクロックを変えるときは `Core/Src/main.c` と `Core/Src/stm32f3xx_hal_msp.c` を直接書き換えます。
