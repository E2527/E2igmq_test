# CLAUDE.md

ロボコンチームのロボット(足回り・自動操縦・STM32)のリポジトリです。Claude Code が最初に読むファイルなので、
**コードや docs を見ても分からないこと**と、**まちがえると困ること**だけを書きます。くわしい説明は [README.md](README.md) と `docs/` にあります。

## いちばん大事なこと

1. **ロボットや STM32 が動くコマンドの前には、必ず人に確認する。** 人がロボットのそばにいるため(タイヤを浮かせる、まわりを空ける)。
2. **エンコーダをつなぐまで、`ENCODER=0` を付けていないプログラムでモーターを回さない・回すことをすすめない(`TEST_MODE=1` も)。**
   速さを測れないと、STM32 は出力を上限近くまで上げ、見張り(`encoder_guard.c`)が止めるまでの 0.5〜2 秒は回り続ける。
   `ENCODER=0` なら出力は 30 % までだが、速さと向きは見込みなので、タイヤを浮かせた確認だけに使う。
3. **`main` に直接 push しない。force-push や、履歴を書き換える操作(rebase、amend したものの push)はしない。**
4. **パスワード、トークン、IP アドレス、MAC アドレス、Pi のユーザー名を、コミットやドキュメントに書かない。**

## 答え方

- **日本語で、初心者にもわかるように**答える。専門用語には短い説明を付け、コマンドには何をするものかを一言そえる。
- 結論から書く。**確かめたことと、まだ確かめていないことを分ける**(とくに、シミュレーションで動いたことと、実機で動いたこと)。
- 人に渡すコマンドは、PC の **zsh** にそのまま貼れる形にする。行の途中に `#` のコメントや `<名前>` を書かない
  (zsh ではコメントにならず、`<` はリダイレクトになる)。PC と Pi のどちらで打つかも書く。

## 進め方

頼まれたことは、調べる → 直す → テストで確かめる、まで続けてやる。途中で決められることは自分で決めて、あとで伝える。

| 聞かずにやってよい | 先に人に確認する | 頼まれたときだけ |
|---|---|---|
| 読む、調べる、ブランチでの編集、テスト、ビルド、シミュレーション、コミット | 実機が動くこと、STM32 への書き込み、`sudo`、ファイルやコンテナを消すこと | push、PR、マージ |

- バグは、直す前に再現させる。直したら、同じバグに気づけるテストを足す。
- 頼まれていない問題を見つけたら、勝手に広げずに報告する。
- 機能を足したら、関係する README / docs も一緒に直す。困ったことと直し方は [docs/troubleshooting.md](docs/troubleshooting.md) に足す。

## 今の状態

**続きから作業するときは、最初に [docs/todo.md](docs/todo.md) を読む。** 進み具合と、まだ決まっていないことはそこにある。
終わったら `[x]` にして、決まったことを追記する。

- 足回りは **3 輪スワーブ**。STM32 1 枚でモジュール 1 個(モーター 2 個)を動かす。

  | `NODE_ID` | モジュール(`swerve.yaml` の名前) |
  |---|---|
  | 1 | 前(`front`) |
  | 2 | 左後(`rear_left`) |
  | 3 | 右後(`rear_right`) |

- STM32 とは **USB シリアル**でつなぐ(CAN は使わない)。`can_interface: serial:auto` が、どの USB に何番がいるかを自分で覚える([docs/stm_bridge.md](docs/stm_bridge.md#usb-シリアルで何枚もつなぐ))。
- モータードライバーは**チームの自作**(前進 PWM + 後進 PWM、3.3 V、1 枚でモーター 1 個)。
- エンコーダは **AMT103-V を 6 個使う方針**(モーターの後ろの軸。512 PPR)。**まだ買っていない**ので、つなぐまでは `ENCODER=0` を使う。
  出荷のときの 2048 PPR のままだと回転が速すぎて数えられない。信号は 5 V なので、抵抗で下げてからつなぐ([firmware の README](firmware/motor_node_f303k8/README.md#amt103-v-をつなぐ))。
- STM32 3 枚には、`ENCODER=0` のプログラムを書き込んである(2026-12-24)。
- 実機で確かめたのは、PC ⇄ Pi と、Pi ⇄ STM32 の通信まで(3 枚とも、1 枚ずつつないで。同時にはまだ)。モーターはまだ回していない。

## 場所

| 場所 | 中身 |
|---|---|
| `ros2_ws/src/` | ROS 2(Jazzy)のパッケージ(Python)。`swerve_drive`(足回りとコンソール)、`omni_drive`、`stm_bridge`、`field_map`、`robot_nav`、`robot_gazebo` |
| `firmware/` | STM32(Nucleo-F303K8)のプログラム(C)。共通の部品は `stm32_can/`、本体と設定(`Core/Inc/app_config.h`)は `motor_node_f303k8/`、PC 用のシミュレーションは `sim/` |
| `compose.yaml` / `docker/` | Docker の設定。PC 用は `dev`、Pi 用は `drive`(Pi の上で開発するときは `pi-dev`) |

2 か所を一緒に直すもの:

- **寸法とギア比**:`swerve.yaml` と `app_config.h`。設定画面(`drive_setup`)が読み書きするので、コメントや並びを壊さない。
- **通信の番号と形**:`firmware/stm32_can/params.h` と `stm_bridge/protocol.py`。
- **ファームウェアの制御**:`motor_node_f303k8` のアプリと `firmware/sim/firmware_sim.c`(同じ順番で計算する)。

## 環境

- **PC**:Fedora(ThinkPad T480)、zsh、リポジトリは `~/e2igmq_test`。
- **Pi**:4B(8GB)、Raspberry Pi OS Lite 64bit(Debian 13)。PC と LAN ケーブルでつなぐ。ユーザー名は `.env` の `PI_USER`。
- **ROS 2 は Docker のコンテナの中で動く。** PC では `ros <コマンド>`(`./dev.sh` の短い名前)で、コンテナの中で実行する。
  コンテナの中(`root@...#`)では `ros` を付けない。中のリポジトリは `/root/ros2_ws` と `/root/firmware`。
- Pi で `docker compose exec` するときは、`/entrypoint.sh ros2 ...` のように前に付ける(ROS の設定を読ませるため)。
- **クラウドの Claude Code** には、ROS 2 も実機もない。ROS を使わないテストだけを動かし、残りは PR の CI で確かめる。
  GitHub は `gh api`(REST)を使う(`gh pr` などは使えない)。

## コマンド

PC で打つもの(Pi で打つものには「Pi」と書いた):

| やりたいこと | コマンド |
|---|---|
| シミュレーション | `./sim.sh`(`omni` / `fw` / `nav` / `check` / `rviz` / `joy` を付けられる) |
| 実機を操縦する | `./console.sh`(スティックで動かすだけの小さいものは `./stick.sh`) |
| Pi に入る | `./pi.sh` |
| PC と Pi の通信を調べる(読むだけ) | `./robo check` |
| 全部のテスト | `docker compose run --rm build` |
| STM32 の部品のテスト | `ros make -C /root/firmware/stm32_can/test`(クラウドでは `make -C firmware/stm32_can/test`) |
| STM32 のビルド | `ros make -C /root/firmware/motor_node_f303k8 APP=swerve LINK=uart NODE_ID=1 -j4` |
| Pi のイメージを新しくする(Pi) | `git pull` のあと `./docker/pi/pull-image.sh`(`main` の「Pi image」が終わってから) |
| ログ、走りの記録 | [ros2_ws/logs/](ros2_ws/logs/README.md)、`./replay.sh latest`([ros2_ws/bags/](ros2_ws/bags/README.md)) |

**STM32 に書き込む**:ビルドしてできた `firmware/motor_node_f303k8/build/node1-uart-swerve/motor_node.bin` を、Nucleo のドライブ(`NODE_F303K8`)にコピーする
(`make flash` は今の PC では失敗する。[firmware の README](firmware/motor_node_f303k8/README.md#書き込み))。

- **`LINK=uart` を忘れない。** ないと CAN 用になり、USB に何も送らない(`stm_bridge` で `stm1: 0`)。
- 書き込むと STM32 が起動し直し、**そのときの向きが「前」になる**。先にモーターの電源を切って、モジュールを手で前に向けておく。
- `firmware/` を変えたら STM32 に書き込み直す。`ros2_ws/src` を変えたら Pi のイメージを新しくする。

## コードの決まり

- コメントと docstring は**やさしい日本語**で、「なぜ」を書く。まわりのコードの書き方に合わせる([docs/development.md](docs/development.md#コードに説明を書く))。
- Python は CI で flake8 と pep257 が動く。文字列はシングルクォート、1 行 99 文字まで。
  docstring は `"""…."""`(1 行目は `.` で終わる)。英語の小文字の言葉や `LiDAR` のような言葉で始めない(D403)。日本語から始めると安全。
- 計算は ROS や HAL に依存しないファイルに分けて、PC だけでテストできるようにする(`kinematics.py`、`encoder_guard.c` など)。

## PR の流れ

1. ブランチ(`名前/やること` など)で作業し、テストを通してからコミットする。
2. 「PR お願い」と言われたら、push して PR を作る。確かめたことと、まだ確かめていないことを書く。
3. 「CI が通ったらマージ」と言われたら、CI(約 7 分)が全部通ってからマージして、知らせる。
   `gh api -X PUT repos/E2527/E2igmq_test/pulls/番号/merge -f merge_method=merge`
4. CI が落ちたら、原因を調べて直す。`simcheck` が `main` でも同じように落ちるときだけ、PR に 1 回説明を書いて、再実行は 1 回まで。
