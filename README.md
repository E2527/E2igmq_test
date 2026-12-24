# ロボコン ROS 2 リポジトリ

ロボコンのロボットを動かすためのプログラム一式です。PC と Raspberry Pi で動く **ROS 2(Jazzy)** と、モーターを回す **STM32**(Nucleo-F303K8)のプログラムが入っています。

- 開発環境は **Docker** で作るので、誰の PC でも同じ環境になります(WSL でも Linux でも)。
- 実機がなくても、PC の**シミュレーション**で足回りを動かして試せます。
- GitHub に push すると、**CI**(自動テスト)が毎回動いて、壊れていないか確かめます。

初めての人は、下の「[はじめての人へ](#はじめての人へ)」から読んでください。

---

## 全体の構成

```
 【PC】                          【Raspberry Pi(ロボットに載せる)】          【STM32 × 3】
 ロボットコンソール(操縦・状態)    足回りの計算(swerve_drive / omni_drive)      モーターの速度制御
 ゲームパッド                       ↓                                           (エンコーダ + PID)
   │                               stm_bridge ── CAN / USB シリアル ─────────▶ スワーブなら
   └── 指令(Wi-Fi)──────────────▶   ↑                                       向きの制御も
                                     └──────── 実際の速さ・向き ◀─────────────┘
```

| 担当 | 何をするか | 言語 | 場所 |
|---|---|---|---|
| **PC** | 操縦する、ロボットの状態を見る、シミュレーション | Python(ROS 2) | `ros2_ws/src/swerve_drive/`(ロボットコンソール) |
| **Raspberry Pi** | 「どう動くか」を決める(足回りの計算、オドメトリ) | Python(ROS 2) | `ros2_ws/src/` |
| **STM32** | 決められたとおりにモーターを回す(1 ms ごと) | C | `firmware/` |

PC と Pi は同じ ROS 2 なので、**Pi がなくても PC だけで全部動かせます**(シミュレーション)。

---

## はじめての人へ

次の順番で進めてください。

| 順番 | やること | 読むもの |
|---|---|---|
| 1 | 言葉の意味をざっと知る(ROS 2、トピック、Docker など) | [docs/glossary.md](docs/glossary.md)(用語集) |
| 2 | 自分の PC に開発環境を作る(初回 30 分〜1 時間) | [docs/setup.md](docs/setup.md) |
| 3 | シミュレーションでロボットを動かしてみる | 下の「[いつもの使い方](#いつもの使い方)」 |
| 4 | 足回りのしくみを知る | [ros2_ws/src/swerve_drive/README.md](ros2_ws/src/swerve_drive/README.md) |
| 5 | STM32 に書き込んで実機を動かす | [firmware/motor_node_f303k8/README.md](firmware/motor_node_f303k8/README.md) |
| 6 | コードを変えて、チームに共有する | [docs/development.md](docs/development.md) |

困ったときは [docs/troubleshooting.md](docs/troubleshooting.md)(よくあるトラブルと直し方)を見てください。

**コードを読むとき**:どのファイルも、先頭に「何をするファイルか」、関数ごとに 1 行の説明を書いてあります。まずファイルの先頭と、各パッケージの README の「ファイル」の表から読むと、全体がつかみやすいです。

---

## いつもの使い方

セットアップ([docs/setup.md](docs/setup.md))が終わっていれば、**PC のターミナルで次を打つだけ**です。

```bash
cd ~/e2igmq_test
git pull origin main      # 最新にする
./sim.sh                  # シミュレーション + ロボットコンソールが開く
```

ロボットコンソールのウィンドウをクリックして、**W A S D** で動かします。止めるときは、ターミナルで **Ctrl + C** です。

### よく使うコマンド

| やりたいこと | コマンド(PC のターミナルで) |
|---|---|
| シミュレーション(スワーブ)。シミュレーターが開く | `./sim.sh` |
| シミュレーション(オムニ) | `./sim.sh omni` |
| STM32 のプログラムまで含めたシミュレーション | `./sim.sh fw` |
| rviz2 も開く / ゲームパッドでも操縦 | 後ろに `rviz` / `joy` を付ける(例:`./sim.sh fw rviz`) |
| 自動操縦(Nav2)も起動する。「自動操縦」タブで地図をクリックして走らせる | `./sim.sh nav` |
| 自動操縦の動作チェック(16 ケース)を自動で走らせて合否を出す | `./sim.sh check`(5〜10 分) |
| 動作チェックの決まったケースだけを、何回かくり返す(例: 15 番を 5 回) | `./sim.sh check 15 x5` |
| 動作チェックを画面なしで走らせて、合否だけ知る(CI と同じ) | `docker compose run --rm simcheck` |
| IMU(ジャイロ)をオドメトリと合わせて試す | `./sim.sh imu` |
| 物理と LiDAR を Gazebo にまかせる(重い。Gazebo が入っているときだけ) | `./sim.sh gz`(画面なしは `./sim.sh gznogui`) |
| 実機を PC から操縦する(ロボットコンソール) | `./console.sh` |
| ゲームパッドで動かすだけの小さいプログラム(左スティックで進む・真横で回る、十字キーでカニ歩き) | `./stick.sh sim`(実機なし)、`./stick.sh`([使い方](ros2_ws/src/swerve_drive/README.md#スティックで動かすだけの小さいプログラム)) |
| LAN ケーブルでつないだ Pi に入る | `./pi.sh`([docs/raspberry_pi.md](docs/raspberry_pi.md#pc-と-lan-ケーブルでつなぐルーターも-wi-fi-もいらない)) |
| PC と Pi の通信がうまくいかないとき | `./robo check`(順番に調べて、直し方を日本語で出す。何も変えない。Wi-Fi のときは `.env` に `PI_HOST`) |
| ギア比と寸法の設定画面 | `ros ros2 run swerve_drive drive_setup` |
| フィールドの形を編集する画面 | `ros ros2 run field_map field_editor` |
| コンテナ(開発環境)の中に入る | `ros` |
| STM32 に書き込む | `ros make -C /root/firmware/motor_node_f303k8 APP=swerve NODE_ID=1 flash`(USB シリアルでつなぐなら `LINK=uart` も付ける) |
| テストを全部動かす | `docker compose run --rm build` |
| デバッグ用のログを見る(起動すると自動で残る) | `tail -f ros2_ws/logs/sim_*.log` など。見方は [ros2_ws/logs/README.md](ros2_ws/logs/README.md)。おかしな動きを見たら、コンソールの「📝 ログに印」 |
| 走りを記録する・あとで見直す | コンソールの「⏺ 記録」で記録 → `./replay.sh latest` で流して見る([ros2_ws/bags/README.md](ros2_ws/bags/README.md)) |

`ros` は `./dev.sh` の短い名前です(セットアップで登録します)。**コンテナの中**(表示が `root@...#`)では、`ros` を付けずに `ros2 ...` や `make ...` を打ちます。

---

## フォルダの地図

```
e2igmq_test/
├── README.md              … このファイル(入口)
├── docs/                  … 詳しい説明(セットアップ、Pi、困ったとき、用語集など)
├── dev.sh                 … 開発環境(コンテナ)に入る(ros)
├── sim.sh                 … シミュレーションを起動する(シミュレーター)
├── console.sh             … 実機を操縦する(ロボットコンソール)
├── replay.sh              … 走りの記録を流して、ロボットコンソールで見直す
├── pi.sh                  … LAN ケーブルでつないだ Raspberry Pi に入る(共有・中継の許可・ssh)
├── robo                   … 操作の入口。./robo check で PC と Pi の通信を調べる(tools/robo_check.sh)
├── compose.yaml           … Docker のコンテナの設定(PC 用の dev、Pi 用の drive など)
├── docker/                … Docker のイメージの作り方(PC 用 / Pi 用)
├── ros2_ws/logs/          … デバッグ用のログ(起動すると自動でたまる。git には入れない)
├── ros2_ws/bags/          … 走りの記録(コンソールの「⏺ 記録」でたまる。git には入れない)
├── ros2_ws/src/           … ROS 2 のパッケージ(Python)
│   ├── swerve_drive/      …   スワーブの足回り + ロボットコンソール + 設定画面
│   ├── omni_drive/        …   オムニホイールの足回り(スワーブの保険)
│   ├── stm_bridge/        …   ROS 2 と STM32 をつなぐ(CAN / USB シリアル)
│   ├── field_map/         …   フィールドの形を書いたファイルから、自動操縦用の地図を作る
│   ├── robot_nav/         …   自動操縦(Nav2)の起動ファイルと設定
│   ├── robot_gazebo/      …   Gazebo でシミュレーションする(./sim.sh gz)
│   └── my_pkg/ my_cpp_pkg/ …  練習用のサンプル
├── firmware/              … STM32 のプログラム(C)
│   ├── stm32_can/         …   部品(通信、速度制御、スワーブの計算)と PC でのテスト
│   ├── motor_node_f303k8/ …   Nucleo-F303K8 用のプロジェクト(make でビルド・書き込み)
│   ├── sim/               …   STM32 のプログラムを PC のシミュレーションで動かす部分
│   └── lib/               …   ST の HAL / CMSIS(git サブモジュール)
├── tools/                 … おまけの道具(ascii-video: 動画を文字アートにする)
└── .github/workflows/     … CI(push のたびに動く自動テスト)
```

---

## ドキュメント一覧

| ファイル | 中身 |
|---|---|
| [CLAUDE.md](CLAUDE.md) | Claude Code(PC に入れる Claude)が最初に読む、作業の決まり |
| [docs/glossary.md](docs/glossary.md) | 用語集(ROS 2、Docker、STM32、制御の言葉) |
| [docs/setup.md](docs/setup.md) | 開発環境のセットアップ(Windows + WSL / Linux)、Docker の使い方 |
| [docs/development.md](docs/development.md) | 開発の進め方(ブランチ、PR、テスト、新しい機能の足し方) |
| [docs/raspberry_pi.md](docs/raspberry_pi.md) | Raspberry Pi で動かす(イメージの取ってき方・作り方、Wi-Fi での操縦、ルーターなしでつなぐ) |
| [docs/remote.md](docs/remote.md) | スマホから PC につないで作業する(Tailscale + SSH。Windows + WSL) |
| [docs/stm_bridge.md](docs/stm_bridge.md) | ROS 2 と STM32 の通信(CAN / USB シリアル、通信の決まり) |
| [docs/troubleshooting.md](docs/troubleshooting.md) | 困ったとき(よくあるエラーと直し方) |
| [docs/todo.md](docs/todo.md) | ロボット製作のやることリスト(まだ決まっていないこと、終わったこと) |
| [ros2_ws/logs/README.md](ros2_ws/logs/README.md) | デバッグ用のログの見方(`tail -f`・`grep`・「📝 ログに印」) |
| [ros2_ws/bags/README.md](ros2_ws/bags/README.md) | 走りの記録(rosbag)の取り方・見直し方(「⏺ 記録」・`./replay.sh`) |
| [ros2_ws/src/swerve_drive/README.md](ros2_ws/src/swerve_drive/README.md) | スワーブの足回り、ロボットコンソール、設定画面、シミュレーション |
| [ros2_ws/src/omni_drive/README.md](ros2_ws/src/omni_drive/README.md) | オムニホイールの足回り |
| [ros2_ws/src/field_map/README.md](ros2_ws/src/field_map/README.md) | フィールドの地図(自動操縦の準備) |
| [ros2_ws/src/robot_nav/README.md](ros2_ws/src/robot_nav/README.md) | 自動操縦(Nav2)。地図をクリックした場所まで走る |
| [ros2_ws/src/robot_gazebo/README.md](ros2_ws/src/robot_gazebo/README.md) | Gazebo(Harmonic)でシミュレーションする。壁にぶつかる物理と 3D の LiDAR |
| [firmware/motor_node_f303k8/README.md](firmware/motor_node_f303k8/README.md) | STM32 のビルド・書き込み・ピン配置・初めて動かす手順 |
| [firmware/stm32_can/README.md](firmware/stm32_can/README.md) | STM32 の部品の中身と、PID の調整のしかた |

---

## 今の状況

| 項目 | 状況 |
|---|---|
| 開発環境(WSL / Fedora)、シミュレーション、ロボットコンソール | ✅ 動作確認済み |
| STM32 への書き込み、USB シリアルでの通信 | ✅ 実機で確認済み |
| スワーブ・オムニの足回り(Pi 側の計算) | ✅ シミュレーションで確認済み |
| スワーブのファームウェア(`APP=swerve`)を実機のモーターで | ⬜ まだ |
| 3 輪スワーブ(凸の車体)の寸法とギア比 | 🔶 CAD から設定済み(`swerve.yaml`、`app_config.h`)。モーターはマブチ RS-555VC-5524 + 減速比 1:72(12 V)で、速さの上限と `APP_KFF` はカタログの値から設定済み。エンコーダ(`APP_COUNTS_PER_REV`)はまだ決まっていないので仮の値 |
| ゲインの調整(「調整」タブ)と STM32 のフラッシュへの保存(#22) | 🔶 できた。シミュレーション(`./sim.sh fw`)で確認済み、実機の STM32 での確認はまだ |
| Raspberry Pi で動かす、Wi-Fi での操縦 | ⬜ まだ。イメージは GitHub が自動で作る。始めるときは [docs/raspberry_pi.md の早見表](docs/raspberry_pi.md#早見表まずはここだけ見れば動かせる) |
| CAN での通信 | ⬜ まだ(先に [クロックの注意](firmware/motor_node_f303k8/README.md#can-を実機で使う前にクロックの精度) を読む) |
| フィールドの地図(`field_map`) | ✅ 作れる。画面で編集・図をなぞれる・赤青のスタート位置(フィールドの形はまだ例) |
| 自動操縦(Nav2) | 🔶 シミュレーションの動作チェック(16 ケース)は合格(`./sim.sh check`)。実機・Pi はまだ |
| 自動の手順(#19)、試合タイマーと赤・青の切り替え(#20) | ✅ できた(シミュレーションで確認済み) |
| バッテリーの電圧の表示(#23) | 🔶 表示と警告はできた。電圧を測る部品(STM32 の ADC か電圧計)はまだ決めていない |
| IMU とオドメトリを合わせる(#25) | 🔶 シミュレーションで試せる(`./sim.sh imu`)。実機の IMU とドライバーはまだ |
| Gazebo でのシミュレーション | 🔶 対応した(`./sim.sh gz`)。Gazebo の入った PC での確認はまだ |
| コードの説明(コメント・docstring) | ✅ 全部のファイルに付けた。書き方は [docs/development.md](docs/development.md#コードに説明を書く) |

### これからやること(候補)

GitHub の **Issue** にしてあります。やると決めたものから順に進め、終わったら上の表に移します。担当を決めるときは、Issue の Assignees に自分を入れます。

終わったもの: [#19](https://github.com/E2527/E2igmq_test/issues/19)(自動の手順)、[#20](https://github.com/E2527/E2igmq_test/issues/20)(試合タイマーと赤・青)、[#22](https://github.com/E2527/E2igmq_test/issues/22)(ゲインをフラッシュに保存。実機の確認だけ残り)

| Issue | 中身 |
|---|---|
| [#21](https://github.com/E2527/E2igmq_test/issues/21) | 走りの記録と再生(rosbag) |
| [#23](https://github.com/E2527/E2igmq_test/issues/23) | バッテリーの電圧をロボットコンソールに出す(表示はできた。測る部品を決める) |
| [#24](https://github.com/E2527/E2igmq_test/issues/24) | USB シリアルで STM32 を何枚もつなぐ(stm_bridge) |
| [#25](https://github.com/E2527/E2igmq_test/issues/25) | IMU を足す(robot_localization。合わせるしくみはできた。実機の IMU を決める) |
| [#26](https://github.com/E2527/E2igmq_test/issues/26) | Nav2(自動操縦)を Pi で動かす |
| [#27](https://github.com/E2527/E2igmq_test/issues/27) | スマホでロボットの状態を見る(rosbridge + Web ページ) |
| [#28](https://github.com/E2527/E2igmq_test/issues/28) | Raspberry Pi で開発する用のイメージを作る |
