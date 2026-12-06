# swerve_drive — 独立ステアリング(スワーブ)の足回り

独立ステアリングのモジュール(ふつうは 4 個。2 個以上なら何個でもよい)で、全方向に動く足回りを動かす ROS 2 パッケージです。
ロボット全体の目標速度 `/cmd_vel` を、各モジュールの「向き」と「タイヤの速さ」に変えて STM32 に送り、
STM32 から返ってくる実際の向きと速さから、ロボットがどれだけ動いたか(オドメトリ)を計算します。

## 全体の流れ

```
 ゲームパッド ─ joy ─ teleop_twist_joy ─┐ cmd_vel_teleop
 キーボード(WASD)─ robot_console ───────┼──────────────▶ cmd_vel_mux ─▶ /cmd_vel ─▶ swerve_node ─▶ stm1〜4/command ─▶ stm_bridge ─▶ STM32 × 4
 自動操縦(Nav2。robot_nav)─── cmd_vel_nav ──────────────▶   (手が優先)  (vx, vy, ω)    │       [向き, タイヤの速さ]   (CAN / USB シリアル)
                                                            │
                         /odom、TF(odom → base_link) ◀─────┴─── stm1〜4/state ◀───────────────────────────┘
                         /swerve/markers(コンソールや rviz2 の矢印)   [今の向き, 今のタイヤの速さ]
```

- **操縦のしかたを変えても、`swerve_node` はそのまま**です。`swerve_node` は `/cmd_vel` を受け取るだけです。
- 手で操縦する指令(ゲームパッド・キーボード)は `cmd_vel_teleop`、自動操縦は `cmd_vel_nav` に出し、**`cmd_vel_mux` が 1 つを選んで `/cmd_vel` に出します**。手で操縦している間は、自動操縦の指令を捨てます(手を離して 0.5 秒たつと、自動操縦にもどる)。`cmd_vel_mux` は足回りの起動ファイルが一緒に起動します。
- **STM32 が向きをどう測るか(ロータリーエンコーダ、ステッピングモーターなど)を変えても、`swerve_node` はそのまま**です。STM32 が下の「約束」を守れば動きます。

## STM32 との約束(トピック)

モジュールごとに、`stm_bridge` を通して次の 2 つをやり取りします(ID は `config/swerve.yaml` の `device_ids`)。

| トピック | 向き | 中身 |
|---|---|---|
| `stm<ID>/command` | Pi → STM32 | `[目標の向き rad, 目標のタイヤの速さ rad/s]` |
| `stm<ID>/state` | STM32 → Pi | `[今の向き rad, 今のタイヤの速さ rad/s]`(10 ms ごと) |

- **向き**:0 がロボットの前、上から見て反時計回りが正、-π〜π。
- **タイヤの速さ**:タイヤの回転の速さ。正で「向き」の方向に進みます。
- 90° より大きく向きを変えるときは、`swerve_node` が向きを 180° 反転して、タイヤを逆回転させます。なので STM32 は、届いた向きにそのまま合わせれば OK です。
- 指令が 100 ms 以上届かなければ、STM32 はタイヤを止めます(今の CAN / USB シリアルの仕組みと同じ)。

## ファイル

| ファイル | 中身 |
|---|---|
| `swerve_drive/kinematics.py` | 計算の本体(逆運動学・順運動学・オドメトリ)。ROS なしで動くので、テストしやすい |
| `swerve_drive/swerve_node.py` | ROS 2 のノード。`/cmd_vel` を受け取って指令を出し、`/odom` と TF と矢印を出す |
| `swerve_drive/robot_console.py` | **ロボットコンソール**: WASD の操縦、速さ、軌跡、状態、停止ボタンを 1 つにまとめたウィンドウ(ROS とのやり取りとウィンドウ) |
| `swerve_drive/console_state.py` | コンソールに表示するデータ(ROS にも画面にも依存しない。テストあり) |
| `swerve_drive/console_theme.py` / `console_widgets.py` | コンソールの図の色・フォントと、各部品の絵(PyQt5) |
| `swerve_drive/drive_setup.py` | **ギア比と寸法の設定画面**(`app_config.h` と `swerve.yaml` の値を書き換える。読み書きは `setup_files.py`) |
| `swerve_drive/teleop_keys.py` | 押しているキー → 速さの計算 |
| `swerve_drive/robot_status.py` | `/diagnostics` と停止ボタン(`/drive_stop`)の共通の部品 |
| `swerve_drive/firmware_modules.py` | 実機の代わりに、**STM32 のファームウェアをそのまま動かして**モジュールのふりをする(`firmware:=true`) |
| `swerve_drive/firmware_sim.py` | `firmware/sim/firmware_sim.c` とファームウェアの部品を gcc でビルドして呼ぶ |
| `swerve_drive/fake_modules.py` | 実機の代わりに、モジュールのふりをする(向きはゆっくり回り、タイヤは少し遅れて追いつく) |
| `config/swerve.yaml` | **ロボットに合わせて書き換える設定**(モジュールの位置、タイヤの半径、ID など) |
| `config/joy.yaml` | ゲームパッドのボタンとスティックの割り当て |
| `config/swerve.rviz` | rviz2 の表示設定(上から見た図) |
| `launch/swerve.launch.py` | ロボット側(足回り一式)を起動する。`sim:=true` で実機なしでも |
| `launch/teleop.launch.py` | PC 側(ロボットコンソール + ゲームパッド)を起動する |
| `launch/drive_common.launch.py` | スワーブとオムニで共通の部分(シミュレーションの世界、`cmd_vel_mux`、自動操縦、teleop) |
| `swerve_drive/battery_monitor.py` / `battery.py` | バッテリーの電圧を見て、低くなったら `/diagnostics` で知らせる(計算は `battery.py`、`test/test_battery.py`) |
| `swerve_drive/cmd_vel_mux.py` / `cmd_mux.py` | 手で操縦する指令と自動操縦の指令をまとめて `/cmd_vel` に出す(手が優先。計算は `cmd_mux.py`、`test/test_cmd_mux.py`) |
| `swerve_drive/route_llm.py` | 日本語の頼みから、自動の手順を LM Studio の LLM に作らせる(コンソールの「LLM に頼む」。ROS なし、`test/test_route_llm.py`) |
| `swerve_drive/nav_check.py` | シミュレーターの**動作チェック**(自動操縦の 16 ケースを自動で走らせて合否を出す。ROS なし、`test/test_nav_check.py`) |
| `test/test_kinematics.py` | 計算のテスト(`colcon test` で実行される) |

## 使い方

まず、dev コンテナでビルドします(`ros` でコンテナに入ってから)。

```bash
cd ~/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

### 1. 実機なしで試す(PC)

ホストで `./sim.sh`(オムニなら `./sim.sh omni`)を実行すると、ビルドから下の起動までを 1 回でやります(コンテナの中なら `~/ros2_ws` で同じ `./sim.sh`)。1 つずつ起動するときは次のとおりです。

```bash
ros2 launch swerve_drive swerve.launch.py sim:=true console:=true
```

**ロボットコンソール**(`robot_console`)が開きます。操縦・速さ・状態・停止を 1 つにまとめたウィンドウです。

![ロボットコンソール](docs/robot_console.png)

(上の画像は、表示の確認用のデータを入れたときのものです)

フィールドエディタ・設定画面と同じ、**上に道具バー・中央に図・右に欄**の並びです。

```
┌ [■ 停止(Esc)]  状態 ● すべて OK │ 足回り スワーブ │ 軌跡を消す ─────────────┐
│                                          │ [操縦] [ロボット] [状態]       │
│   軌跡(地図)                           │  速さ: 前後・左右・回転        │
│    ロボットの位置・向き・走った道すじ      │  操縦: Q W E / A S D / Shift   │
│                                          │                                │
├ x +0.00 m  y +0.00 m  向き +0°  速さ 0.00 m/s ─────────────────────────────┤
```

| 場所 | 中身 |
|---|---|
| **道具バー** | **停止ボタン**、全体の状態(すべて OK / 注意 / エラー ○ 件 / 停止中)、足回りの種類、「軌跡を消す」、「地図」「LiDAR の点」の表示の切り替え |
| **中央:地図** | 地図(`/map`。灰色がふさがっている所)の上に、ロボットの位置と向き(三角)、走った道すじ、**LiDAR の点(赤)**。地図の +x が画面の上 |
| **右:操縦** | **速さ**:前後・左右・回転ごとに、**実際の速さ(バーと大きな数字)**と**指令の速さ(白い印と小さな数字)**。実際が指令の 8 割に届かないと、オレンジ色(頭打ち)になる(`./sim.sh fw` だと STM32 の上限も反映される)。**キー**:押しているキーが光る。マウスで押してもよい |
| **右:ロボット** | 上から見た図(画面の上がロボットの前)。各モジュールの**実際の向き(緑の矢印)**と**目標(白い点線)**、矢印の長さは速さ。中心の水色の矢印は実際に進んでいる向き、紫の弧は回転 |
| **右:LiDAR** | LiDAR(`/scan`)が見ている物。ロボットが中心で、画面の上がロボットの前 |
| **右:状態** | `/diagnostics` の一覧(下の「ロボットの状態」) |
| **下** | 位置・向き・速さ(地図の座標) |

**調整**:「調整」タブで、STM32 のゲイン(速度の PID、スワーブの向きの kp / kd / ff)を、書き込み直さずに読み書きできます。「同じ種類の STM32 全部に送る」で、4 つのモジュールにまとめて送れます。スワーブなら「今の向きを 0(前)にする」で、向きの基準を合わせ直せます。良い値が見つかったら「**STM32 に保存**」で、電源を切っても残ります(止まっているときだけ)。チームで残すときは、タブに出る `#define` の行を `app_config.h` に写します。シミュレーターでは `./sim.sh fw`(ファームウェアをそのまま動かす)のときに使えます(保存は `robot_config/firmware_sim/` のファイルに入り、起動し直しても残る)。

**試合と自動の手順**:道具バーの「赤 / 青」「スタートへ」「残り時間」と、「自動操縦」タブの「自動の手順」(作る・保存・実行)。詳しくは [robot_nav の README](../robot_nav/README.md#自動の手順19)。

**設定**:「設定」タブで、足回り・STM32 との通信・指令のまとめ役・**ゲームパッド**の設定(ROS のパラメーター)を、Wi-Fi 越しに読み書きできます。

- 値を入れて「送る」(Enter)と、**その場で反映**します(タイヤの速さの上限、タイヤの半径、ゲームパッドの速さ・ボタンやスティックの番号など)。「起動し直すと反映」と書いた項目(モジュールの位置、ID など)は、保存して起動し直します。
- 「**保存**」で、そのノードが動いている機械(足回りなら Pi、ゲームパッドならつないだ機械)の `ros2_ws/robot_config/<ノードの名前>.yaml` に書きます。次に起動したときもその値を使うので、**イメージを作り直さなくても設定を変えられます**。「保存した設定を消す」で元の値にもどります。
- ゲームパッドのどのスティック・ボタンが何番かは、下の「ゲームパッドの入力」で、動かしたときに変わる番号を見て確かめます。
- 項目の一覧は `swerve_drive/robot_config.py` の `SETTINGS`。保存は `config_store` ノード(足回りの起動ファイルとゲームパッドの起動ファイルが起動する)。

**通信とグラフ**:「通信」タブは、STM32 ごとの指令・状態の中身、1 秒あたりの回数、最後に届いてからの時間です(状態が届かない STM32 は赤)。「グラフ」タブは、前後・左右・回転の速さや、STM32 との通信の値の、指令(点線)と実際(実線)の最近 20 秒の変化です。PID の調整や、通信が途切れていないかの確認に使えます。

## シミュレーターとロボットコンソール

| | 起動 | 使う場面 |
|---|---|---|
| **シミュレーター** | `./sim.sh` | 実機なしで試す。ロボットコンソールの機能 + 「シミュレーション」タブ |
| **ロボットコンソール** | `./console.sh` | 実機を PC から動かす(ゲームパッドも起動。`./console.sh joy:=false` でコンソールだけ) |

シミュレーターの「シミュレーション」タブでできること:

- **ロボットを置く**:「地図をクリックして置く」を押して、地図をクリック(ドラッグすると向き)。フィールドのファイルに `start_poses`(赤・青のスタート位置など)があれば、そのボタンも出ます。
- **障害物を置く**:地図をクリックすると、円の障害物を置きます。シミュレーション用の LiDAR に映りますが、地図には入りません(相手のロボットなど、地図にない物の代わり)。
- **わざと故障させる**:STM32 を止める / 状態に NaN を混ぜる / 状態を落とす割合 / タイヤの滑り / 向きのずれ / LiDAR のばらつき。止まる仕組みやエラーの表示、オドメトリのずれを確かめられます。
- **ずれ**:灰色の三角がシミュレーションの「本当の位置」、黒い三角がオドメトリから見た位置です。滑りや向きのずれを入れると、オドメトリはずれていきます。シミュレーターでは AMCL が動いていて、LiDAR と地図を重ねてずれを直すので、黒い三角は灰色の三角の近くにもどります(`./sim.sh noamcl` だと直さず、離れていく。[robot_nav の README](../robot_nav/README.md#地図とのずれを直すamcl))。
- **Gazebo で動かす**:`./sim.sh gz` で、ロボットの動き(壁にぶつかると止まる)と LiDAR を Gazebo にまかせます。3D の画面も開きます(重いときは `./sim.sh gznogui`)。この表の機能はそのまま使えます([robot_gazebo の README](../robot_gazebo/README.md))。
- **動作チェック**:自動操縦の 16 ケース([robot_nav の README](../robot_nav/README.md#折り返しの確認16-ケース))を自動で走らせて、合格・不合格・理由を表に出します。`./sim.sh nav` で開いて「▶ チェック開始」、または `./sim.sh check` で開いたらすぐ始まります。結果は `~/ros2_ws/check_results/` にも保存されます。

シミュレーターは、実機の `stm_bridge` の知らせが届くと、道具バーに注意を出します。実機はロボットコンソールで動かしてください。

**地図と LiDAR**:`./sim.sh` では、フィールドの地図(`field_map` の `fields/example.yaml`)と、地図から計算するシミュレーション用の LiDAR(`fake_lidar`)も起動します。ほかのフィールドにするときは `ros2 launch swerve_drive swerve.launch.py sim:=true console:=true field:=my_field`。実機では、地図のノードと本物の LiDAR が出す `/map` と `/scan` をそのまま表示します(なければ、その表示が出ないだけです)。自分の位置を合わせる部品(AMCL)が `map → odom` の TF を出すと、地図の上の位置もそれに合わせて表示します。

**自動操縦**:`./sim.sh nav` で Nav2 も起動すると、「自動操縦」タブで地図をクリックして経由地点を並べ(最後の点がゴール)、Enter で走ります。詳しくは [robot_nav の README](../robot_nav/README.md)。

**操縦**:このウィンドウを選んだまま、キーを押している間だけ動きます。

| キー | 動き |
|---|---|
| W / S | 前 / 後ろ |
| A / D | 左 / 右(向きを変えずに横に動く) |
| Q / E | 左回り / 右回り |
| Shift | 速くする(2 倍) |
| Esc / スペース | 停止(停止ボタンと同じ) |

W と D を同時に押すと斜めに進みます。ほかのウィンドウを選ぶと止まります。速さは `linear_speed` / `angular_speed` パラメータで変えられます。

ゲームパッドがあれば、`joy:=true` を付けると使えます(LB を押している間だけ動きます。ボタンの割り当ては `config/joy.yaml`)。rviz2 も見たいときは `rviz:=true` を付けます(`./sim.sh joy rviz`)。

```bash
ros2 launch swerve_drive swerve.launch.py sim:=true console:=true joy:=true rviz:=true
```

コンソールの画面は PyQt5 で描いています(dev イメージに入っている)。色やフォントを変えたいときは `console_theme.py` を見てください。

### ロボットの状態(`/diagnostics` と停止ボタン)

stm_bridge と足回りのノードは、自分の状態を **`/diagnostics`**(ROS 2 の共通の決まり)に 1 秒ごとに出しています。コンソールの右の「状態」のタブは、これを一覧で表示します。

| 項目 | OK | 注意 / エラー |
|---|---|---|
| `stm_bridge: can0`(通信の線) | 開いている | 開けない、送信できなかった指令がある |
| `stm_bridge: stm1`〜 | 状態が届いている(受信 回/秒) | 回数が少ない / 届いていない(配線・電源・ID) |
| `swerve_drive: 指令` | `/cmd_vel` が届いている、または指令なし | 停止ボタンで止めている |
| `swerve_drive: モジュール` | 全部の状態が届いている | どれかが届いていない |
| `battery_monitor: バッテリー` | 電圧と残りの目安 | 1 セルが 3.6 V 以下で注意、3.4 V 以下でエラー、電圧が届かない(下の「バッテリー」) |

- しばらく届かない項目は灰色で「届いていない」と出ます(そのノードが止まったか、Wi-Fi が切れた)。
- **停止ボタン**(または Esc / スペースキー)を押すと、足回りは `/cmd_vel` を無視して止まります。「▶ 再開」を押すまで止まったままです。コンソールをあとから開いても、足回りが止まっていれば「停止中」と出ます。
- **停止ボタンはソフトウェアの停止です。本物の非常停止スイッチ(モーターの電源を切るもの)は、必ず別に付けてください。**

### バッテリー(`battery_monitor`、#23)

`battery_monitor` が、バッテリーの電圧(`battery`、`sensor_msgs/BatteryState` の `voltage`)を見て、コンソールの道具バーの「**電池**」と「状態」に出します。電圧が下がるとモーターの速さや PID の効き方も変わるので、調整がうまくいかないときは、まずここを見ます。

- **電圧を測る部品はまだ決めていません**(STM32 の ADC か、Pi に付ける電圧計)。どちらでも、そのノードが `battery` に `BatteryState` を出せば表示されます。電圧が届かない間は、道具バーは `--` で、「状態」にも出ません(赤くなりません)。
- **シミュレーター**: 「シミュレーション」タブの「**バッテリー**」で電圧を変えると、注意・エラーが出るか試せます(「電圧を送る」を外すと、届かなくなったときの表示)。
- **電池の設定**(「設定」タブの「バッテリー」で変えて保存できる):

| 設定 | 初期値 | 意味 |
|---|---|---|
| `cells` | 6 | セルの数(LiPo 6S、22.2 V)。電池を変えたら合わせる。1 セルが 4.35 V より高いと「cells を確かめる」と出る |
| `warn_per_cell` | 3.6 | 1 セルがこれ以下で「注意」[V](6S なら 21.6 V) |
| `error_per_cell` | 3.4 | 1 セルがこれ以下で「エラー」[V](6S なら 20.4 V)。**LiPo はこれより下げて使うと傷む・膨らむ** |
| `timeout_s` | 5 | 電圧がこれ以上届かなければ「注意」[s] |

モーターを急に回すと電圧が一瞬下がるので、約 2 秒でなめらかにしてから比べます(一瞬の低下では警告しない)。残りの % は、休ませた LiPo の電圧からの**目安**です(走っている間は少なめに出る)。

同じ `/diagnostics` は、ROS 2 標準の **rqt_robot_monitor** でも見られます(`ros2 run rqt_robot_monitor rqt_robot_monitor`)。

### 1.5 STM32 のファームウェアまで含めて試す(`./sim.sh fw`)

```bash
./sim.sh fw                       # ホストで(コンテナの中なら ~/ros2_ws で同じ)
ros2 launch swerve_drive swerve.launch.py sim:=true firmware:=true console:=true   # 1 つずつ起動するとき
```

`fake_modules`(簡単な真似)の代わりに `firmware_modules` を使います。

```
swerve_node(本物)─ [向き, 速さ] ─▶ ファームウェアの計算(本物)─▶ モーターと差動ギアの模型
                   ◀─ [向き, 速さ] ─┘  向きの制御・差動ミキシング・速度の PID      速さが遅れて追いつく、
                                        (app_config.h のゲイン・ギア比)          エンコーダは整数で数える
```

- **`firmware/motor_node_f303k8/Core/Inc/app_config.h` のゲインやギア比を変えて起動し直すと、動きが変わります**(起動するたびに gcc でビルドし直す)。実機の前に、だいたいのゲインや、ギア比の符号のまちがいを確かめられます。
- `stm<ID>/true_state` に、模型の「本当の」向きと速さが出ます。`config/swerve.yaml` の `firmware_modules` で、`mech_steer_ratio` / `mech_wheel_ratio`(本当の機構のギア比)をわざとファームウェアの設定と違う値にすると、設定のまちがいがどう見えるか試せます。
- モーターの模型(`motor_no_load_speed`、`motor_time_constant`)は、実機のモーターを測った値を入れると、実機に近づきます。**最終的なゲインの調整は実機で**行います。
- `max_wheel_speed` は、STM32 が出せる速さ(`APP_SWERVE_MAX_MOTOR_SPEED × APP_SWERVE_WHEEL_RATIO`)以下にします。超えると、指令ほど速く走りません(このシミュレーションで確認できます)。

### 2. 実機を PC から Wi-Fi で操縦する

> **STM32 には、スワーブ用のファームウェア(`make APP=swerve NODE_ID=1〜4`)を書き込みます**(`firmware/motor_node_f303k8/README.md` の「スワーブのモジュール」)。モーター 2 個の速度制御用(`APP` なし)を書き込んだ基板に対して `drive` / `swerve.launch.py` を起動しないでください。`[向き, タイヤの速さ]` の「向き」が、モーター 1 の目標速度として使われてしまいます。

```
【PC】コンソール(WASD)/ ゲームパッド ── cmd_vel_teleop、停止 ──(Wi-Fi)──▶【Pi】drive(cmd_vel_mux + swerve_node + stm_bridge)─▶ STM32 × 4
【PC】コンソール ◀───────── /odom、矢印、状態(/diagnostics)──(Wi-Fi)──── 【Pi】
```

**① PC と Pi を同じ Wi-Fi につなぎ、ROS_DOMAIN_ID をそろえる**(最初に 1 回だけ)

両方のリポジトリの一番上(`~/e2igmq_test`)に `.env` を作ります。番号は 1〜101 の好きな数で、**PC と Pi で同じ**にします(会場でほかのチームと混ざらないように、0 以外にします)。

```bash
echo "ROS_DOMAIN_ID=42" > ~/e2igmq_test/.env
```

PC は `docker compose up -d dev`(または `ros`)で、コンテナを作り直すと反映されます。

**② Pi で足回りを起動する**

```bash
docker compose --profile robot up -d drive                                      # CAN のとき
STM_INTERFACE=serial:/dev/ttyACM0 docker compose --profile robot up -d drive    # USB シリアルのとき
docker compose logs -f drive                                                    # ログを見る
```

**③ PC でロボットコンソールとゲームパッドを起動する**(ゲームパッドは PC に USB か Bluetooth でつなぐ)

```bash
ros2 launch swerve_drive teleop.launch.py              # コンソール + ゲームパッド
ros2 launch swerve_drive teleop.launch.py joy:=false   # コンソールだけ(WASD で操縦)
```

ゲームパッドは、**LB を押しながら**左スティックで移動、右スティックで回転します。コンソールの「状態」に Pi の `stm_bridge` や足回りの項目が並び、「ロボット」に矢印が出れば、Wi-Fi の通信もできています。

**最初はタイヤを浮かせて**、少しずつ試してください。

#### Wi-Fi でつながらないとき

| 症状 | 確認すること |
|---|---|
| PC で `ros2 topic list` に `/odom` が出ない | PC と Pi の `ROS_DOMAIN_ID` が同じか(`echo $ROS_DOMAIN_ID`)、同じ Wi-Fi か |
| 同じ設定なのに見えない | Fedora のファイアウォール(上の README の「Linux(Fedora など)の PC の場合」)。Wi-Fi のルーターの「AP アイソレーション(プライバシーセパレーター)」が有効だと、Wi-Fi の機器どうしで通信できない |
| それでも見えない(マルチキャストが届かない Wi-Fi) | `.env` に `ROS_STATIC_PEERS=相手の IP アドレス` を足す(PC には Pi の、Pi には PC の IP) |
| 操縦がカクカクする、遅れる | 電波が混んでいる。5 GHz の Wi-Fi にする、ルーターを近くに置く |

**安全のしくみ**:Wi-Fi が切れて `/cmd_vel` が 0.5 秒届かなければ、`swerve_node` がタイヤを止めます(さらに STM32 も、指令が 0.1 秒届かなければ止まります)。LB を離したときも止まります。

### 3. 1 台で全部動かす(机の上のテスト)

ゲームパッドを、足回りを動かすコンピューターに直接つなぐときは、`joy:=true` を付けます。

```bash
ros2 launch swerve_drive swerve.launch.py joy:=true can_interface:=serial:/dev/ttyACM0
```

## ギア比と寸法を入れる(設定画面)

```bash
ros ros2 run swerve_drive drive_setup      # ホストで(コンテナの中なら ros2 run swerve_drive drive_setup)
```

STM32 のギア比・エンコーダのカウント数・モーターの上限と、モジュールの間隔・タイヤの半径を入れて「保存」すると、
`firmware/motor_node_f303k8/Core/Inc/app_config.h` と `config/swerve.yaml` の値だけを書き換えます(コメントやほかの行はそのまま)。

- カウント数は「PPR × 4 × 減速比」の欄に入れて「計算して入れる」を押すと計算できます(例:775 用ホールエンコーダ 16 PPR、減速比 50 → 3200)。
- タイヤの速さの上限(`max_wheel_speed`)は、STM32 が出せる速さ(モーターの上限 × タイヤのギア比)から自動で決めます。画面の下に、ロボットの最高速度も出ます。
- モジュールの数と並べ方も、ここで変えられます(下の「モジュールの数を変える」)。
- 保存したら、STM32 は書き込み直し(`make APP=swerve NODE_ID=… flash`)、Pi / PC は起動し直します。`./sim.sh fw` なら、起動し直すだけで両方に反映されます。

## モジュールの数を変える

モジュールの数は `config/swerve.yaml` の 4 つの並び(`module_names`、`device_ids`、`module_x`、`module_y`)の長さで決まります。**4 つの並びの数をそろえれば、2 個以上なら何個でも動きます**(足回りの計算、オドメトリ、シミュレーション、ロボットコンソールは、全部その数に合わせて動きます)。

いちばん簡単なのは、設定画面を使う方法です。

1. `ros ros2 run swerve_drive drive_setup` を開く
2. 「モジュールの数」で並べ方を選ぶ(2 個:前後 / 3 個:三角形 / 4 個:四隅 / 6 個:左右に 3 個ずつ)
3. 前後・左右の間隔を入れる → 数や間隔を変えるたびに、表(名前・ID・位置)がすぐ作り直される
4. 表は直接書き換えてもよい(「行を足す」「選んだ行を消す」で、5 個などほかの数にもできる)。書き換えたあとは間隔を変えても表はそのまま(「表を作り直す」で戻せる)
5. 「保存」(ID の重なりなどのまちがいがあれば、保存する前に教えてくれる)

そのあと:

- **シミュレーション**:`./sim.sh` を起動し直すだけで、新しい数で動きます(`./sim.sh fw` も同じ)。
- **実機**:STM32 をモジュールごとに、表の ID を `NODE_ID` にして書き込みます(例:3 個なら `NODE_ID=1`、`2`、`3`)。STM32 のプログラムはモジュール 1 個分なので、数を変えても中身は同じです。

決まり:

- 2 個以上(1 個だと、ロボットの回転が計算できません)。全部を同じ位置にはできません。
- 名前は半角の英数字と `_`、ID は 1〜255 で重ならないようにします。
- 2 個のときは、前後(または左右)の 2 個だけで車体を支えることになるので、キャスターなどを足します。

## ロボットに合わせて変えるところ(`config/swerve.yaml`)

| 設定 | 中身 |
|---|---|
| `module_x` / `module_y` | ロボットの中心から各モジュールまでの距離 [m]。前と左がプラス |
| `wheel_radius` | タイヤの半径 [m] |
| `max_wheel_speed` | タイヤの速さの上限 [rad/s]。超えそうなときは、全部のモジュールを同じ割合で遅くします |
| `module_names` | 各モジュールの名前(ログや状態の表示に使う) |
| `device_ids` | 各モジュールの STM32 の ID |
| `cosine_scale` | 向きが目標からずれている間は、Pi でもタイヤを遅くします。STM32(`APP=swerve`)が 1 ms ごとに同じことをするので、ふつうは `false` |

変えたら、`colcon build` し直してから起動します。

## これからやること

- **STM32 側**:差動ミキシングと向きの制御は `firmware/motor_node_f303k8`(`APP=swerve`)にあります。絶対角度センサーを付けたら、`app_swerve.c` の `update_module_angle()` を書き換えます。
- **自動操縦**:`robot_nav`(Nav2)で、シミュレーションでは試せます。実機で試す・Pi で動かすのはこれから。
- **オドメトリの精度**:タイヤが滑るとずれるので、IMU を足して robot_localization で合成できます(`./sim.sh imu`、実機は `imu:=true`。`publish_tf: false` は起動ファイルが自動でやる。[robot_nav の README](../robot_nav/README.md) の「IMU」)。
