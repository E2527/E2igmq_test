# robot_gazebo(Gazebo でシミュレーションする)

今までのシミュレーション(`./sim.sh`)の「世界」の部分を、**Gazebo(Harmonic)** にまかせるパッケージです。
シミュレーター(ロボットコンソール)、Nav2、AMCL、動作チェック、わざと故障させる機能は、そのまま使えます。

```bash
./sim.sh gz              # Gazebo の 3D の画面も開く
./sim.sh gz nav          # 自動操縦も(./sim.sh gz check で動作チェックも)
./sim.sh gznogui nav     # Gazebo を画面なしで動かす(軽い)
./sim.sh omni gz         # オムニでも同じ
```

## 今までのシミュレーションとの違い

| | `./sim.sh`(今まで) | `./sim.sh gz`(Gazebo) |
|---|---|---|
| ロボットの動き | オドメトリ + 滑り・向きのずれで計算 | Gazebo の物理(壁や障害物に**ぶつかると止まる**) |
| LiDAR | 2D の地図から計算(fake_lidar) | Gazebo の `gpu_lidar`(3D の形と高さで当たる) |
| 画面 | シミュレーター(と rviz2) | + Gazebo の 3D の画面 |
| 重さ | 軽い | 重い(ノート PC だと、画面なしの `gznogui` がおすすめ) |

タイヤの動き(スワーブの向き、オムニの車輪)は、今までどおり `fake_modules`(または `./sim.sh fw` のファームウェア)が計算します。
Gazebo のロボットは**タイヤのない箱**で、床との摩擦を 0 にして、足回りが「こう動いた」という速さ(`/odom` の速さ)で体ごとすべらせます。
そのため、スワーブでもオムニでも同じように動きます。

## しくみ

```
足回り(swerve_node + fake_modules)──/odom の速さ──▶ gz_link ──(滑り・ずれを足す)──▶ Gazebo のロボット
                                                                              │
シミュレーター ◀── /sim/truth ── sim_world_node ◀── /sim/gz_truth ◀── gz_link ◀── 本当の位置
AMCL・Nav2   ◀── /scan ───────────────────────────── gz_link ◀── Gazebo の LiDAR(時刻を付け直す)
シミュレーターの「置き直す」「障害物を置く」 ──▶ gz_link ──(gz service)──▶ Gazebo
```

| ファイル | 中身 |
|---|---|
| `robot_gazebo/sdf.py` | フィールドのファイル(`field_map/fields/*.yaml`)から Gazebo の世界(SDF)を作る。箱・円・多角形と高さ、まわりの壁、ロボット(LiDAR 付き)。ROS なし、`test/test_sdf.py` |
| `robot_gazebo/gz_link.py` | Gazebo と今までのシミュレーションをつなぐノード(速さ、本当の位置、LiDAR、置き直し、障害物、故障) |
| `robot_gazebo/gz_commands.py` | `gz_link` が Gazebo に送るものの計算(ROS なし、テストあり) |
| `launch/gazebo.launch.py` | 世界を `/tmp/robot_gazebo/フィールドの名前.sdf` に作って、`gz sim`、`ros_gz_bridge`、`gz_link` を起動する |

- フィールドのファイルを書き換えたら、起動し直すと Gazebo の世界も作り直されます。
- 世界だけ見たいとき: `ros2 run robot_gazebo make_world example > /tmp/field.sdf` → `gz sim /tmp/field.sdf`
- Gazebo は自分の時計(シミュレーションの時刻)で動きますが、ほかのノードはふつうの時計なので、`gz_link` が時刻を付け直します(`use_sim_time` は使いません)。

## わざと故障させる(シミュレーションタブ)

| 故障 | Gazebo のとき |
|---|---|
| タイヤの滑り / 向きのずれ | Gazebo のロボットに送る速さに足す(今までと同じ) |
| LiDAR のばらつき | Gazebo の LiDAR(ばらつき 1 cm)に足す |
| STM32 を止める / NaN / 状態を落とす | 今までどおり `fake_modules` が起こす |
| 障害物を置く | Gazebo に円柱(高さ 0.5 m)を出す |

## 入っていないとき・動かないとき

- Gazebo と `ros_gz` は、開発用コンテナに入っています(`docker/Dockerfile` の `nav2-minimal-tb3-sim` が一緒に入れる)。`gz sim` が見つからないと言われたら、コンテナを作り直してください。Pi のイメージには入れません(`docker/Dockerfile.pi` の `SKIP_KEYS`)。
- 画面がとても遅いときは `./sim.sh gznogui` で。LiDAR の計算には画面の部品(OpenGL)を使うので、画面なしでも少し重いです。
- ロボットが動かない: `ros2 topic echo /model/robot/cmd_vel`(速さが送られているか)、`ros2 topic hz /gz/scan`(LiDAR が届いているか)を見てください。
