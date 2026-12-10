# bags — 走りの記録(rosbag)

ここに、`bag_recorder` が記録した**走りの記録**がたまります(git には入れません)。
rosbag は、ROS のトピック(位置・指令・LiDAR・地図・状態・ログなど)を、時刻つきでまるごと保存したものです。
あとで流すと、そのときと同じトピックがもう一度出るので、ロボットコンソールで走りを見直せます。
「どこでずれたか」「どこで止まったか」「指令と実際の速さの差」などを、あとから確かめるのに使います。

テキストのログ(`ros2_ws/logs/`)は「何が起きたか」の文です。こちらは「どう動いたか」を絵で見直すためのものです。

## 記録する

1. 足回りを起動する(実機は Pi の `drive`、シミュレーションは `./sim.sh`)。
2. ロボットコンソールの道具バーの **「⏺ 記録」** を押す。押している間は `● 1:23  45.6 MB` のように、時間と大きさが出る。
3. 終わったら **「■ 記録を止める」** を押す。

- **ボタンを押すまでは記録しません**(いつも記録すると、SD カードがすぐいっぱいになるため)。
- 記録するのは、**足回りと同じ機械**です(実機なら Pi)。PC で記録すると、Wi-Fi が切れた間のことが抜けるためです。
- **30 分たつと自動で止まります**。ディスクの空きが 500 MB より少ないときは、始めない・止めます。
- 古い記録は、新しい **20 個**だけ残して、記録を始めるときに消します(残したいものは、別の場所にコピーしておく)。
- 1 分で、だいたい数 MB〜十数 MB です。いちばん大きいのは LiDAR の点(`/scan`)です。

| フォルダの名前 | いつできる |
|---|---|
| `sim_<日付>_<時刻>/` | シミュレーション(`./sim.sh`)で記録したとき |
| `robot_<日付>_<時刻>/` | ロボット(Pi)で記録したとき。Pi の `~/e2igmq_test/ros2_ws/bags/` にできる |

1 つの記録は 1 つのフォルダです(中に `metadata.yaml` と、データの `.mcap` ファイルがあります)。
フォルダごとコピー・削除します。

## 見直す(流す)

**ホストのターミナル**で:

```bash
./replay.sh                 # 記録の一覧(上が新しい)
./replay.sh latest          # 一番新しい記録を流す
./replay.sh sim_20261210    # 名前(の先頭)で選ぶ。その中で一番新しいもの
./replay.sh latest --rate 0.5          # ゆっくり流す
./replay.sh latest --start-offset 30   # 30 秒目から流す
```

- ロボットコンソールが**見るだけ**で開きます(題名に「記録の再生(見るだけ)」と出ます)。操縦や停止のボタンは効きません。
- 流している間、`./replay.sh` のターミナルで: **スペース** = 一時停止 / 再開、**→** = 1 つ進める、**↑ ↓** = 速く・遅く。
- 流し終わっても、コンソールは開いたままです。コンソールを閉じると終わります。
- **本物のロボットには届きません。** 記録には `/cmd_vel` などの指令も入っています。そのため `./replay.sh` は、ROS の通信をこの PC の中だけにして、番号(`ROS_DOMAIN_ID`)も 88 に変えてから流します。
  シミュレーションや `./console.sh` を同時に動かしていても、まざりません。

## Pi の記録を PC に持ってくる

```bash
# PC のホストのターミナルで(ユーザー名・リポジトリの場所は Pi に合わせる)
scp -r ubuntu@<Pi の IP アドレス>:e2igmq_test/ros2_ws/bags/robot_20261210_153000 ~/e2igmq_test/ros2_ws/bags/
./replay.sh robot_20261210_153000
```

## 一覧を見る・消す

```bash
cd ~/e2igmq_test/ros2_ws/bags
ls -lt                                  # 一覧(上が新しい)
du -sh *                                # それぞれの大きさ
rm -r sim_20261210_153000               # 1 つ消す(フォルダごと)
```

フォルダが root のものになっていて消せないときは、dev コンテナの中で消します(`ros rm -r /root/ros2_ws/bags/sim_20261210_153000`)。
中身をくわしく見たいときは `ros ros2 bag info /root/ros2_ws/bags/sim_20261210_153000`(トピックごとの数と時間)。

## 記録するトピック

`swerve_drive/bag_record.py` の `TOPICS` に並んでいるものと、基板の `stm<番号>/command`・`state`・`param`・`param_reply` です。

| 何を | トピック |
|---|---|
| 位置と速さ | `/odom`、`/odometry/filtered`、TF(`/tf`、`/tf_static`)、`/imu` |
| 指令 | `/cmd_vel`、`/cmd_vel_teleop`、`/cmd_vel_nav`、`/cmd_vel_mux/active`、`/drive_stop`、`/joy` |
| 足回りの矢印 | `/swerve/markers`、`/omni/markers` |
| 地図・LiDAR・自動操縦 | `/map`、`/scan`、`/amcl_pose`、`/initialpose`、`/plan`、`/goal_pose` |
| 状態・ログ | `/diagnostics`、`/rosout`、`/battery`、`/field/info`、`/log_mark` |
| シミュレーションの本当の位置 | `/sim/truth` |

LiDAR の点を記録したくない(重い・大きい)ときは、`swerve_drive/launch/drive_common.launch.py` の `bag_recorder` の `parameters` に `'scan': False` を足します(Pi はイメージを作り直す)。
