#!/usr/bin/env bash
# 走りの記録(rosbag)を流して、ロボットコンソール(見るだけ)で見直す(swerve_drive の bag_replay)
#
#   ./replay.sh                       … 記録の一覧(ros2_ws/bags/)
#   ./replay.sh latest                … 一番新しい記録を流す
#   ./replay.sh robot_20261210_1530   … 名前(の先頭)で選んで流す
#   ./replay.sh latest --rate 0.5     … ゆっくり流す(後ろは ros2 bag play にそのまま渡す。
#                                        --start-offset 30 で 30 秒目から、など)
#
# 流している間、このターミナルで: スペース = 一時停止 / 再開、→ = 1 つ進める、↑ ↓ = 速く・遅く。
# 記録するのは、ロボットコンソールの「⏺ 記録」(Pi の記録は ros2_ws/bags/ にコピーしてから流す。
# ros2_ws/bags/README.md)。
# ROS の通信はこの PC の中だけにして、番号も変えるので、記録の中の指令が本物のロボットに届くことはない。
set -euo pipefail
cd "$(dirname "$(readlink -f "$0")")"

exec ./dev.sh bash -c 'cd /root/ros2_ws && colcon build --symlink-install --packages-up-to swerve_drive >/dev/null \
    && source install/setup.bash && exec ros2 run swerve_drive bag_replay "$@"' replay "$@"
