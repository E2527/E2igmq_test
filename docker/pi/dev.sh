#!/usr/bin/env bash
# Pi で実行する:Pi の上で開発する用のコンテナ ros_pi_dev を起動して、中に入る(#28)
#
#   ./docker/pi/dev.sh              … 起動して、コンテナの bash に入る
#   ./docker/pi/dev.sh <コマンド>   … 起動して、コンテナでコマンドを実行する
#                                      (例: ./docker/pi/dev.sh colcon build --symlink-install)
#
# コンテナの中の ~/ros2_ws は、Pi のリポジトリの ros2_ws そのもの(compose.yaml の pi-dev)。
# Pi でコードを直したら、中で colcon build --symlink-install し直すだけで試せる。
# イメージは ./docker/pi/pull-image.sh dev で取ってくる。
set -euo pipefail
cd "$(dirname "$(readlink -f "$0")")/../.."

if ! docker image inspect robocon/ros2:jazzy-pi-dev >/dev/null 2>&1; then
    echo "開発用のイメージがありません。先に ./docker/pi/pull-image.sh dev で取ってきてください" >&2
    exit 1
fi

# 本番の drive が動いていると、同じ STM32 を取り合う(どちらの指令が届くかわからなくなる)ので、止めるか聞く
if [ -n "$(docker compose --profile robot ps -q drive 2>/dev/null)" ]; then
    read -r -p "本番の足回り(drive)が動いています。止めますか? [y/N] " answer
    case "$answer" in
        y | Y) docker compose --profile robot stop drive ;;
        *) echo "drive は動かしたままにします。開発用のほうで足回りや stm_bridge を起動しないでください" >&2 ;;
    esac
fi

# 止まっていれば起動する(compose.yaml やイメージを変えたときは作り直される)
docker compose --profile pi-dev up -d pi-dev

tty=-i
if [ -t 0 ] && [ -t 1 ]; then
    tty=-it
fi
if [ $# -eq 0 ]; then
    exec docker exec "$tty" ros_pi_dev bash
fi
# entrypoint.sh が ROS とワークスペースの setup.bash を読み込んでからコマンドを実行する
exec docker exec "$tty" ros_pi_dev /entrypoint.sh "$@"
