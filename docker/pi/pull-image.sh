#!/usr/bin/env bash
# Pi で実行する:GitHub が作った最新の Pi 用イメージを取ってきて、compose.yaml が使う名前を付ける。
#   ./docker/pi/pull-image.sh                    # 本番用(drive)の最新(main)のイメージ
#   ./docker/pi/pull-image.sh jazzy-<コミットID>   # 本番用の、特定のコミットのイメージ(古い版に戻すとき)
#   ./docker/pi/pull-image.sh dev                # Pi の上で開発する用(pi-dev。./docker/pi/dev.sh で使う)
set -euo pipefail

if [ "${1:-}" = dev ]; then
    SRC="ghcr.io/e2527/e2igmq_test/ros2:jazzy-pi-dev"
    DST="robocon/ros2:jazzy-pi-dev"
    NEXT="./docker/pi/dev.sh"
else
    SRC="ghcr.io/e2527/e2igmq_test/ros2:${1:-jazzy}"
    DST="robocon/ros2:jazzy"
    NEXT="docker compose --profile robot up -d drive"
fi

docker pull "$SRC"
docker tag "$SRC" "$DST"
echo "$DST を更新しました。起動し直すには: $NEXT"
