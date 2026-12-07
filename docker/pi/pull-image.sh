#!/usr/bin/env bash
# Pi で実行する:GitHub が作った最新の Pi 用イメージを取ってきて、compose.yaml が使う名前を付ける。
#   ./docker/pi/pull-image.sh                    # 最新(main)のイメージ
#   ./docker/pi/pull-image.sh jazzy-<コミットID>   # 特定のコミットのイメージ(古い版に戻すとき)
set -euo pipefail

SRC="ghcr.io/e2527/e2igmq_test/ros2:${1:-jazzy}"
DST="robocon/ros2:jazzy"

docker pull "$SRC"
docker tag "$SRC" "$DST"
echo "$DST を更新しました。起動し直すには: docker compose --profile robot up -d drive"
