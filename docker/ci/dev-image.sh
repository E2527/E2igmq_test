#!/usr/bin/env bash
# CI で使う:開発用のイメージ(robocon/ros2:jazzy-dev)を、GitHub のイメージ置き場(ghcr.io)で使い回す
#
#   ./docker/ci/dev-image.sh name          … 今の部品に合うイメージの名前を出す
#   ./docker/ci/dev-image.sh ensure <名前>  … 置き場になければ、作って置く(あれば何もしない)
#   ./docker/ci/dev-image.sh load <名前>    … 置き場から取ってくる(取れなければ、ここで作る)
#
# 毎回 900 MB くらいの部品(ROS 2、MoveIt、Nav2 など)を入れ直すと、ダウンロードの速さしだいで
# 3〜27 分かかっていたため。.github/workflows/docker-ros2.yml が使う(PC で実行する必要はない)。
#
# 名前には、部品を決めるファイルの中身から計算した値と、週の番号を入れる:
#   - Dockerfile や package.xml を変えたら名前が変わるので、古い部品のままテストが通ってしまわない
#   - 週が変わると 1 回作り直すので、ROS 2 や Ubuntu の更新も取り込まれる
set -euo pipefail
cd "$(dirname "$(readlink -f "$0")")/../.."

LOCAL="robocon/ros2:jazzy-dev"      # compose.yaml の dev が使う名前

image_name() {
    local repo hash
    repo="${GITHUB_REPOSITORY:-e2527/e2igmq_test}"
    # ros2_ws/src のコードは実行するときに共有するので、部品が決まる package.xml だけを見る
    hash=$({ printf '%s\n' docker/Dockerfile docker/entrypoint.sh
             find ros2_ws/src -name package.xml; } | LC_ALL=C sort | xargs sha256sum \
           | sha256sum | cut -c1-16)
    # イメージの名前は小文字でないといけない
    echo "ghcr.io/${repo,,}/ros2:ci-dev-$(date -u +%G-w%V)-$hash"
}

case "${1:-}" in
    name)
        image_name
        ;;
    ensure)
        if docker manifest inspect "$2" >/dev/null 2>&1; then
            echo "あるので、作りません: $2"
            exit 0
        fi
        echo "ないので、作って置きます: $2"
        docker compose build dev
        docker tag "$LOCAL" "$2"
        docker push --quiet "$2"
        ;;
    load)
        if [ -n "${2:-}" ] && docker pull --quiet "$2"; then
            docker tag "$2" "$LOCAL"
            echo "置き場のイメージを使います: $2"
        else
            echo "::warning::置き場からイメージを取れないので、ここで作ります(時間がかかります)"
            docker compose build dev
        fi
        ;;
    *)
        echo "使い方: $0 name | ensure <名前> | load <名前>" >&2
        exit 1
        ;;
esac
