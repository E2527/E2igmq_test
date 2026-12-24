#!/usr/bin/env bash
# ゲームパッドの左スティックと十字キーでロボットを動かすだけの、小さいプログラムを起動する(PC で実行する)
# 倒した方向に進む。真横に倒すと、その場で回る。十字キーの左右でカニ歩き。離すと止まる
#
#   ./stick.sh sim   … 実機なしで試す(STM32 のふりをする。向きと速さが画面に出る)
#   ./stick.sh       … ゲームパッドも STM32 も、この PC につないで動かす(スティックを倒すとモーターが回る)
#   ./stick.sh pad   … ゲームパッドだけ PC につなぐ(STM32 は Pi。Pi では stick.launch.py joy:=false)
#
# Pi の足回り(drive)や ./console.sh とは同時に使わない。使い方は ros2_ws/src/swerve_drive/README.md の
# 「スティックで動かすだけの小さいプログラム」。Ctrl+C で止まる。
set -euo pipefail
cd "$(dirname "$(readlink -f "$0")")"

case "${1:-}" in
    sim) args=(sim:=true) ;;
    pad) args=(drive:=false) ;;
    "") args=() ;;
    *)
        echo "使い方: $0 [sim|pad]" >&2
        exit 1
        ;;
esac

exec ./dev.sh bash -c 'cd /root/ros2_ws && colcon build --symlink-install --packages-up-to swerve_drive >/dev/null \
    && source install/setup.bash && exec ros2 launch swerve_drive stick.launch.py "$@"' stick "${args[@]}"
