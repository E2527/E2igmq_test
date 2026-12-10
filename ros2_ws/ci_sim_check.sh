#!/usr/bin/env bash
# 自動操縦の動作チェック(16 ケース)を、画面なしで走らせて、合否を終了コードで返す(CI 用)
#
#   ./ci_sim_check.sh            … スワーブ(dev コンテナの中の ~/ros2_ws で)
#   ./ci_sim_check.sh omni       … オムニ(後ろの引数は ./sim.sh にそのまま渡す。例: ./ci_sim_check.sh 15 x3)
#   ホストからは docker compose run --rm simcheck(compose.yaml)
#
#   CI_SIM_PRESET … 計算の重さの組み合わせ(load_settings.py の PRESETS の名前)。空なら標準。
#                   CI の機械は PC より遅いので、GitHub Actions では「おすすめ(軽い)」にしている
#   CI_SIM_TIMEOUT … これだけたっても終わらなければ止める [s](既定 1800 = 30 分)
#
# 終了コード: 0 = 全部合格(飛ばしたものはあってよい)、1 = 不合格がある・終わらなかった
# 結果は ros2_ws/check_results/ci/、ログは ros2_ws/logs/ に残る(CI ではまとめて保存する)
set -eo pipefail
cd "$(dirname "$(readlink -f "$0")")"

# ROS の通信を、このコンピューターの中だけにする。番号もふだん(.env の ROS_DOMAIN_ID)と変える。
# 同じネットワークに実機のロボットがいても、シミュレーションの指令が届かないように
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_DOMAIN_ID="${CI_ROS_DOMAIN_ID:-87}"
unset ROS_STATIC_PEERS

# 結果と設定は、ふだんのもの(check_results/、robot_config/)とまぜない
export CHECK_DIR="$PWD/check_results/ci"
rm -rf "$CHECK_DIR"
mkdir -p "$CHECK_DIR"
config_dir=$(mktemp -d)
export ROBOT_CONFIG_DIR="$config_dir"
trap 'rm -rf "$config_dir"' EXIT

if [ -n "${CI_SIM_PRESET:-}" ]; then
    # 先にビルドしておかないと、load_settings を読み込めない(sim.sh もビルドするが、変わっていなければ数秒)
    colcon build --symlink-install --packages-up-to swerve_drive >/dev/null
    source install/setup.bash
    python3 - "$CI_SIM_PRESET" "$config_dir" <<'EOF'
import sys

from swerve_drive import load_settings as ls

name, directory = sys.argv[1], sys.argv[2]
if name not in ls.PRESETS:
    sys.exit(f'CI_SIM_PRESET={name} はありません({", ".join(ls.PRESETS)})')
with open(ls.sim_path(directory), 'w', encoding='utf-8') as f:
    f.write(ls.dump_sim(ls.PRESETS[name]))
print(f'計算の重さ: {name}')
EOF
fi

status=0
timeout --signal=INT --kill-after=30 "${CI_SIM_TIMEOUT:-1800}" ./sim.sh check headless "$@" || status=$?
if [ "$status" -eq 124 ]; then
    echo "動作チェックが ${CI_SIM_TIMEOUT:-1800} 秒たっても終わりませんでした" >&2
fi

report=$(ls -t "$CHECK_DIR"/check_*.txt 2>/dev/null | head -1 || true)
if [ -z "$report" ]; then
    echo "動作チェックの結果がありません(シミュレーターが途中で止まったか、始められなかった)" >&2
    exit 1
fi
echo
cat "$report"
# 2 行目: 「終わりました: 合格 15、不合格 0、飛ばした 2」
line=$(sed -n 2p "$report")
passed=$(echo "$line" | sed -nE 's/.*合格 ([0-9]+)、不合格.*/\1/p')
failed=$(echo "$line" | sed -nE 's/.*不合格 ([0-9]+).*/\1/p')
if [ -z "$passed" ] || [ -z "$failed" ] || [ "$passed" -eq 0 ] || [ "$failed" -ne 0 ]; then
    echo "動作チェック: 不合格があります" >&2
    exit 1
fi
echo "動作チェック: 全部合格"
