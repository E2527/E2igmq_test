#!/usr/bin/env bash
# ./robo check の本体:PC と Pi の通信を、つながる順に調べて、日本語で教える
#
# 読むだけで、何も変えない(共有を有効にする、中継を許可する、コンテナを起動する、などはしない)。
# 直し方は、それぞれの「→」に書く。たいていは ./pi.sh で直る。
#
# 調べる順番(前がだめだと、あとは調べられないので、そこで止める):
#   1. PC:有線 LAN、共有(pi-share)、ファイアウォールのゾーン、.env の ROS_DOMAIN_ID、開発コンテナ
#   2. Pi が見つかるか(ping)、ssh で入れるか
#   3. Pi:リポジトリ、.env、時計、インターネット、Docker、動いているコンテナ、USB シリアル
#   4. ROS 2:Pi のノードが、PC から見えるか
set -uo pipefail
cd "$(dirname "$(readlink -f "$0")")/.."
source tools/pi_common.sh

n_ng=0
n_warn=0
section() { printf '\n【%s】\n' "$*"; }
ok() { printf '  ✅ %s\n' "$*"; }
warn() { printf '  ⚠️  %s\n' "$*"; n_warn=$((n_warn + 1)); }
ng() { printf '  ❌ %s\n' "$*"; n_ng=$((n_ng + 1)); }
hint() { printf '     → %s\n' "$*"; }
info() { printf '  ・ %s\n' "$*"; }

# ここで止めて、まとめを出す(前の項目がだめで、先を調べられないとき)
finish() {
    printf '\n'
    if [ "$n_ng" -eq 0 ] && [ "$n_warn" -eq 0 ]; then
        echo 'まとめ: 全部 OK です。'
    else
        echo "まとめ: だめ ${n_ng} 個、注意 ${n_warn} 個。上の「→」から直してください。"
    fi
    [ "$n_ng" -eq 0 ]
    exit
}

# ---------------------------------------------------------------- 1. PC
section 'PC'

if ! command -v nmcli >/dev/null; then
    ng 'nmcli がありません(NetworkManager の PC で使います)'
    finish
fi

iface=$(wired_iface)
if [ -z "$iface" ]; then
    ng '有線 LAN が見つかりません'
    hint '.env に PI_IFACE=名前 を書いてください(名前は nmcli device の TYPE が ethernet のもの)'
    finish
fi
state=$(nmcli -t -f DEVICE,STATE device | awk -F: -v d="$iface" '$1 == d {print $2}')
case "$state" in
    unavailable)
        ng "有線 LAN($iface)に信号がきていません"
        hint 'LAN ケーブルが PC と Pi の両方にささっているか、Pi の電源が入っているか確かめてください'
        finish
        ;;
    connected) ok "有線 LAN($iface)がつながっています" ;;
    *)
        warn "有線 LAN($iface)の状態が「${state:-不明}」です"
        hint './pi.sh で共有を有効にします'
        ;;
esac

if ! nmcli -t -f NAME connection show | grep -qx "$CON"; then
    ng "共有の設定($CON)がありません"
    hint './pi.sh で作ります(最初の 1 回だけ聞かれます)'
    finish
fi
active=$(nmcli -t -f GENERAL.CONNECTION device show "$iface" | cut -d: -f2-)
if [ "$active" = "$CON" ]; then
    ok "共有($CON)が有効です"
else
    ng "共有($CON)が有効になっていません(今は「${active:-なし}」)"
    hint './pi.sh で有効にします'
    finish
fi

zone=$(nmcli -g connection.zone connection show "$CON")
if [ "$zone" = trusted ]; then
    ok 'ファイアウォールのゾーンが trusted です(ROS 2 の通信を通す)'
else
    ng "ファイアウォールのゾーンが「${zone:-既定}」です。ROS 2 の通信が止められます"
    hint './pi.sh で trusted に変えます(聞かれたら y)'
fi

pc_domain=$(env_value ROS_DOMAIN_ID)
if [ -n "$pc_domain" ]; then
    ok "PC の .env の ROS_DOMAIN_ID は $pc_domain です"
else
    warn 'PC の .env に ROS_DOMAIN_ID がありません(0 として動きます)'
    hint 'Pi と同じ番号を .env に書いてください(例: ROS_DOMAIN_ID=42)'
fi

dev_running=false
if docker inspect -f '{{.State.Running}}' ros_dev 2>/dev/null | grep -qx true; then
    dev_running=true
    dev_domain=$(docker exec ros_dev printenv ROS_DOMAIN_ID 2>/dev/null)
    if [ "${dev_domain:-0}" = "${pc_domain:-0}" ]; then
        ok '開発コンテナ(ros_dev)が動いています'
    else
        ng "開発コンテナの ROS_DOMAIN_ID(${dev_domain:-なし})が、.env(${pc_domain:-なし})と違います"
        hint '.env を変えたあと、コンテナを作り直していません。docker compose up -d dev で作り直します'
    fi
else
    info '開発コンテナ(ros_dev)は止まっています(ROS 2 のノードの確認はしません)'
    hint '確かめたいときは、ros を一度実行してコンテナを起動してから、もう一度 ./robo check'
fi

# ---------------------------------------------------------------- 2. Pi を探す
section 'Pi を探す'

ip=''
for _ in 1 2 3 4 5; do
    ip=$(reachable_pi "$iface") && break
    sleep 2
done
if [ -z "$ip" ]; then
    ng 'Pi が見つかりません(ping が返ってきません)'
    hint 'Pi を起動した直後なら、1〜2 分待ってからもう一度。Pi の LAN の口のランプも確かめてください'
    finish
fi
ok "Pi が見つかりました($ip)"

user=$(env_value PI_USER)
if [ -z "$user" ]; then
    ng '.env に PI_USER(Pi のユーザー名)がありません'
    hint './pi.sh を一度実行すると、聞かれて .env に書かれます'
    finish
fi

# ssh の接続を 1 本だけ作って使い回す(パスワードを何度も聞かれないように)
sock_dir=$(mktemp -d)
pi_ssh() {
    ssh -o ConnectTimeout=5 -o ControlMaster=auto -o ControlPath="$sock_dir/%C" \
        -o ControlPersist=60 "$user@$ip" "$@"
}
cleanup() {
    ssh -o ControlPath="$sock_dir/%C" -O exit "$user@$ip" >/dev/null 2>&1
    rm -rf "$sock_dir"
}
trap cleanup EXIT

if ! pi_ssh true; then
    ng "ssh で Pi に入れません($user@$ip)"
    hint 'ユーザー名(.env の PI_USER)とパスワードを確かめてください。./pi.sh で入れるかも試してください'
    finish
fi
ok "ssh で入れます($user)"

# ---------------------------------------------------------------- 3. Pi の中
section 'Pi の中'

# Pi で 1 回だけ調べて、「名前=値」の行で返してもらう(ssh を何度も往復しないように)
pc_time=$(date +%s)
report=$(pi_ssh bash -s <<'EOF'
cd ~/e2igmq_test 2>/dev/null || { echo repo=no; exit 0; }
echo repo=yes
echo "domain=$(sed -n 's/^ROS_DOMAIN_ID=//p' .env 2>/dev/null | tail -n 1 | tr -d "\"'")"
echo "commit=$(git rev-parse --short HEAD 2>/dev/null)"
echo "time=$(date +%s)"
ping -c 1 -W 2 1.1.1.1 >/dev/null 2>&1 && echo net=yes || echo net=no
getent hosts github.com >/dev/null 2>&1 && echo dns=yes || echo dns=no
if docker info >/dev/null 2>&1; then
    echo docker=yes
    echo "running=$(docker compose --profile robot --profile bridge --profile pi-dev \
        ps --status running --services 2>/dev/null | paste -sd ' ')"
else
    echo docker=no
fi
echo "serial=$(ls /dev/ttyACM* /dev/ttyUSB* 2>/dev/null | paste -sd ' ')"
EOF
)
pi_value() { sed -n "s/^$1=//p" <<<"$report" | head -n 1; }

if [ "$(pi_value repo)" != yes ]; then
    ng 'Pi に ~/e2igmq_test がありません'
    hint 'docs/raspberry_pi.md の「最初の 1 回だけ」(git clone → .env → pull-image.sh)'
    finish
fi

pi_domain=$(pi_value domain)
if [ "${pi_domain:-0}" = "${pc_domain:-0}" ]; then
    ok "Pi の ROS_DOMAIN_ID も ${pi_domain:-0} で、PC と同じです"
else
    ng "ROS_DOMAIN_ID が PC(${pc_domain:-なし})と Pi(${pi_domain:-なし})で違います"
    hint 'Pi の ~/e2igmq_test/.env を PC と同じ番号にして、Pi のコンテナを起動し直してください'
fi

pc_commit=$(git rev-parse --short HEAD)
pi_commit=$(pi_value commit)
if [ "$pi_commit" = "$pc_commit" ]; then
    ok "PC と Pi のリポジトリは同じコミットです($pc_commit)"
else
    info "リポジトリのコミットが違います(PC: $pc_commit、Pi: ${pi_commit:-不明})"
    hint '合わせるときは、Pi で git pull(イメージも新しくするなら ./docker/pi/pull-image.sh)'
fi

pi_time=$(pi_value time)
if [ -n "$pi_time" ]; then
    diff=$((pi_time - pc_time))
    diff=${diff#-}
    if [ "$diff" -le 2 ]; then
        ok "Pi の時計は PC とほぼ同じです(ずれ ${diff} 秒)"
    else
        warn "Pi の時計が PC と ${diff} 秒ずれています(rviz2 の表示や記録の時刻がおかしくなります)"
        hint 'Pi は時計の電池がないので、インターネットにつながると合います。下の「インターネット」を先に直してください'
    fi
fi

if [ "$(pi_value net)" = yes ] && [ "$(pi_value dns)" = yes ]; then
    ok 'Pi からインターネットに出られます'
elif [ "$(pi_value net)" = yes ]; then
    warn 'Pi からインターネットに出られますが、名前(github.com)が引けません'
    hint 'Pi を起動し直すか、./pi.sh で共有をつなぎ直してください'
else
    warn 'Pi からインターネットに出られません(イメージの更新や git pull ができません)'
    hint 'PC を再起動すると中継の許可が消えます。./pi.sh で入れ直します(sudo のパスワードを聞かれます)'
fi

running=$(pi_value running)
if [ "$(pi_value docker)" != yes ]; then
    ng 'Pi で Docker が使えません'
    hint 'Pi で sudo systemctl status docker を見てください。ユーザーが docker グループに入っているかも確かめます'
    finish
fi
if [ -n "${running// /}" ]; then
    ok "Pi で動いているもの: $running"
else
    info 'Pi でロボットのプログラム(drive / stm-bridge / pi-dev)は動いていません'
fi

serial=$(pi_value serial)
if [ -n "${serial// /}" ]; then
    ok "Pi に USB シリアルがあります: $serial"
else
    info 'Pi に USB シリアル(/dev/ttyACM* など)はありません(STM32 を USB でつないでいない)'
fi

# ---------------------------------------------------------------- 4. ROS 2
section 'ROS 2(Pi のノードが PC から見えるか)'

service=''
for s in drive stm-bridge pi-dev; do
    if [[ " $running " == *" $s "* ]]; then
        service=$s
        break
    fi
done
if [ -z "$service" ]; then
    info 'Pi でノードが動いていないので、調べません'
    hint '動かすときは、ロボットを持ち上げて安全を確かめてから、Pi で docker compose --profile robot up -d drive'
    finish
fi
if [ "$dev_running" != true ]; then
    info 'PC の開発コンテナが止まっているので、調べません'
    finish
fi

# 見つけるのに数秒かかるので、両方とも少し待つ(--spin-time)。デーモンの古い記録は使わない
pi_nodes=$(pi_ssh "cd ~/e2igmq_test && docker compose --profile robot --profile bridge --profile pi-dev \
    exec -T $service /entrypoint.sh ros2 node list --no-daemon --spin-time 3" 2>/dev/null | sort -u)
pc_nodes=$(docker exec ros_dev /entrypoint.sh ros2 node list --no-daemon --spin-time 5 2>/dev/null \
    | sort -u)
if [ -z "$pi_nodes" ]; then
    warn "Pi の中でも、ノードが見えません($service)"
    hint "Pi で docker compose --profile robot logs --tail 50 $service を見てください"
    finish
fi
missing=$(comm -23 <(echo "$pi_nodes") <(echo "$pc_nodes"))
total=$(echo "$pi_nodes" | wc -l)
if [ -z "$missing" ]; then
    ok "Pi のノード ${total} 個が、全部 PC から見えます"
else
    ng "Pi のノード ${total} 個のうち、$(echo "$missing" | wc -l) 個が PC から見えません"
    echo "$missing" | head -n 5 | sed 's/^/       /'
    hint 'ゾーン(上の PC の項目)と ROS_DOMAIN_ID を確かめてください。docs/troubleshooting.md も見てください'
fi

finish
