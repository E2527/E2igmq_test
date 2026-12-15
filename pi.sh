#!/usr/bin/env bash
# PC(Fedora)で実行する:LAN ケーブルでつないだ Raspberry Pi に入る
#
#   ./pi.sh            … 有線 LAN の共有を有効にして、Pi を探して、ssh で入る
#   ./pi.sh <コマンド>  … 入らずに、Pi でコマンドだけ実行する(例: ./pi.sh docker images)
#   ./pi.sh ip         … Pi の IP アドレスを出すだけ(scp などに使う)
#   ./pi.sh off        … 共有をやめて、足した中継の許可も消す
#
# やること(docs/raspberry_pi.md の「PC と LAN ケーブルでつなぐ」と同じ):
#   1. 有線 LAN を「ほかのコンピューターと共有」にする(pi-share。なければ聞いてから作る)。
#      その口だけファイアウォールの trusted ゾーンに入れる(Fedora は共有した口を nm-shared ゾーンに
#      入れて、ROS 2 の通信を止めるため。Wi-Fi のファイアウォールはそのまま)
#   2. Docker が中継を止めているので、有線 LAN の通信だけ通す(sudo。PC を再起動すると消えるので毎回見る)
#   3. Pi に配った IP アドレス(10.42.0.x)を探す(起動の途中なら、2 分まで待つ)
#   4. ssh で入る
#
# Pi のユーザー名は .env の PI_USER(なければ聞いて、.env に書いておく)。
# 有線 LAN の名前は、PI_IFACE(.env)がなければ自動で探す。
# どこからでも使えるように、~/.zshrc に alias pi="$HOME/e2igmq_test/pi.sh" を書いておくと便利
set -euo pipefail
cd "$(dirname "$(readlink -f "$0")")"

CON=pi-share
WAIT_S=120

# .env から 1 つだけ読む(.env 全体を読み込むと、ROS_DOMAIN_ID などまで変わってしまうので)
env_value() {
    [ -f .env ] || return 0
    sed -n "s/^$1=//p" .env | tail -n 1 | tr -d '"'"'"
}

need() {
    command -v "$1" >/dev/null || { echo "$1 がありません($2)" >&2; exit 1; }
}

# 有線 LAN の名前(PI_IFACE があればそれ、なければ nmcli で ethernet の 1 つ目)
find_iface() {
    local iface
    iface=$(env_value PI_IFACE)
    if [ -z "$iface" ]; then
        iface=$(nmcli -t -f DEVICE,TYPE device | awk -F: '$2 == "ethernet" {print $1; exit}')
    fi
    if [ -z "$iface" ]; then
        echo "有線 LAN が見つかりません(nmcli device で TYPE が ethernet のもの)。.env に PI_IFACE=名前 を書いてください" >&2
        exit 1
    fi
    echo "$iface"
}

# 1. 共有を有効にする
share_up() {
    local iface=$1
    if ! nmcli -t -f NAME connection show | grep -qx "$CON"; then
        echo "有線 LAN($iface)を「ほかのコンピューターと共有」にする設定($CON)を作ります。"
        echo "PC のインターネット(Wi-Fi)はそのまま使えます。LAN の口だけ、Pi 用になります。"
        read -r -p "作りますか? [y/N] " answer
        case "$answer" in y | Y) ;; *) echo "やめました" >&2; exit 1 ;; esac
        nmcli connection add type ethernet ifname "$iface" con-name "$CON" ipv4.method shared \
            connection.zone trusted >/dev/null
    fi
    # 前に作った pi-share は、ゾーンが trusted でないことがある(ROS 2 で Pi のノードが見えない)
    local zone
    zone=$(nmcli -g connection.zone connection show "$CON")
    if [ "$zone" != trusted ]; then
        echo "共有の口($iface)のファイアウォールのゾーンが「${zone:-既定}」なので、ROS 2 の通信が止められます。"
        echo "この口だけ trusted(全部通す)にします。Wi-Fi のファイアウォールは変わりません。"
        read -r -p "変えますか? [y/N] " answer
        case "$answer" in
            y | Y)
                nmcli connection modify "$CON" connection.zone trusted
                nmcli connection down "$CON" >/dev/null 2>&1 || true   # 下でつなぎ直して効かせる
                ;;
            *) echo "変えずに進みます(PC から Pi の ROS 2 のノードが見えないかもしれません)" >&2 ;;
        esac
    fi
    local active
    active=$(nmcli -t -f GENERAL.CONNECTION device show "$iface" | cut -d: -f2-)
    if [ "$active" != "$CON" ]; then
        if ! nmcli connection up "$CON" >/dev/null 2>&1; then
            echo "共有を有効にできません。LAN ケーブルが PC と Pi の両方にささっていて、Pi の電源が入っているか確かめてください" >&2
            echo "(nmcli device で $iface が「利用不可」なら、ケーブルの信号がきていません)" >&2
            exit 1
        fi
        echo "共有を有効にしました($iface)"
    fi
}

# 2. Docker が中継(FORWARD)を止めているときは、有線 LAN の通信だけ通す
allow_forward() {
    local iface=$1
    # Docker が入っていなければ、DOCKER-USER はない(中継は止められていない)
    sudo -n true 2>/dev/null || echo "中継の許可を確かめるので、PC のパスワードを聞かれます(sudo)"
    if ! sudo iptables -L DOCKER-USER -n >/dev/null 2>&1; then
        return 0
    fi
    if ! sudo iptables -C DOCKER-USER -i "$iface" -j ACCEPT 2>/dev/null; then
        sudo iptables -I DOCKER-USER -i "$iface" -j ACCEPT
        echo "Pi から外への通信を通すようにしました(PC を再起動すると消えます)"
    fi
    if ! sudo iptables -C DOCKER-USER -o "$iface" -m conntrack --ctstate RELATED,ESTABLISHED \
            -j ACCEPT 2>/dev/null; then
        sudo iptables -I DOCKER-USER -o "$iface" -m conntrack --ctstate RELATED,ESTABLISHED -j ACCEPT
    fi
}

# 3. Pi の IP アドレス。PC が配った記録(新しいものから)と、近くにいる機械の一覧から探して、
#    ping が返ってくるものを選ぶ(電源を切った Pi の古い記録をつかまないように)
candidates() {
    local iface=$1
    local leases="/var/lib/NetworkManager/dnsmasq-$iface.leases"
    {
        [ -r "$leases" ] && sort -rn "$leases" | awk '{print $3}'
        ip -4 neigh show dev "$iface" | awk '$NF != "FAILED" {print $1}'
    } | grep '^10\.42\.0\.' | grep -vx '10\.42\.0\.1' | awk '!seen[$0]++' || true
}

find_pi() {
    local iface=$1 start=$SECONDS shown=false ip
    while true; do
        for ip in $(candidates "$iface"); do
            if ping -c 1 -W 1 "$ip" >/dev/null 2>&1; then
                echo "$ip"
                return 0
            fi
        done
        if [ $((SECONDS - start)) -ge "$WAIT_S" ]; then
            echo "Pi が見つかりません。Pi の電源と、LAN の口のランプを確かめてください" >&2
            return 1
        fi
        if [ "$shown" = false ]; then
            echo "Pi を探しています(起動の途中なら、1〜2 分かかります。やめるときは Ctrl + C)…" >&2
            shown=true
        fi
        sleep 3
    done
}

# Pi のユーザー名(.env の PI_USER。なければ聞いて書いておく)
pi_user() {
    local user
    user=$(env_value PI_USER)
    if [ -z "$user" ]; then
        read -r -p "Pi のユーザー名(Imager で決めたもの): " user
        [ -n "$user" ] || { echo "ユーザー名がありません" >&2; exit 1; }
        # .env の最後に改行がないと、前の行につながってしまうので足す
        if [ -s .env ] && [ -n "$(tail -c 1 .env)" ]; then
            echo >> .env
        fi
        echo "PI_USER=$user" >> .env
        echo ".env に PI_USER=$user を書きました(次からは聞きません)" >&2
    fi
    echo "$user"
}

need nmcli "NetworkManager の PC で使います"
iface=$(find_iface)

case "${1:-}" in
    off)
        nmcli connection down "$CON" >/dev/null 2>&1 && echo "共有をやめました($iface)" || true
        if sudo iptables -L DOCKER-USER -n >/dev/null 2>&1; then
            while sudo iptables -D DOCKER-USER -i "$iface" -j ACCEPT 2>/dev/null; do :; done
            while sudo iptables -D DOCKER-USER -o "$iface" -m conntrack \
                    --ctstate RELATED,ESTABLISHED -j ACCEPT 2>/dev/null; do :; done
            echo "中継の許可を消しました"
        fi
        exit 0
        ;;
esac

share_up "$iface"
allow_forward "$iface"
ip=$(find_pi "$iface")

if [ "${1:-}" = ip ]; then
    echo "$ip"
    exit 0
fi

user=$(pi_user)
echo "Pi($ip)に $user で入ります"
exec ssh -o ConnectTimeout=10 "$user@$ip" "$@"
