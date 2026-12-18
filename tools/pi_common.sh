# pi.sh と robo check が一緒に使う関数(source して使う。単体では実行しない)
#
# 同じことを 2 か所に書くと、片方だけ直して食い違うので、ここにまとめる。
# 読み込む前に、リポジトリの一番上に cd しておくこと(.env を読むため)。

# PC の有線 LAN を Pi と共有する設定の名前(nmcli の connection)
CON=pi-share

# .env から 1 つだけ読む(.env 全体を読み込むと、ROS_DOMAIN_ID などまで変わってしまうので)
env_value() {
    [ -f .env ] || return 0
    sed -n "s/^$1=//p" .env | tail -n 1 | tr -d '"'"'"
}

# 有線 LAN の名前(PI_IFACE があればそれ、なければ nmcli で ethernet の 1 つ目)。見つからなければ空
wired_iface() {
    local iface
    iface=$(env_value PI_IFACE)
    if [ -z "$iface" ]; then
        iface=$(nmcli -t -f DEVICE,TYPE device | awk -F: '$2 == "ethernet" {print $1; exit}')
    fi
    echo "$iface"
}

# Pi の IP アドレスの候補。PC が配った記録(新しいものから)と、近くにいる機械の一覧から集める
candidates() {
    local iface=$1
    local leases="/var/lib/NetworkManager/dnsmasq-$iface.leases"
    {
        [ -r "$leases" ] && sort -rn "$leases" | awk '{print $3}'
        ip -4 neigh show dev "$iface" | awk '$NF != "FAILED" {print $1}'
    } | grep '^10\.42\.0\.' | grep -vx '10\.42\.0\.1' | awk '!seen[$0]++' || true
}

# 候補のうち、ping が返ってくる最初の 1 つ(電源を切った Pi の古い記録をつかまないように)。なければ失敗
reachable_pi() {
    local iface=$1 ip
    for ip in $(candidates "$iface"); do
        if ping -c 1 -W 1 "$ip" >/dev/null 2>&1; then
            echo "$ip"
            return 0
        fi
    done
    return 1
}
