# Raspberry Pi で動かす

ロボットに載せる Raspberry Pi(Pi 5 / Pi 4B / Pi 400)で、足回りを動かす手順です。
買ったばかりの Pi なら、先に [0. OS と Docker を入れる](#0-os-と-docker-を入れる最初の-1-回だけ) をします。

## 早見表(まずはここだけ見れば動かせる)

くわしい説明はこの下の 1〜4 にあります。

### 最初の 1 回だけ

```bash
git clone https://github.com/E2527/E2igmq_test.git ~/e2igmq_test
cd ~/e2igmq_test
echo "ROS_DOMAIN_ID=42" > .env        # PC の .env と同じ番号にする
#   オムニホイールなら: echo "DRIVE=omni" >> .env
./docker/pi/pull-image.sh             # イメージを取ってくる
```

- CAN でつなぐなら、[CAN を使うとき](#can-を使うときpi-の設定) の設定も 1 回だけします。
- ルーターがない場所で使うなら、[ルーターなしでつなぐ](#ルーターなしでつなぐ) で Pi を Wi-Fi の親機にします(イメージを取ってきてから。親機の間はインターネットにつながらないため)。

### ふだん

```bash
cd ~/e2igmq_test
docker compose --profile robot up -d drive                                    # 起動(CAN)
STM_INTERFACE=serial:/dev/ttyACM0 docker compose --profile robot up -d drive  # 起動(USB シリアル)
docker compose --profile robot logs -f drive     # 様子を見る(Ctrl + C で抜ける)
docker compose --profile robot restart drive     # 起動し直す
docker compose --profile robot stop drive        # 止める
```

- 一度起動すれば、Pi の電源を入れ直しても自動で起動します。
- PC からは `./console.sh` で操縦します。

### コードが新しくなったとき

`main` に変更が入ると、15〜30 分ほどで GitHub が新しいイメージを作ります(Actions の「Pi image」が緑になれば完成)。そのあと Pi で:

```bash
cd ~/e2igmq_test
git pull
./docker/pi/pull-image.sh
docker compose --profile robot up -d drive    # 新しいイメージで起動し直す
```

- 古い版に戻すときは `./docker/pi/pull-image.sh jazzy-<コミットID>`(40 文字の長いほう)。
- PC だけ新しくして Pi が古いままだと、ロボットが動かないことがあります。両方そろえます。

### Pi の上でコードを直して試すとき(開発用のイメージ)

```bash
./docker/pi/pull-image.sh dev   # 開発用のイメージを取ってくる(最初と、新しくしたいとき)
./docker/pi/dev.sh              # 開発用のコンテナに入る(drive が動いていたら、止めるか聞かれる)
```

くわしくは [5. Pi の上で開発する](#5-pi-の上で開発する開発用のイメージ)。

### 設定を変えるとき(イメージの作り直しはいらない)

PC のロボットコンソールの「設定」タブで、値を変えて「送る」→「保存」→ Pi で `docker compose --profile robot restart drive`。保存した設定は Pi の `~/e2igmq_test/ros2_ws/robot_config/` に残ります。

### ログを見るとき

```bash
ls ~/e2igmq_test/ros2_ws/logs/                                   # robot_日時.log が並ぶ
tail -f ~/e2igmq_test/ros2_ws/logs/robot_*.log                    # 今の記録を流して見る
grep -n "ERROR\|WARN" ~/e2igmq_test/ros2_ws/logs/robot_*.log     # 問題だけ探す
```

くわしくは [ログの README](../ros2_ws/logs/README.md)。

### 走りの記録(rosbag)

PC のロボットコンソールの「⏺ 記録」で、Pi の `~/e2igmq_test/ros2_ws/bags/` に記録されます(Wi-Fi が切れても抜けないように、Pi で記録する)。
見直すときは、PC にフォルダごとコピーして `./replay.sh <名前>`。くわしくは [走りの記録の README](../ros2_ws/bags/README.md)。

### うまくいかないとき

| 症状 | 確認すること |
|---|---|
| `pull-image.sh` で `denied` | イメージが非公開。[方法 0](#方法-0github-が作ったものを取ってくるいちばん簡単) の手順で Public にする(最初の 1 回だけ) |
| PC のコンソールに Pi が見えない | PC と Pi の `.env` の `ROS_DOMAIN_ID` が同じか。同じなら両方の `.env` に `ROS_STATIC_PEERS=相手のIP` |
| ロボットが動かない | `logs -f drive` にエラーが出ていないか。PC と Pi のイメージが両方新しいか |

## しくみ

- Pi では、PC とは別の**軽いイメージ**(`docker/Dockerfile.pi` の `runtime`)を使います。rviz2 などの画面やコンパイラは入っていません。
- `ros2_ws/src` のパッケージは、**ビルドした状態でイメージに焼き込まれます**。コードや設定を変えたら、イメージを作り直して Pi に送り直します。
- PC で作ったふつうのイメージ(x86)は Pi では動きません。Pi 用(arm64)に作る必要があります。

## 0. OS と Docker を入れる(最初の 1 回だけ)

### どの Pi でもよい(64 ビットの OS で使う)

| Pi | 使えるか | 自分でイメージを作るとき([方法 1](#方法-1pc-で作って-pi-に送る)) |
|---|---|---|
| Pi 5 | ○ | `runtime-arm64` か `runtime-pi5` |
| Pi 4B | ○(CPU は Pi 400 と同じ) | `runtime-arm64` か `runtime-pi400`(**`runtime-pi5` は動かない**) |
| Pi 400 | ○ | `runtime-arm64` か `runtime-pi400`(**`runtime-pi5` は動かない**) |

GitHub が作るイメージ([方法 0](#方法-0github-が作ったものを取ってくるいちばん簡単))は、どの Pi でも動く形(`arm64`)です。
**OS は 64 ビット**にします(32 ビットの OS では、このイメージが動きません)。

### microSD に OS を書き込む(PC で)

[Raspberry Pi Imager](https://www.raspberrypi.com/software/) で書き込みます。

| 項目 | 選ぶもの |
|---|---|
| Device | 使う Pi(Pi 4 など) |
| Operating system | **Raspberry Pi OS Lite (64-bit)**(画面なしの軽い版。画面は PC のロボットコンソールで見る) |
| Hostname / User | ホスト名、ユーザー名、パスワード(パスワードはどこにも書き残さない) |
| Localisation | タイムゾーン `Asia/Tokyo`、キーボード `jp` |
| Wi-Fi | 空のままでよい(あとで設定できる。下の LAN ケーブルでつなぐ方法なら、なくても準備できる) |
| Remote access | **SSH を有効にする** |

**WRITE を押す前に、書き込む先が Pi 用の microSD か確かめます**(中身は全部消えます)。

### PC と LAN ケーブルでつなぐ(ルーターも Wi-Fi もいらない)

PC の有線 LAN を「ほかのコンピューターと共有」にすると、PC がインターネットを中継して、Pi に IP アドレスも配ります。
Pi の準備(更新、Docker、イメージを取ってくる)は、全部この形でできます。PC はインターネットに Wi-Fi でつないでおきます。

**ふだんは `./pi.sh` を使います**(PC で。下の手順を全部まとめてやって、Pi に入ります):

```bash
./pi.sh             # 共有を有効にして、中継を許可して、Pi を探して、ssh で入る
./pi.sh docker images   # 入らずに、Pi でコマンドだけ実行する
./pi.sh ip          # Pi の IP アドレスを出すだけ(scp などに使う)
./pi.sh off         # 共有をやめて、足した中継の許可も消す
```

- 最初の 1 回は、共有の設定(`pi-share`)を作ってよいかと、Pi のユーザー名を聞きます(ユーザー名は `.env` の `PI_USER` に書いておきます)。
- 共有の口だけ、ファイアウォールの `trusted` ゾーンに入れます。Fedora は共有した口を `nm-shared` ゾーンに入れて、`ssh` は通すのに ROS 2 の通信を止めるためです(前に作った `pi-share` なら、変えてよいか聞きます。Wi-Fi のファイアウォールは変わりません)。
- 中継の許可に `sudo` を使うので、PC のパスワードを聞かれることがあります。
- Pi の電源を入れたばかりなら、見つかるまで 2 分まで待ちます。
- どこからでも使えるように、`~/.zshrc` に `alias pi="$HOME/e2igmq_test/pi.sh"` を書いておくと便利です。
- PC から Pi のノードが見えないなど、どこがおかしいかわからないときは、PC で `./robo check` を実行します。有線 LAN → 共有 → ファイアウォール → `ROS_DOMAIN_ID` → Pi の時計・インターネット・Docker → ROS 2 のノードの順に調べて、だめなところと直し方を日本語で出します。読むだけで、何も変えません(Pi のパスワードを聞かれることはあります)。
- **Wi-Fi でつないでいるとき**は、PC の `.env` に `PI_HOST=` で Pi の名前(`ホスト名.local`)か IP アドレスを書いてから `./robo check` を実行します。有線 LAN と共有の代わりに、Pi へ行くときに通る口と、そのファイアウォールのゾーンが ROS 2 のポート(UDP の `7400 + 250 × ROS_DOMAIN_ID` から 250 個)を通すかを調べます。`PI_HOST` を書いたまま LAN ケーブルで調べるときは `./robo check lan`、その時だけ Wi-Fi で調べるときは `PI_HOST=名前 ./robo check` です。

`./pi.sh` がやっていること(手で打つときの手順)は、次のとおりです。

```bash
# PC(Fedora)で: 有線 LAN の名前を調べる(TYPE が ethernet のもの。例: enp0s31f6)
nmcli device
# PC で: 有線 LAN を共有にする(最初の 1 回だけ作る。ネットワークの設定が変わる)
nmcli connection add type ethernet ifname <有線LANの名前> con-name pi-share ipv4.method shared connection.zone trusted
nmcli connection up pi-share
```

LAN ケーブルで PC と Pi をつないで、Pi の電源を入れます(5 V・3 A 以上の USB-C。最初の起動は 1〜2 分かかる)。

```bash
# PC で: Pi に入る(最初は「つないでよいか」と聞かれるので yes)
ssh <ユーザー名>@<ホスト名>.local
```

- `.local` で見つからないときは(共有中は、PC のファイアウォールが名前で探す通信を止めることがある)、PC で `ip neigh show dev <有線LANの名前>` か `cat /var/lib/NetworkManager/dnsmasq-*.leases` を打つと、Pi に配った IP アドレス(`10.42.0.` で始まる)がわかります。`ssh <ユーザー名>@<その IP>` で入ります。
- **Pi から PC までは届くのに、インターネットに出られない**(Pi で `ping -4 -c 3 8.8.8.8` が届かない、`apt update` が `Network is unreachable`)ときは、**PC に入っている Docker が、中継を止めています**(PC で `sudo iptables -L FORWARD -n | head -3` が `policy DROP`)。Pi につないだ口の通信だけ通すように、PC で次の 2 つを打ちます(PC を再起動すると消えるので、また共有を使うときは打ち直す)。
  ```bash
  sudo iptables -I DOCKER-USER -i <有線LANの名前> -j ACCEPT
  sudo iptables -I DOCKER-USER -o <有線LANの名前> -m conntrack --ctstate RELATED,ESTABLISHED -j ACCEPT
  ```
- PC の zsh では、行の途中の `#` がコメントになりません(コマンドの続きとして読まれる)。この docs のコマンドを zsh に貼るときは、`#` からあとを消すか、`~/.zshrc` に `setopt interactivecomments` を書いておきます。
- 共有をやめるときは、PC で `nmcli connection down pi-share`(また使うときは `nmcli connection up pi-share`)。
- 共有の間、PC から見た Pi の IP アドレスも `10.42.0.` で始まります。[Pi を親機にする](#方法-1pi-を親機にするおすすめ)ときの `10.42.0.1` と同じ範囲ですが、同時には使わないので大丈夫です。

### Pi で: 確かめて、更新して、Docker を入れる

```bash
uname -m              # aarch64 なら 64 ビット(armv7l なら 32 ビットの OS なので、書き込み直す)
free -h               # メモリの大きさ(Mem の total)

sudo apt update && sudo apt full-upgrade -y     # OS を新しくする(数分かかる。再起動を求められたら sudo reboot)
sudo apt install -y git                         # git を入れる

curl -fsSL https://get.docker.com -o get-docker.sh    # Docker の公式のインストールのスクリプト
less get-docker.sh                                    # 中身を読む(q で閉じる)
sudo sh get-docker.sh                                 # Docker を入れる(compose も一緒に入る)
sudo usermod -aG docker $USER                         # sudo なしで docker を使えるようにする
exit                                                  # 一度抜けて、ssh で入り直すと効く
```

入り直したら `docker run --rm hello-world`(「Hello from Docker!」が出れば OK)と `docker compose version` を確かめて、
[早見表の「最初の 1 回だけ」](#最初の-1-回だけ)(`git clone` → `.env` → `./docker/pi/pull-image.sh`)に進みます。

## 1. Pi 用のイメージを作る

### 方法 0:GitHub が作ったものを取ってくる(いちばん簡単)

`main` に `ros2_ws/src` などの変更が入ると、GitHub Actions(`.github/workflows/pi-image.yml`)が Pi 用のイメージを自動で作って、`ghcr.io/e2527/e2igmq_test/ros2:jazzy` に置きます。Pi はそれを取ってくるだけです(15〜30 分ほどで出来上がります。Actions の「Pi image」が緑になれば完成)。

Pi で(インターネットにつながっている状態で):

```bash
cd ~/e2igmq_test
git pull                        # compose.yaml などを新しくする
./docker/pi/pull-image.sh       # 最新のイメージを取ってくる
docker compose --profile robot up -d drive   # 新しいイメージで起動し直す
```

- 手動で作り直したいときは、GitHub の Actions →「Pi image」→「Run workflow」。
- 古い版に戻したいときは `./docker/pi/pull-image.sh jazzy-<コミットID>`(コミット ID は 40 文字の長いほう)。
- `denied` と出て取ってこられないときは、イメージの公開設定が「非公開」になっています。リポジトリの管理者が GitHub のリポジトリ画面右の「Packages」→ `ros2` →「Package settings」→「Change visibility」で「Public」にします(最初の 1 回だけ)。
- 大会会場などでインターネットが使えないときに備えて、前もって取ってきておきます。

### 方法 1:PC で作って Pi に送る

インターネットがないとき、または `main` に入れる前の変更を試したいときに使います。Pi でビルドすると時間がかかるので、PC で作ります。

```bash
# 最初の 1 回だけ:PC で arm64 のプログラムを動かせるようにする
docker run --privileged --rm tonistiigi/binfmt --install arm64
#   Fedora は代わりに: sudo dnf install qemu-user-static && sudo systemctl restart systemd-binfmt

cd ~/e2igmq_test
docker buildx bake -f docker-bake.hcl runtime-arm64      # robocon-ros2-arm64.tar ができる(Pi 5 / Pi 4B / Pi 400 共通)
scp robocon-ros2-arm64.tar pi@<PiのIP>:~
ssh pi@<PiのIP> docker load -i robocon-ros2-arm64.tar
```

- `exec format error` が出たら、最初の 1 回の手順ができていません。
- CPU に合わせて速くしたいときは `runtime-pi5` / `runtime-pi400` もあります(Pi 4B は Pi 400 と同じ CPU なので `runtime-pi400`)。**Pi 5 向けは Pi 4B・Pi 400 では動きません**。迷ったら `runtime-arm64`。

### 方法 2:Pi の上で作る

Pi にもリポジトリを clone して、

```bash
docker compose build runtime
```

(Pi 400 だと時間がかかります)

## 2. PC と Pi を同じ ROS 2 のグループにする

PC と Pi の**両方**で、リポジトリの一番上に `.env` を作り、同じ番号にします(最初の 1 回だけ)。

```bash
echo "ROS_DOMAIN_ID=42" > ~/e2igmq_test/.env
```

- 大会ではほかのチームと混ざらないように、0 以外の番号にします。
- `.env` は git に入りません(`.gitignore`)。PC ごとに作ります。
- Wi-Fi でつながらないときは `ROS_STATIC_PEERS=相手のIP` も書きます(詳しくは [swerve_drive の README](../ros2_ws/src/swerve_drive/README.md#wi-fi-でつながらないとき))。
- オムニホイールにするときは `DRIVE=omni` も書きます(書かなければスワーブ)。
- Wi-Fi のルーターがない場所(大会会場など)では、Pi を Wi-Fi の親機にします([ルーターなしでつなぐ](#ルーターなしでつなぐ))。

PC 側は、`.env` を作ったあとに `docker compose up -d dev` でコンテナを作り直します。

## 3. 足回りを起動する

Pi で(リポジトリを clone しておきます。compose.yaml と .env を使うため):

```bash
cd ~/e2igmq_test
docker compose --profile robot up -d drive                                   # CAN でつなぐとき
STM_INTERFACE=serial:/dev/ttyACM0 docker compose --profile robot up -d drive  # USB シリアルでつなぐとき
docker compose --profile robot logs -f drive                                 # ログを見る(Ctrl + C で抜ける)
```

`restart: unless-stopped` なので、Pi を再起動しても自動で起動します。

**設定だけ変えるとき**は、イメージを作り直さなくてもよいです。PC のロボットコンソールの「設定」タブで値を変えて「保存」すると、Pi の `~/e2igmq_test/ros2_ws/robot_config/` に保存され、次に起動したときから使われます(`docker compose --profile robot restart drive` で起動し直す)。止めるときは `docker compose --profile robot stop drive`。

## 4. PC から Wi-Fi で操縦する

PC で:

```bash
./console.sh               # ロボットコンソール + ゲームパッド
./console.sh joy:=false    # ロボットコンソールだけ(WASD)
```

詳しくは [swerve_drive の README の「実機を PC から Wi-Fi で操縦する」](../ros2_ws/src/swerve_drive/README.md#2-実機を-pc-から-wi-fi-で操縦する) を見てください。

## 5. Pi の上で開発する(開発用のイメージ)

本番の `drive` は、コードを**イメージに焼き込んで**います。そのため、1 行変えるたびに、GitHub でイメージを作り直して(15〜30 分)、Pi で取り直す必要があります。
開発用のイメージ(`pi-dev`)は、**Pi のリポジトリの `ros2_ws` をそのまま使って、Pi の上で `colcon build`** します。コードを直したら、ビルドし直すだけ(数十秒〜数分)で試せます。

| | 本番用(`drive`) | 開発用(`pi-dev`) |
|---|---|---|
| コード | イメージに焼き込む | Pi の `~/e2igmq_test/ros2_ws` を共有する |
| コードを変えたら | GitHub でイメージを作り直して `pull-image.sh` | Pi で `colcon build --symlink-install` |
| 起動 | 電源を入れると自動で起動する | 自分で `./docker/pi/dev.sh` で入って起動する |
| 入っている道具 | 動かすのに要るものだけ | ビルドの道具、`candump`(CAN を見る)、`htop`(CPU を見る)、Nav2 |
| 大会では | こちらを使う | 使わない(練習・調整のとき) |

### 使い方

```bash
cd ~/e2igmq_test
./docker/pi/pull-image.sh dev        # 開発用のイメージを取ってくる(最初の 1 回と、新しくしたいとき)
./docker/pi/dev.sh                   # 開発用のコンテナを起動して、中に入る
```

コンテナの中(表示が `ubuntu@ホスト名:~/ros2_ws$`)で:

```bash
colcon build --symlink-install       # ビルドする(Pi 4B で数分。2 回目からは変わったところだけ)
source install/setup.bash            # ビルドしたものを使えるようにする(ビルドのあと毎回)
ros2 launch swerve_drive swerve.launch.py   # 足回りを起動する(★ ロボットが動く。下の注意)
colcon test --packages-select swerve_drive && colcon test-result --verbose   # テストする
candump can0                         # CAN の中身を見る(Ctrl + C で止める)
htop                                 # CPU とメモリの使い方を見る(q で終わる)
```

- コンテナの中の `~/ros2_ws` は、Pi の `~/e2igmq_test/ros2_ws` **そのもの**です。Pi で `nano` や VS Code(Remote SSH)で直したものが、そのまま見えます。
- `colcon build` でできる `build/`・`install/`・`log/` も Pi の `ros2_ws/` にできます(git には入りません)。
- 設定(`robot_config/`)、ログ(`logs/`)、走りの記録(`bags/`)は、本番の `drive` と同じ場所を使います。
- 抜けるときは `exit`。コンテナは動いたままなので、もう一度 `./docker/pi/dev.sh` で入れます。止めるときは `docker compose --profile pi-dev stop pi-dev`。
- 終わったら、本番に戻します: `docker compose --profile pi-dev stop pi-dev` → `docker compose --profile robot up -d drive`。

### 注意

- **★ 足回り(`swerve.launch.py`)や `stm_bridge` を起動すると、ロボットが動くことがあります。** 起動する前に、ロボットを持ち上げるなど、安全を確かめます。
- **本番の `drive` と同時に、足回りを起動しない**でください。同じ STM32 を取り合って、どちらの指令が届くかわからなくなります。`./docker/pi/dev.sh` は、`drive` が動いていたら止めるか聞きます。
- 直したコードを本番で使うには、いつもどおり PC から PR にして `main` に入れ、GitHub が作った本番用のイメージを取ってきます。Pi で直したものは、Pi で `git diff` して、ブランチにコミットして push するか、PC に持ってきます。
- 自分の PC で作るときは `docker buildx bake -f docker-bake.hcl pi-dev-arm64`(`robocon-ros2-pi-dev.tar` ができる。送り方は [方法 1](#方法-1pc-で作って-pi-に送る) と同じ)。

## ルーターなしでつなぐ

ROS 2 の通信は、PC と Pi が**同じネットワークにいれば**つながります。ルーターがなくても、Pi か PC のどちらかが Wi-Fi の親機(アクセスポイント)になれば大丈夫です。

### 方法 1:Pi を親機にする(おすすめ)

ロボットに載っている Pi が Wi-Fi を出して、PC がそこにつなぎます。ロボットとセットで持ち運べるので、大会会場でも同じ形で使えます。

Pi で(Raspberry Pi OS Bookworm。最初の 1 回だけ):

```bash
sudo raspi-config     # Localisation Options → WLAN Country → JP(5 GHz を使うのに必要)
sudo nmcli device wifi hotspot ifname wlan0 ssid robot-ap password "8文字以上のパスワード" band a
sudo nmcli connection modify Hotspot connection.autoconnect yes   # 再起動しても親機になる
```

- PC は Wi-Fi の一覧から `robot-ap` を選んでつなぐだけです。
- Pi の IP アドレスはふつう `10.42.0.1` になります(`ip -4 addr show wlan0` で確認)。
- `band a` は 5 GHz、`band bg` は 2.4 GHz です。5 GHz のほうが混みにくいです。
- 親機をやめて家の Wi-Fi に戻すときは `sudo nmcli connection down Hotspot`(ずっと使わないなら `sudo nmcli connection modify Hotspot connection.autoconnect no` も)。

### 方法 2:PC を親機にする

Fedora なら、設定 → Wi-Fi → 右上のメニュー →「Wi-Fi アクセスポイントをオンにする」。Pi がその Wi-Fi に自動でつながるように、前もって設定しておく必要があります。PC を閉じたり、スリープしたりすると切れます。

### 方法 3:LAN ケーブルで直接つなぐ

設定や動作確認のときには一番確実です(走らせるときはケーブルがじゃまなので、方法 1 にします)。
PC の有線 LAN を共有にすると、Pi もインターネットにつながります(やり方は [0. の「PC と LAN ケーブルでつなぐ」](#pc-と-lan-ケーブルでつなぐルーターも-wi-fi-もいらない))。

### 注意すること

- **Pi を親機にしている間、Pi はインターネットにつながりません**。新しいイメージ(`./docker/pi/pull-image.sh`)や `git pull` は、親機にする前か、LAN ケーブルでネットにつないで済ませておきます。
- **見つからないとき**:親機によっては、相手を自動で探す通信(マルチキャスト)が届かないことがあります。両方の `.env` に相手の IP アドレスを書きます。
  - PC の `.env`:`ROS_STATIC_PEERS=10.42.0.1`(Pi の IP)
  - Pi の `.env`:`ROS_STATIC_PEERS=PC の IP`(PC で `ip -4 addr` を実行し、`10.42.0.` で始まるもの)
- **Fedora のファイアウォール**:新しい Wi-Fi につなぐと、別のファイアウォールの設定(ゾーン)が使われて、ROS 2 の通信が止められることがあります。見えないときは [swerve_drive の README の「Wi-Fi でつながらないとき」](../ros2_ws/src/swerve_drive/README.md#wi-fi-でつながらないとき)を見てください。
- **大会のルール**:大会によっては、使ってよい Wi-Fi の周波数やチャンネルが決まっています。ルールを確認してください。

## CAN を使うとき(Pi の設定)

1. USB-CAN アダプター(candleLight 互換。CANable 2.0 など)を挿すと `can0` ができます(`ip link show can0` で確認)。
2. `can0` が起動時に自動で使えるようにします(通信速度は `docker/pi/80-can.network` の `BitRate`)。
   設定には `systemd-networkd`(ネットワークを設定するしくみの 1 つ)を使います。**Raspberry Pi OS では、はじめは止まっている**ので、`enable` で起動時に動くようにします(ふつうのネットワークは、今までどおり NetworkManager が受け持ちます。`systemd-networkd` が受け持つのは `can0` だけです)。
   ```bash
   sudo cp docker/pi/80-can.network /etc/systemd/network/
   sudo systemctl enable --now systemd-networkd                   # 今すぐ動かして、起動時にも動くようにする
   sudo systemctl disable systemd-networkd-wait-online.service    # これがあると、CAN をつないでいないとき起動が 2 分遅れる
   ip -details link show can0        # state UP、bitrate 1000000 になっていれば OK
   ```
   - `restart` だけだと、その場では使えても、**Pi を再起動すると `can0` が立ち上がりません**(`enable` が要る)。
3. STM32 をつないで、`candump can0`(`sudo apt install can-utils`)で `101` と `201` のメッセージが流れていれば通信できています。

CAN を実機で使う前に、[STM32 のクロックの注意](../firmware/motor_node_f303k8/README.md#can-を実機で使う前にクロックの精度) も読んでください。STM32 との通信の中身は [stm_bridge.md](stm_bridge.md) にあります。

## Pi の負荷

足回り一式(swerve_drive + stm_bridge)は軽いので、Pi 4B・Pi 400 でも余裕があります。自動操縦(Nav2)は今は PC で動かします(本番用のイメージには入れていません。[robot_nav の README](../ros2_ws/src/robot_nav/README.md))。Pi で試すときは、Nav2 が入っている[開発用のイメージ](#5-pi-の上で開発する開発用のイメージ)で、`htop` で CPU の使用率を見ながら足していきます。

**注意**:PC のロボットコンソールとゲームパッドは `cmd_vel_teleop` に指令を出し、Pi の `cmd_vel_mux` が `/cmd_vel` にまとめます。PC だけ新しくして Pi のイメージが古いままだと、ロボットが動きません。両方そろえて作り直してください。
