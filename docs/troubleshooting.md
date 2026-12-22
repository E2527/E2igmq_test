# 困ったとき

これまでに実際に起きたトラブルと、その直し方です。上から順に、まずは**どこでコマンドを打っているか**を確認してください。

- `名前@pc名:~$` … **ホスト**(PC)。`ros`、`./sim.sh`、`git`、`docker` はここで打つ
- `root@...#` … **コンテナの中**。`ros2`、`colcon`、`make` はここで打つ(`ros` は付けない)

## コンテナ・Docker

| 症状 | 原因と直し方 |
|---|---|
| `ros: command not found` / `zsh: ros: コマンドが見つかりませんでした` | コンテナの中で打っている → `exit` でホストに戻る。ホストなら → `source ~/.bashrc`。**zsh** なら `~/.bashrc` は読まれないので、[セットアップの手順 4](setup.md) の zsh の書き方で `~/.zshrc` に登録する(今すぐ使うだけなら `./dev.sh`) |
| `container ros_dev is not running` | コンテナが止まっている → `ros` で入り直す(自動で起動する)か、`docker compose up -d dev` |
| `docker: command not found`(コンテナの中で) | コンテナの中では docker は使えない → `exit` してホストで打つ |
| `permission denied ... docker.sock` | docker グループに入っていない → `sudo usermod -aG docker $USER` のあと、ログインし直す(WSL は PowerShell で `wsl --shutdown`) |
| rviz2 やコンソールの画面が出ない | `docker exec` で入っている → `ros` で入る(画面の許可を自動でやる)。または、ホストで `xhost +SI:localuser:root` |
| `exec format error`(Pi 用のイメージを作るとき) | PC で arm64 を動かす準備ができていない → [raspberry_pi.md](raspberry_pi.md) の「最初の 1 回だけ」 |
| コンテナから音が出ない | まず `docker compose build dev` をしたか(音のプログラムは新しいイメージに入っている)。`ros pactl info` で `Connection refused` などと出るなら、PC の音の口がコンテナから見えていない → ほかのターミナルの sim などを止めて `docker restart ros_dev`(PC を起動してすぐコンテナが起動したときに起きる) |
| ディスクがいっぱい | `docker system prune` で使っていないイメージを消す |

## ROS 2

| 症状 | 原因と直し方 |
|---|---|
| `No executable found` / `Package '...' not found` | ビルドしていない → コンテナの中で `cd ~/ros2_ws && colcon build --symlink-install && source install/setup.bash` |
| `ros2 topic pub` や `--ros-args` でエラー | 書き方の間違い → パラメータは `-p 名前:=値`(`:` ではなく `:=`)。メッセージは `"{data: [0.5, 1.0]}"` のように `"` で囲む |
| コマンドの頭に `^[[200~` が付く | 貼り付けのときの変な文字 → 消して打ち直す、または 1 行ずつ貼る |
| シミュレーションでロボットが動かない | コンソールのウィンドウをクリックしてから W A S D。コンソールの「停止」が押されていないか |
| 自動操縦のゴールが全部断られる(ログに `Action server is inactive`) | Nav2 の部品が落ちて、起動し直している途中 → 20〜30 秒待つ。ログで `process has died` の少し前に何をしたかを見る([robot_nav の README](../ros2_ws/src/robot_nav/README.md#しくみ)) |
| シミュレーション(とくに `./sim.sh nav`)が重い・画面がカクカクする | 自動操縦の MPPI と AMCL の計算が重い → シミュレーターの「シミュレーション」タブの「**計算の重さ**」で「おすすめ(軽い)」を選んで保存し、`./sim.sh` を起動し直す。実機の設定は `drive_setup` の「自動操縦の計算の重さ」([swerve_drive の README](../ros2_ws/src/swerve_drive/README.md#計算の重さを変えるpc-が重いとき)) |
| PC と Pi でトピックが見えない | **まず PC で `./robo check`**(だめなところと直し方を出す。Wi-Fi のときは PC の `.env` に `PI_HOST=Pi の名前か IP アドレス`)。`.env` の `ROS_DOMAIN_ID` が両方で同じか、同じ Wi-Fi か、Fedora のファイアウォール([setup.md](setup.md#b-linuxfedoraubuntu-など))。**LAN ケーブルで共有しているとき**は、Fedora が共有の口を `nm-shared` ゾーンに入れて、`ssh` は通るのに ROS 2 だけ止めることがある → `./pi.sh` を使う(その口だけ `trusted` にするか聞く)。手でやるなら `nmcli connection modify pi-share connection.zone trusted` → `nmcli connection up pi-share` |
| PC からは Pi のノードが見えるのに、「設定」タブの「保存」が「保存を頼みました…」のまま / Pi で `ros2 param get` が `Node not found` | Pi のコンテナの中で、共有メモリ(`/dev/shm`)を使う通信がうまくいかず、あとから起動したノードと話せていない → `compose.yaml` の `drive` に `FASTDDS_BUILTIN_TRANSPORTS: UDPv4` があるか(`git pull` して `docker compose --profile robot up -d drive`)。試しに付けた `compose.override.yaml` があれば消してよい |
| Pi で `docker compose exec drive ros2 ...` が `executable file not found` | `exec` は ROS の設定を読まない → `docker compose --profile robot exec drive /entrypoint.sh ros2 node list` のように `/entrypoint.sh` を前に付ける |
| Pi で `drive` を止めるのに 10 秒ほどかかり、`docker ps -a` に `Exited (137)` と出る | 止める合図(SIGTERM)を `ros2 launch` が無視して、強制終了になっている(走りの記録が最後まで書かれないことがある)→ `compose.yaml` の `drive` に `stop_signal: SIGINT` があるか(`git pull` して `docker compose --profile robot up -d drive` でコンテナを作り直す)。正しく止まると `Exited (0)` になる |

## USB・STM32

| 症状 | 原因と直し方 |
|---|---|
| WSL で `usbipd` が見つからない | Windows 側(PowerShell)で打つ。入っていなければ `winget install usbipd` |
| `usbipd bind` で busid のエラー | busid は挿すポートで変わる → `usbipd list` で確認する。毎回やるのが面倒なら、管理者の PowerShell で `usbipd policy add --effect Allow --operation AutoBind --hardware-id 0483:374b` をしておき、`usbipd attach --wsl --hardware-id 0483:374b --auto-attach` |
| `hardware-id` が違うと言われる | Nucleo は `0483:374b`(`0438` や `043` などの打ち間違いに注意) |
| `/dev/ttyACM0` がない | WSL に USB を渡していない(上)。Linux なら USB を挿し直す |
| Fedora で USB シリアルがすぐ切れる | ModemManager が横取りしている → `sudo systemctl disable --now ModemManager` |
| 書き込めたか分からない | Nucleo の LED の意味を見る([firmware の README の「LED の意味」](../firmware/motor_node_f303k8/README.md#led-の意味)) |
| LD3 が短く 2 回ずつ光って、モーターが動かない / `stm_bridge` が `回ったと測れないので、止めました` | エンコーダの線が抜けた、配線の向きが逆、モーターの電源が入っていない、引っかかっている、のどれか → 直してから、コンソールの「調整」タブの「止まった STM32 をもどす」([くわしく](../firmware/motor_node_f303k8/README.md#エンコーダの線が抜けたとき)) |
| LD3(緑)が消えたまま | このリポジトリのプログラムが入っていない(このリポジトリのプログラムなら、必ず点滅する)→ 書き込み直す |
| `stm_bridge` が `stm2 が … と … の両方にいます` | 同じ `NODE_ID` を 2 枚に書き込んでいる。どちらかを正しい番号で書き込み直す |
| `stm_bridge` が `ST-LINK(Nucleo)の USB が 1 本も見つかりません` | `can_interface` が `serial:auto` のとき。USB がささっているか、Nucleo に電源が入っているか(LD1 が光るか)。Pi で `ls /dev/serial/by-id/` に `usb-STMicroelectronics_STM32_STLink_…` が出るか |
| Pi の `stm_bridge` が `… を開きました` のあと `stm1: 0`(状態が届かない) | USB シリアル版を書き込んでいない → `LINK=uart` を付けて書き込む。`NODE_ID` が `bridge.yaml` の `device_ids` と同じかも見る。USB に何か来ているかは、`stm_bridge` を止めて `stty -F /dev/ttyACM0 115200 raw; timeout 3 cat /dev/ttyACM0 \| od -A n -t x1 \| head`(何も出なければ STM32 は USB に送っていない) |
| `make flash` が `Error: error writing to flash at address 0x08000000` | `.bin` を Nucleo のドライブ(`NODE_F303K8`)にコピーして書き込む([firmware の README](../firmware/motor_node_f303k8/README.md#ファイルをコピーして書き込むmake-flash-で書き込めないとき)) |
| STM32CubeProgrammer で消去・書き込みに失敗する | Mode を **Under reset** にして接続 → **Full chip erase** → 「プログラミング前のフラッシュ消去をスキップする」のチェックを外して書き込む |
| `make` で何も起きない / `cp` が失敗する | 打っている場所を確認(コンテナの中で `make -C /root/firmware/motor_node_f303k8`)。`firmware/lib` が空なら、ホストで `git submodule update --init` |

## Git

| 症状 | 原因と直し方 |
|---|---|
| commit の名前やメールを間違えた | `git config --global user.name "正しい名前"` などで登録し直す。すでにした commit を直すのは難しいので、まわりの人に相談 |
| `index.lock` がある、と言われる | 途中で PC が切れた → ほかの git が動いていないのを確かめてから `rm .git/index.lock` |
| `git pull` で conflict(衝突) | 同じところを 2 人が変えた → ファイルの `<<<<<<<` 〜 `>>>>>>>` の部分を正しく直して `git add` → `git commit` |
| push で認証のエラー | パスワードではなく GitHub のトークンを使う([setup.md](setup.md#c-リポジトリとイメージの準備)) |

## それでも分からないとき

1. エラーの**全文**をコピーする(最後の数行が大事)
2. **どこで**(ホスト / コンテナ / Pi)、**何のコマンド**を打ったかをメモする
3. ロボットの動きがおかしいときは、**ログのファイル**も見る(`ros2_ws/logs/` の `sim_*.log`・`pc_*.log`・`robot_*.log`)。起動すると自動で残っている。おかしいと思った瞬間にロボットコンソールの「📝 ログに印」を押しておくと、あとで探しやすい([くわしく](../ros2_ws/src/swerve_drive/README.md#デバッグ用のログ))
4. 走りを見直したいときは、コンソールの「⏺ 記録」で記録しておくと、あとで `./replay.sh latest` で同じ走りを流して見られる([くわしく](../ros2_ws/bags/README.md))
5. それを持って、先輩か Claude に聞く(ログのファイルをそのまま渡すと早い)
