# CLAUDE.md

ロボコンチームのロボット(足回り・自動操縦・STM32)のリポジトリです。Claude Code はこのファイルを最初に読みます。
くわしいことは [README.md](README.md) と `docs/` にあります。ここには、作業するときの決まりだけを書きます。

## 答え方

- **日本語で、初心者にもわかるように**答える。専門用語は、最初に短い説明を付ける。
- コマンドを頼まれたら、何をするコマンドかを一言そえる。

## このリポジトリ

| 場所 | 中身 |
|---|---|
| `ros2_ws/src/` | ROS 2(Jazzy)のパッケージ(Python)。足回りは `swerve_drive`(今は 3 輪スワーブ)、ほかに `omni_drive`、`stm_bridge`、`field_map`、`robot_nav`、`robot_gazebo` |
| `firmware/` | STM32(Nucleo-F303K8)のプログラム(C)。設定は `motor_node_f303k8/Core/Inc/app_config.h` |
| `docs/` | セットアップ、Raspberry Pi、困ったとき、開発の進め方など |
| `compose.yaml` / `docker/` | Docker の設定。PC 用は `dev`、Pi 用は `drive`(Pi の上で開発するときは `pi-dev`) |

足回りの寸法とギア比は `ros2_ws/src/swerve_drive/config/swerve.yaml` と `app_config.h` にある。変えるときは、設定画面(`drive_setup`)と同じ形を保つ(コメントや並びを壊さない)。

## 環境

- PC は Fedora(ThinkPad T480)、シェルは **zsh**。リポジトリは `~/e2igmq_test`。
  - zsh は、行の途中の `#` をコメントにしない。人に渡すコマンドには、行の途中に `#` のコメントを書かない。
    `<名前>` のような書き方も、zsh ではリダイレクトになるので、実際の値を入れて渡すか、別の行で説明する。
- Raspberry Pi は 4B(8GB)、Raspberry Pi OS Lite 64bit(Debian 13 trixie)。PC と LAN ケーブルでつなぐ(`./pi.sh`)。
  Pi のユーザー名は `.env` の `PI_USER` にある(ここには書かない)。
- ROS 2 は Docker のコンテナの中で動く。ホストからは `ros <コマンド>`(`./dev.sh` の短い名前)で、コンテナの中で実行する。
  コンテナの中(`root@...#`)では `ros` を付けない。コンテナの中のリポジトリは `/root/ros2_ws`、`/root/firmware`。
- Pi のコンテナで `docker compose exec` するときは、`/entrypoint.sh ros2 ...` のように前に付ける(ROS の設定を読ませるため)。
- Raspberry Pi は、GitHub が作ったイメージを `./docker/pi/pull-image.sh` で取ってくる([docs/raspberry_pi.md](docs/raspberry_pi.md))。
- STM32 とは **USB シリアル**でつなぐ(CAN は使わない。2026-12-18 決定)。`bridge.yaml` の `can_interface: serial:auto` が、ST-LINK の USB を全部使い、どの USB に何番がいるかを自分で覚える([docs/stm_bridge.md](docs/stm_bridge.md#usb-シリアルで何枚もつなぐ))。

## よく使うコマンド

| やりたいこと | コマンド |
|---|---|
| シミュレーション | `./sim.sh`(`omni` / `fw` / `nav` / `check` / `rviz` / `joy` を付けられる) |
| 実機を操縦する | `./console.sh` |
| LAN ケーブルでつないだ Pi に入る | `./pi.sh`(共有・中継の許可・Pi を探す・ssh をまとめてやる) |
| PC と Pi の通信を調べる | `./robo check`(読むだけ。だめなところと直し方を出す。Wi-Fi のときは `.env` に `PI_HOST`) |
| テストを全部(CI の amd64 と同じ) | `docker compose run --rm build` |
| STM32 のテスト(CI の firmware と同じ) | `ros make -C /root/firmware/stm32_can/test` |
| STM32 をビルドする | `ros make -C /root/firmware/motor_node_f303k8 APP=swerve -j4` |
| STM32 に書き込む(CAN でつなぐとき) | `ros make -C /root/firmware/motor_node_f303k8 APP=swerve NODE_ID=1 flash` |
| STM32 に書き込む(USB シリアルでつなぐとき) | `ros make -C /root/firmware/motor_node_f303k8 APP=swerve LINK=uart NODE_ID=1 flash`。**`LINK=uart` がないと USB に何も送らない**(Pi の `stm_bridge` で `stm1: 0`)。`flash` が `error writing to flash` で失敗したら、`build/node1-uart-swerve/motor_node.bin` を Nucleo のドライブ(`NODE_F303K8`)にコピーして書き込む([firmware の README](firmware/motor_node_f303k8/README.md#書き込み)) |
| デバッグ用のログ | `ros2_ws/logs/`(見方は [ros2_ws/logs/README.md](ros2_ws/logs/README.md)) |
| 走りの記録を見直す | `./replay.sh latest`(記録はコンソールの「⏺ 記録」。[ros2_ws/bags/README.md](ros2_ws/bags/README.md)) |

## 決まり

### git

- **`main` に直接 push しない**。新しいブランチ(`名前/やること` など)で作業して、PR にする。
- **force-push や、履歴を書き換える操作(rebase、amend したものの push)はしない**。
- push と PR は、頼まれたときだけ。コミットの前にテストを通す。
- パスワードやトークン、PC や Pi の IP アドレス・MAC アドレスを、コミットやドキュメントに書かない。

### コード

- コメントと docstring は**やさしい日本語**で、「なぜ」を書く。今のコードの書き方をまねる([docs/development.md](docs/development.md#コードに説明を書く))。
- Python は flake8 と pep257 が CI で動く。文字列はシングルクォート、docstring は `"""…."""`(1 行目は `.` で終わる)、1 行 99 文字まで。
  docstring を英語の小文字の言葉や `LiDAR` のような言葉で始めない(D403)。日本語から始めると安全。
- 機能を足したら、テストと、関係する README / docs も一緒に直す。

### 実機

- **ロボットや STM32 が動くコマンドの前には、必ず人に確認する**(ロボットを持ち上げるなど、安全を確かめてから)。
- スワーブのモジュールは、電源を入れたときの向きを「前」とする。STM32 を起動する前に、モジュールを手で前に向けておく。
- `app_config.h` を変えたら、STM32 に書き込み直す。`ros2_ws/src` を変えたら、Pi のイメージも新しくする。
- `sudo` や、ファイル・コンテナを消すコマンドは、実行する前に人に確認する。

## 続きから作業するとき(引き継ぎ)

- **今どこまで進んだか、次に何をやるかは [docs/todo.md](docs/todo.md) を最初に読む**。終わったことは `[x]` にして、決まったことを追記する。
- 実機で確かめたのは、PC ⇄ Pi(ssh、ノードが見える、設定の保存)と、Pi ⇄ STM32 1 枚(USB シリアルで約 100 回/秒)まで。モーターはまだ回していない(エンコーダも未定)。
- 困ったことと直し方は、[docs/troubleshooting.md](docs/troubleshooting.md) に足していく(LAN 共有、ファイアウォール、`LINK=uart`、LD3 の意味など)。
- PR の流れ:人が「PR お願い」と言ったら PR を作る。「CI が通ったらマージ」と言われたら、CI(全体で約 7 分)を待ってマージする。
  `simcheck` が `main` でも同じように落ちるときは、PR に 1 回だけ説明を書いて、再実行は 1 回まで。
- クラウドの Claude Code では `gh pr` などは使えない(GraphQL が止められている)。`gh api` の REST を使う
  (マージは `gh api -X PUT repos/E2527/E2igmq_test/pulls/番号/merge -f merge_method=merge`)。
