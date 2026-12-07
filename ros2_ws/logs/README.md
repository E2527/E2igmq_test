# logs — デバッグ用のログ

ここに、`log_recorder` が書いたテキストのログがたまります(git には入れません)。

| ファイル | どこで書かれる |
|---|---|
| `robot_<日付>_<時刻>.log` | ロボット(Pi)の足回り(`docker compose --profile robot up drive`) |
| `pc_<日付>_<時刻>.log` | PC のロボットコンソール(`./console.sh`) |
| `sim_<日付>_<時刻>.log` | シミュレーション(`./sim.sh`) |

- 起動するたびに新しいファイルができます。古いものは、新しい 50 個だけ残して消えます。
- 1 行が 1 件です: `2026-12-07 15:04:05.123 [WARN ] stm_bridge: stm1 から状態が届いていません`
- おかしな動きを見たら、ロボットコンソールの道具バーの **「📝 ログに印」** を押すと、`==== 印 1 ====` の行が入ります。あとで、その前後を見ます。
- 探し方の例: `grep -n "ERROR\|WARN" ros2_ws/logs/robot_*.log`、`grep -n "印" ros2_ws/logs/pc_*.log`
- くわしくは [swerve_drive の README](../src/swerve_drive/README.md#デバッグ用のログ) の「デバッグ用のログ」。
