# routes — 自動の手順

ロボットコンソールの「自動操縦」タブの「**自動の手順**」で作って保存すると、ここに `<名前>.yaml` ができます
(日本語で頼んで LLM に作らせることもできる。[robot_nav の README](../README.md#日本語で頼んで作るllm))。
git に入れて、チームで同じ手順を使います。

```yaml
route: {name: 1 本目, team: red, turn: moving, waypoints: pass}   # team: 作ったチーム / turn: moving か arrival / waypoints: pass か stop
steps:
  - {type: go, points: [[-2.0, -1.5, 0], [-1.0, -0.5, 90]]}   # 走る: 経由地点 [x, y, 向き(度)]。最後がゴール
  - {type: wait, seconds: 1.5}                                # 待つ [秒]
  - {type: signal, text: arm_open}                            # 合図: /route/signal(std_msgs/String)に出す
```

- `team` と違うチームを選んで走ると、フィールドのファイルの `match: mirror` に合わせて、走る点を反転します。
- 合図(`signal`)は、アームなどの機構のノードが `/route/signal` を受け取って動きます。
- 置く場所は、環境変数 `ROUTES_DIR` で変えられます(書かなければ、このフォルダ)。
