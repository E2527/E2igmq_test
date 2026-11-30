# robot_config — この機械に保存した設定

ロボットコンソールの「設定」タブで「保存」すると、ここに `<ノードの名前>.yaml` ができます
(例: `swerve_drive.yaml`、`teleop_twist_joy_node.yaml`)。

- 起動するとき、パッケージの `config/*.yaml` のあとにここのファイルを読むので、**保存した値が優先**されます。
- 消すと、元の値(`config/*.yaml`)にもどります(「設定」タブの「保存した設定を消す」と同じ)。
- 機械ごとの設定なので、git には入れません(`.gitignore`)。良い値が決まったら、`config/*.yaml` に写して git に入れます。
- Pi では `compose.yaml` が、このフォルダをコンテナの `/home/ubuntu/robot_config` につなぎます(イメージを作り直さなくても、設定だけ変えられる)。
- PC の dev コンテナでは `/root/ros2_ws/robot_config` です。
