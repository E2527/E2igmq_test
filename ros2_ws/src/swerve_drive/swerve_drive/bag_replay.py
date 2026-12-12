"""
走りの記録(rosbag)を流して、ロボットコンソール(見るだけ)で見直す(#21).

    ros2 run swerve_drive bag_replay                  # 記録の一覧を出す
    ros2 run swerve_drive bag_replay latest           # 一番新しい記録を流す
    ros2 run swerve_drive bag_replay robot_20261210   # 名前(の先頭)で選ぶ
    ros2 run swerve_drive bag_replay latest --rate 0.5 --start-offset 30   # 後ろは ros2 bag play に渡す
    (ホストからは ./replay.sh。中で dev コンテナを使う)

流している間、このターミナルで: スペース = 一時停止 / 再開、→ = 1 つ進める、↑ ↓ = 速く・遅く
(ros2 bag play のキー)。流し終わってもコンソールは開いたまま。閉じると終わる。

**ROS の通信を、このコンピューターの中だけにして、番号も変える。** 記録には /cmd_vel などの指令も
入っているので、そのまま流すと、同じ Wi-Fi にいる本物のロボットが動いてしまうため。
"""

import os
import signal
import subprocess
import sys
import time

from . import bag_record as br

# 流すときの ROS_DOMAIN_ID(ふだんの番号や、CI の動作チェックの 87 と分ける)
REPLAY_DOMAIN_ID = '88'


def isolated_env(base=None):
    """ROS の通信を、このコンピューターの中だけにした環境変数(実機に指令が届かないように)."""
    env = dict(os.environ if base is None else base)
    env['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    env['ROS_DOMAIN_ID'] = env.get('REPLAY_ROS_DOMAIN_ID') or REPLAY_DOMAIN_ID
    env.pop('ROS_STATIC_PEERS', None)
    return env


def split_args(args):
    """引数を (記録の名前, ros2 bag play に渡す引数) に分ける。名前を省いて - から始めたら latest."""
    if not args:
        return None, []
    if args[0].startswith('-'):
        return 'latest', list(args)
    return args[0], list(args[1:])


def list_text(directory):
    """記録の一覧の文."""
    bags = br.list_bags(directory)
    if not bags:
        return (f'記録がありません({directory})。\n'
                'ロボットコンソールの「⏺ 記録」で記録します。Pi の記録は PC の ros2_ws/bags/ に'
                'コピーしてから流します(ros2_ws/bags/README.md)。')
    lines = [f'記録の一覧({directory}。上が新しい)']
    for name, size, mtime in bags:
        when = time.strftime('%m/%d %H:%M', time.localtime(mtime))
        lines.append(f'  {name:<28} {br.format_size(size):>9}   {when}')
    lines.append('')
    lines.append('流すとき: ./replay.sh latest(一番新しいもの)、./replay.sh <名前>')
    return '\n'.join(lines)


def console_command():
    """見るだけのロボットコンソールを起動するコマンド."""
    return ['ros2', 'run', 'swerve_drive', 'robot_console', '--ros-args',
            '-p', 'view_only:=true']


def _stop(process, timeout=5.0):
    """子のプロセスを Ctrl+C で止める(終わらなければ強く止める)."""
    if process is None or process.poll() is not None:
        return
    process.send_signal(signal.SIGINT)
    try:
        process.wait(timeout=timeout)
    except subprocess.TimeoutExpired:
        process.kill()


def main(argv=None):
    """記録の一覧を出す、または記録を流してコンソールで見る."""
    args = sys.argv[1:] if argv is None else argv
    directory = br.default_dir()
    name, extra = split_args(args)
    if name is None or name in ('list', '-l'):
        print(list_text(directory))
        return 0
    path = br.resolve(directory, name)
    if path is None:
        print(f'記録「{name}」が見つかりません。\n')
        print(list_text(directory))
        return 1

    env = isolated_env()
    print(f'流す記録: {path}({br.format_size(br.dir_size(path))})')
    print(f'ROS の通信は、このコンピューターの中だけ(ROS_DOMAIN_ID={env["ROS_DOMAIN_ID"]})。'
          '本物のロボットには届きません')
    print('スペース = 一時停止 / 再開、→ = 1 つ進める、↑ ↓ = 速く・遅く。'
          'コンソールを閉じると終わります\n', flush=True)
    console = player = None
    # Ctrl+C は、子のプロセス(同じターミナル)にも届く。ここでは止まるのを待つだけにする
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    try:
        console = subprocess.Popen(console_command(), env=env,
                                   preexec_fn=lambda: signal.signal(signal.SIGINT,
                                                                    signal.SIG_DFL))
        time.sleep(2.0)     # コンソールが受け取りの準備をする前に流し始めると、最初の地図などが抜ける
        player = subprocess.Popen(br.play_command(path, extra), env=env,
                                  preexec_fn=lambda: signal.signal(signal.SIGINT,
                                                                   signal.SIG_DFL))
        # 流し終わるか、途中でコンソールを閉じるまで待つ(閉じたら、流すのもやめる)
        while player.poll() is None and console.poll() is None:
            time.sleep(0.2)
        if player.poll() is not None and console.poll() is None:
            print('\n流し終わりました(もう一度見るときは、コンソールを閉じてから同じコマンド)。'
                  'コンソールを閉じると終わります', flush=True)
            console.wait()
        return player.returncode or 0
    finally:
        _stop(player)
        _stop(console)


if __name__ == '__main__':
    sys.exit(main())
