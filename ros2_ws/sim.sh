#!/usr/bin/env bash
# 足回りのシミュレーションを 1 コマンドで起動する(dev コンテナの中で使う)
# シミュレーター(ロボットコンソールの機能 + ロボットを置く・障害物・わざと故障させる)が開く。
# 実機を動かすときは、こちらではなく ./console.sh(ロボットコンソール)を使う。
#
#   ./sim.sh            … スワーブ(swerve_drive)
#   ./sim.sh omni       … オムニホイール(omni_drive)
#   ./sim.sh fw         … STM32 のファームウェアもそのまま動かす(app_config.h のゲイン・ギア比が動きに出る)
#   ./sim.sh joy        … ゲームパッドでも操縦する
#   ./sim.sh rviz       … rviz2 も開く
#   ./sim.sh nav        … 自動操縦(Nav2)も起動する。シミュレーターの「自動操縦」タブで地図をクリックすると走る
#   ./sim.sh noamcl     … AMCL を使わない(ふつうは AMCL が、LiDAR と地図を重ねて、タイヤの滑りなどの
#                         ずれを定期的に直す。使わないと、置き直した位置からオドメトリのまま)
#   ./sim.sh imu        … IMU(ジャイロ)のふりを足して、オドメトリと合わせる(robot_localization)。
#                         タイヤが滑っても向きがずれにくい。drive_setup の「IMU を使う」に印を付けると、
#                         imu を書かなくても使う(./sim.sh noimu で、そのときも使わない)
#   ./sim.sh gz         … 物理と LiDAR を Gazebo(Harmonic)にまかせる(robot_gazebo)。Gazebo の 3D の画面も開く。
#                         壁や障害物にぶつかると止まる。シミュレーター・Nav2・動作チェックは今までどおり使える
#   ./sim.sh gznogui    … Gazebo を画面なしで動かす(軽い。LiDAR と物理だけ Gazebo)
#   ./sim.sh check      … 自動操縦の動作チェック(16 ケース)を、開いたらすぐ始める(nav も付く)。
#                         結果はシミュレーターの「シミュレーション」タブと ~/ros2_ws/check_results/ に出る
#   ./sim.sh check 15   … 15 番のケースだけを走らせる(3,15 のように並べてもよい。check も付く)
#   ./sim.sh check 15 x5 … 15 番を 5 回くり返す(たまにしか失敗しないケースが直ったかを確かめる)。
#                         x5 だけなら、16 ケース全部を 5 回
#   ./sim.sh check exit … 終わったらシミュレーターを閉じて、全部止める(合否は終了コード。0 = 全部合格)
#   ./sim.sh check headless … 画面を出さずに走らせて、終わったら閉じる(CI 用。ci_sim_check.sh が使う)
#   (swerve / omni / fw / joy / rviz / nav / noamcl / imu / noimu / check / gz は好きな順番で組み合わせられる。
#    例: ./sim.sh omni nav、./sim.sh omni check)
#   重いときは、シミュレーターの「シミュレーション」タブの「計算の重さ」で軽くして、起動し直す
#
# 起動する前に、変わったところだけ colcon build する(数秒)。Ctrl+C で全部止まる。
# ホストからはリポジトリの一番上の ./sim.sh(中でこれを呼ぶ)を使う。
set -eo pipefail
cd "$(dirname "$(readlink -f "$0")")"

drive=swerve
firmware=false
joy=false
rviz=false
nav=false
amcl=true
gazebo=false
gazebo_gui=true
imu=auto    # swerve.yaml / omni.yaml の use_imu(drive_setup の「IMU を使う」)で決める
for arg in "$@"; do
    case "$arg" in
        swerve | omni) drive=$arg ;;
        fw) firmware=true ;;
        joy) joy=true ;;
        rviz) rviz=true ;;
        nav) nav=true ;;
        noamcl) amcl=false ;;
        imu) imu=true ;;
        noimu) imu=false ;;
        check) nav=true; export SIM_CHECK=1 ;;
        # 終わったら閉じる(exit)/ 画面を出さない(headless。Qt を画面なしの offscreen で描く)
        exit) nav=true; export SIM_CHECK=1 SIM_CHECK_EXIT=1 ;;
        headless) nav=true; export SIM_CHECK=1 SIM_CHECK_EXIT=1 QT_QPA_PLATFORM=offscreen ;;
        # 動作チェックのケースの番号(15、3,15)と、くり返す回数(x5)。書いたら check も付ける
        [0-9]* | [0-9]*,*)
            if [[ ! "$arg" =~ ^[0-9]+(,[0-9]+)*$ ]]; then
                echo "ケースの番号は 15 や 3,15 のように書いてください: $arg" >&2
                exit 1
            fi
            nav=true; export SIM_CHECK=1 SIM_CHECK_CASES="$arg" ;;
        x[0-9]*)
            if [[ ! "$arg" =~ ^x[0-9]+$ ]]; then
                echo "くり返す回数は x5 のように書いてください: $arg" >&2
                exit 1
            fi
            nav=true; export SIM_CHECK=1 SIM_CHECK_TIMES="${arg#x}" ;;
        gz) gazebo=true ;;
        gznogui) gazebo=true; gazebo_gui=false ;;
        amcl) amcl=true ;;    # 前の使い方(今はふつうに AMCL を使う)
        *)
            echo "使い方: $0 [swerve|omni] [fw] [joy] [rviz] [nav] [noamcl] [imu|noimu] [check [15] [x5] [exit|headless]] [gz|gznogui]" >&2
            exit 1
            ;;
    esac
done

packages=("${drive}_drive" robot_nav)
if [ "$gazebo" = true ]; then
    packages+=(robot_gazebo)
fi
colcon build --symlink-install --packages-up-to "${packages[@]}"
source install/setup.bash
exec ros2 launch "${drive}_drive" "${drive}.launch.py" sim:=true console:=true \
    "firmware:=$firmware" "joy:=$joy" "rviz:=$rviz" "nav:=$nav" "amcl:=$amcl" "imu:=$imu" \
    "gazebo:=$gazebo" "gazebo_gui:=$gazebo_gui"
