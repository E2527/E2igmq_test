"""
ノードの設定(ROS のパラメーター)を、動いている途中で変えられるようにする(ロボットコンソールの「設定」タブ).

    live_params.attach(node, {
        'max_wheel_speed': (live_params.positive, lambda v: setattr(kin, 'max_wheel_speed', v)),
    })

並べた名前は、変えるとすぐに使う(先に全部の値を確かめてから、まとめて使う)。
並べていない名前も変えられるが、使うのは起動し直してから(返事の reason でそう知らせる)。
"""

from rcl_interfaces.msg import SetParametersResult


def positive(value):
    """正の数でなければ、理由を返す."""
    return None if isinstance(value, (int, float)) and value > 0 else '正の数にしてください'


def any_value(_value):
    """どんな値でもよい(確かめない)."""
    return None


def signs(value):
    """1 か -1 の並びでなければ、理由を返す."""
    ok = isinstance(value, (list, tuple)) and all(v in (1, -1) for v in value)
    return None if ok else '1 か -1 の並びにしてください'


def attach(node, appliers):
    """変えられる設定を登録する(appliers は {名前: (確かめる関数(値) → 理由 / None, 使う関数(値))})."""
    def callback(params):
        """全部の値を先に確かめ、1 つでもだめなら何も変えずに断る。よければ全部反映する."""
        for param in params:
            entry = appliers.get(param.name)
            if entry is not None:
                problem = entry[0](param.value)
                if problem:
                    return SetParametersResult(successful=False, reason=f'{param.name}: {problem}')
        later = []
        for param in params:
            entry = appliers.get(param.name)
            if entry is None:
                later.append(param.name)
            else:
                entry[1](param.value)
        reason = ('保存して起動し直すと反映: ' + ', '.join(later)) if later else ''
        return SetParametersResult(successful=True, reason=reason)

    return node.add_on_set_parameters_callback(callback)
