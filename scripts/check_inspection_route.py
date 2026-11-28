import argparse
import math
from pathlib import Path
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from tf2_msgs.msg import TFMessage

from inspection_route_mission import JOINTS, RouteMission


def stamp(header):
    return header.stamp.sec + header.stamp.nanosec / 1e9


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def displacement(a, b):
    return math.hypot(a[1] - b[1], a[2] - b[2])


def in_pose(measured, target):
    return all(abs(a - b) <= 0.03 for a, b in zip(measured, target))


class Observer(Node):
    def __init__(self):
        super().__init__(
            'inspection_route_check',
            parameter_overrides=[Parameter('use_sim_time', value=True)],
        )
        self.poses = []
        self.joints = []
        self.create_subscription(TFMessage, '/gazebo/poses', self.on_pose, 10)
        self.create_subscription(JointState, '/gazebo/joint_states', self.on_joints, 10)

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def record(self, rows, t, *values):
        lag = self.now() - t
        if t > 0 and -0.1 <= lag <= 0.5 and all(map(math.isfinite, values)):
            if not rows or t - rows[-1][0] >= 0.019:
                rows.append((t, *values))

    def on_pose(self, msg):
        for tf in msg.transforms:
            if (tf.header.frame_id == 'inspection'
                    and tf.child_frame_id == 'aircraft_inspector'):
                p = tf.transform.translation
                self.record(self.poses, stamp(tf.header), p.x, p.y)
                break

    def on_joints(self, msg):
        positions = dict(zip(msg.name, msg.position))
        if all(name in positions for name in JOINTS):
            self.record(self.joints, stamp(msg.header),
                        *(positions[name] for name in JOINTS))


def validate(poses, joints, distance, angle):
    # Ищем первый разворот турели от исходной позы.
    first = next((t for t, turret, *_ in joints if abs(turret) > 0.08), None)
    require(first is not None, 'Первый проход не начался')

    def base_at(t):
        before = [p for p in poses if p[0] <= t]
        require(before and t - before[-1][0] <= 0.15,
                'Нет свежей позы базы перед началом прохода')
        return before[-1]

    def check_covered(rows, start, end, label):
        require(rows and rows[0][0] - start <= 0.15
                and end - rows[-1][0] <= 0.15
                and all(b[0] - a[0] <= 0.15 for a, b in zip(rows, rows[1:])),
                f'{label}: пропуск измерений')

    def check_stop(t, label):
        base = base_at(t)
        window = [p for p in poses if t - 1.0 <= p[0] <= t]
        check_covered(window, t - 1.0, t, label)
        require(max(displacement(p, window[0]) for p in window) <= 0.002,
                f'{label}: база не стояла перед началом движения руки')
        return base

    base1 = check_stop(first, 'Проход 1')
    # Переезд заметен по смещению от первой точки после начала сканирования.
    departed = next((t for t, x, y in poses
                     if t > first and x - base1[1] > 0.01), None)
    require(departed is not None, 'Не обнаружен переезд ко второй точке')
    before_drive = [row for row in joints if row[0] <= departed]
    require(before_drive and departed - before_drive[-1][0] <= 0.15
            and in_pose(before_drive[-1][1:], [0.0] * len(JOINTS)),
            'Перед переездом рука не вернулась в исходную позу')

    second = next((t for t, turret, *_ in joints
                   if t > departed and abs(turret) > 0.08), None)
    require(second is not None, 'Второй проход не начался')
    base2 = check_stop(second, 'Проход 2')
    expected_x = base1[1] + distance
    require(abs(base2[1] - expected_x) <= 0.02,
            f'База: ожидалось X={expected_x:.5f}, получено {base2[1]:.5f} м')
    require(abs(base2[2] - base1[2]) <= 0.03, 'База отклонилась по Y')

    def check_scan(start, end, base, label):
        # make_arc не обращается к состоянию узла: только к геометрии.
        target = RouteMission.make_arc(None, angle, base[2])(16)
        begin = previous = None
        for t, *values in joints:
            if not start <= t <= end:
                continue
            if previous is not None and t - previous > 0.15:
                begin = None
            previous = t
            if not in_pose(values, target):
                begin = None
                continue
            if begin is None:
                begin = t
            if t - begin >= 2.0:
                window = [p for p in poses if start <= p[0] <= t]
                check_covered(window, start, t, label)
                require(max(displacement(p, base) for p in window) <= 0.003,
                        f'{label}: база сдвинулась во время сканирования')
                print(f'{label}: плечо {values[1]:.5f} рад, '
                      f'цель {target[1]:.5f} рад; удержание {t - begin:.2f} с')
                return
        raise RuntimeError(f'{label}: нет двух секунд удержания в допуске')

    check_scan(first, departed, base1, 'Проход 1')
    end = min(poses[-1][0], joints[-1][0])
    check_scan(second, end, base2, 'Проход 2')
    # Проверяем и итоговое состояние, после выхода процесса миссии.
    final_start = end - 2.0
    final_joints = [row for row in joints if final_start <= row[0] <= end]
    final_poses = [row for row in poses if final_start <= row[0] <= end]
    check_covered(final_joints, final_start, end, 'Итог: рука')
    check_covered(final_poses, final_start, end, 'Итог: база')
    target = RouteMission.make_arc(None, angle, base2[2])(16)
    require(all(in_pose(row[1:], target) for row in final_joints),
            'В конце рука не удерживает расчётную позу')
    require(all(displacement(row, base2) <= 0.003 for row in final_poses),
            'В конце база не стоит')
    print(f'База: цель X={expected_x:.5f} м, измерено X={base2[1]:.5f} м')
    print('PASS: оба прохода выполнены после остановки базы; итоговая поза удержана')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--distance', type=float, required=True)
    parser.add_argument('--angle', type=float, required=True)
    args = parser.parse_args()
    if not (0.2 <= args.distance <= 0.8 and 25 <= args.angle <= 45):
        parser.error('Допустимо: --distance 0.2–0.8 м, --angle 25–45°')

    rclpy.init()
    node = Observer()
    child = None
    try:
        ready_by = time.monotonic() + 10
        while not (node.poses and node.joints):
            require(time.monotonic() < ready_by, 'Не получены измерения Gazebo')
            rclpy.spin_once(node, timeout_sec=0.02)

        require(in_pose(node.joints[-1][1:], [0.0] * len(JOINTS)),
                'Рука не в начальной позе: перезапусти сцену')
        script = Path(__file__).with_name('inspection_route_mission.py')
        child = subprocess.Popen([
            sys.executable, str(script), '--distance', str(args.distance),
            '--angle', str(args.angle),
        ])

        deadline = time.monotonic() + 390
        while child.poll() is None:
            require(time.monotonic() < deadline, 'Внешний таймаут миссии')
            rclpy.spin_once(node, timeout_sec=0.02)
        require(child.returncode == 0, f'Миссия завершилась с кодом {child.returncode}')

        # Записываем ещё две секунды симуляции после выхода миссии.
        final_until = node.now() + 2.15
        deadline = time.monotonic() + 10
        while min(node.poses[-1][0], node.joints[-1][0]) < final_until:
            require(time.monotonic() < deadline, 'Нет итоговых измерений Gazebo')
            rclpy.spin_once(node, timeout_sec=0.02)

        validate(node.poses, node.joints, args.distance, args.angle)
        return 0
    except (RuntimeError, KeyboardInterrupt) as exc:
        print(f'FAIL: {exc or "проверка прервана"}', file=sys.stderr)
        return 1
    finally:
        if child is not None and child.poll() is None:
            child.terminate()
            try:
                child.wait(timeout=3)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
