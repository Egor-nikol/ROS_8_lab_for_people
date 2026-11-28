import math
import time
from collections import deque
import argparse

from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
import rclpy
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectoryPoint


# Угол плеча в радианах: от -0.5 до 0.8.
SHOULDER_ANGLE = 0.2
# Длительность движения в секундах.
DURATION = 5
# Допустимая ошибка угла, рад.
TOLERANCE = 0.03
# Время удержания по часам Gazebo, с.
HOLD_TIME = 2.0

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--angle', type=float, required=True)
    args = parser.parse_args()
    SHOULDER_ANGLE = args.angle

    if not math.isfinite(SHOULDER_ANGLE):
        raise ValueError('Угол должен быть конечным числом')

    if not -0.5 < SHOULDER_ANGLE < 0.8:
        raise ValueError('Допустимый угол: от -0.5 до 0.8 рад (не включая границы)')

    rclpy.init()

    node = Node('move_arm', parameter_overrides=[Parameter('use_sim_time', value=True)])

    samples = deque()

    def receive_measurement(message):
        if 'shoulder_joint' not in message.name:
            return

        index = message.name.index('shoulder_joint')
        if index >= len(message.position):
            return

        angle = message.position[index]
        stamp = message.header.stamp
        sim_time = stamp.sec + stamp.nanosec / 1_000_000_000

        samples.append((sim_time, angle))

    subscription = node.create_subscription(JointState, '/gazebo/joint_states', receive_measurement, 100)

    client = ActionClient(
        node,
        FollowJointTrajectory,
        '/arm_controller/follow_joint_trajectory',
    )

    handle = None
    result_future = None

    try:
        print('Ожидаем контроллер...')
        if not client.wait_for_server(timeout_sec=10.0):
            raise RuntimeError('Контроллер руки недоступен')

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = [
            'turret_joint',
            'shoulder_joint',
            'elbow_joint',
            'camera_tilt_joint',
            'camera_pan_joint',
        ]

        point = JointTrajectoryPoint()
        point.positions = [0.0, float(SHOULDER_ANGLE), 0.0, 0.0, 0.0]
        point.time_from_start.sec = DURATION
        goal.trajectory.points = [point]

        print(f'Отправляем угол плеча: {SHOULDER_ANGLE} рад')
        print('Ожидаем часы и свежие измерения Gazebo...')
        deadline = time.monotonic() + 10.0

        while True:
            rclpy.spin_once(node, timeout_sec=0.02)
            now_sim = node.get_clock().now().nanoseconds / 1_000_000_000

            if samples and now_sim > 0:
                stamp, angle = samples[-1]
                age = now_sim - stamp

                if 0 <= age <= 0.5 and math.isfinite(angle):
                    break

            if time.monotonic() > deadline:
                raise RuntimeError('Нет часов или свежих измерений Gazebo')

        command_time = node.get_clock().now().nanoseconds / 1_000_000_000
        samples.clear()
        future = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)

        if not future.done():
            raise RuntimeError('Нет ответа на отправку цели')

        handle = future.result()
        if not handle.accepted:
            raise RuntimeError('Контроллер отклонил цель')

        print('Цель принята. Ожидаем завершения...')
        result_future = handle.get_result_async()
        rclpy.spin_until_future_complete(
            node, result_future, timeout_sec=30.0
        )

        if not result_future.done():
            raise RuntimeError('Истекло время ожидания движения')

        response = result_future.result()
        result = response.result

        print('Статус:', response.status)
        print('Код результата:', result.error_code)
        print('Описание:', result.error_string)

        if response.status != 4 or result.error_code != 0:
            raise RuntimeError('Движение не завершилось успешно')

        print('Контроллер сообщил об успешном завершении')
        reached_stamp = None
        previous = command_time
        last_angle = None

        for stamp, angle in samples:
            if stamp <= command_time:
                continue

            if not math.isfinite(angle):
                raise RuntimeError('Некорректный угол из Gazebo')

            if stamp <= previous or stamp - previous > 0.2:
                raise RuntimeError('Пропуск или нарушение времени измерений')

            previous = stamp
            last_angle = angle

            if abs(angle - SHOULDER_ANGLE) <= TOLERANCE:
                if reached_stamp is None:
                    reached_stamp = stamp
            else:
                reached_stamp = None

        if reached_stamp is None:
            raise RuntimeError('Достижение цели не подтверждено Gazebo')

        reach_time = reached_stamp - command_time
        if reach_time > DURATION + 2.0:
            raise RuntimeError('Цель достигнута слишком поздно')

        print(f'Целевой угол: {SHOULDER_ANGLE:.5f} рад')
        print(f'Угол по Gazebo: {last_angle:.5f} рад')
        print(f'Время достижения: {reach_time:.3f} с симуляции')

        print('Проверяем удержание по данным Gazebo...')

        # Проверяем только измерения, сделанные после результата action.
        cutoff = node.get_clock().now().nanoseconds / 1_000_000_000
        samples.clear()

        hold_start = None
        previous_stamp = None
        minimum = math.inf
        maximum = -math.inf
        count = 0

        deadline = time.monotonic() + 30.0
        last_received = time.monotonic()

        while True:
            rclpy.spin_once(node, timeout_sec=0.02)

            while samples:
                stamp, angle = samples.popleft()

                if stamp <= cutoff:
                    continue

                if not math.isfinite(angle):
                    raise RuntimeError('Gazebo передал некорректный угол')

                now_sim = node.get_clock().now().nanoseconds / 1_000_000_000
                if now_sim - stamp > 0.5:
                    raise RuntimeError('Измерение Gazebo устарело')

                if previous_stamp is not None:
                    if stamp <= previous_stamp:
                        raise RuntimeError('Время измерений не увеличивается')
                    if stamp - previous_stamp > 0.2:
                        raise RuntimeError('Слишком большой пропуск измерений')

                previous_stamp = stamp
                last_received = time.monotonic()

                if abs(angle - SHOULDER_ANGLE) > TOLERANCE:
                    raise RuntimeError(
                        f'Угол {angle:.5f} рад вышел за допуск '
                        f'от цели {SHOULDER_ANGLE:.5f} рад'
                    )

                if hold_start is None:
                    hold_start = stamp

                minimum = min(minimum, angle)
                maximum = max(maximum, angle)
                count += 1

                if stamp - hold_start >= HOLD_TIME:
                    print(f'Проверка пройдена: удержание {HOLD_TIME} с')
                    print(
                        f'Измеренный угол: от {minimum:.5f} '
                        f'до {maximum:.5f} рад'
                    )
                    print(f'Допуск: ±{TOLERANCE} рад')
                    print(f'Количество измерений: {count}')
                    return

            if time.monotonic() - last_received > 3.0:
                raise RuntimeError('Нет свежих измерений Gazebo')

            if time.monotonic() > deadline:
                raise RuntimeError('Истекло время проверки удержания')

    finally:
        if handle is not None and handle.accepted:
            if result_future is None or not result_future.done():
                cancel = handle.cancel_goal_async()
                rclpy.spin_until_future_complete(
                    node, cancel, timeout_sec=2.0
                )

        client.destroy()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()