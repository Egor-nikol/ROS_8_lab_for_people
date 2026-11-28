import argparse
import math
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node
from rclpy.parameter import Parameter
from tf2_msgs.msg import TFMessage


MAX_SPEED = 0.1       # м/с
TOLERANCE = 0.02      # Допуск положения, м.
STOP_ERROR = 0.005    # Начинаем остановку в 5 мм от цели.
REACH_TIME = 25.0     # Время достижения, с симуляции.
HOLD_TIME = 2.0       # Удержание, с симуляции.


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--distance', type=float, default=0.3)
    args = parser.parse_args()

    if not math.isfinite(args.distance) or not 0.1 <= args.distance <= 1.0:
        raise ValueError('Расстояние должно быть от 0.1 до 1.0 м')

    rclpy.init()
    node = Node(
        'move_base',
        parameter_overrides=[Parameter('use_sim_time', value=True)],
    )

    publisher = node.create_publisher(
        TwistStamped, '/base_controller/cmd_vel', 10
    )

    measurement = None
    received_at = None

    def receive_pose(message):
        nonlocal measurement, received_at

        for transform in message.transforms:
            if transform.child_frame_id != 'aircraft_inspector':
                continue
            if transform.header.frame_id != 'inspection':
                continue

            stamp = transform.header.stamp
            sim_time = stamp.sec + stamp.nanosec / 1_000_000_000
            p = transform.transform.translation
            q = transform.transform.rotation

            yaw = math.atan2(
                2 * (q.w * q.z + q.x * q.y),
                1 - 2 * (q.y * q.y + q.z * q.z),
            )

            measurement = (sim_time, p.x, p.y, yaw)
            received_at = time.monotonic()

    subscription = node.create_subscription(
        TFMessage, '/gazebo/poses', receive_pose, 100
    )

    def send_speed(speed):
        message = TwistStamped()
        message.header.stamp = node.get_clock().now().to_msg()
        message.header.frame_id = 'base_link'
        message.twist.linear.x = float(speed)
        publisher.publish(message)

    try:
        print('Ожидаем положение Gazebo и контроллер...')
        deadline = time.monotonic() + 10.0

        while True:
            rclpy.spin_once(node, timeout_sec=0.02)
            now_sim = node.get_clock().now().nanoseconds / 1_000_000_000

            if measurement is not None:
                age = now_sim - measurement[0]
                if (
                    now_sim > 0
                    and 0 <= age <= 0.5
                    and publisher.get_subscription_count() > 0
                ):
                    break

            if time.monotonic() > deadline:
                raise RuntimeError('Нет свежего положения или контроллера')

        start_stamp, start_x, start_y, start_yaw = measurement

        if not all(math.isfinite(v) for v in measurement):
            raise RuntimeError('Некорректные данные положения')

        if abs(start_yaw) > 0.05:
            raise RuntimeError('Робот развёрнут: перезапусти сцену')

        target_x = start_x + args.distance
        print(f'Начальное X: {start_x:.5f} м')
        print(f'Целевое X: {target_x:.5f} м')

        previous_stamp = start_stamp
        hold_start = None
        reached_at = None
        minimum = math.inf
        maximum = -math.inf
        count = 0
        deadline = time.monotonic() + 90.0

        while True:
            rclpy.spin_once(node, timeout_sec=0.02)
            stamp, x, y, yaw = measurement
            now_sim = node.get_clock().now().nanoseconds / 1_000_000_000

            if time.monotonic() - received_at > 3.0:
                raise RuntimeError('Перестали поступать измерения Gazebo')

            if time.monotonic() > deadline:
                raise RuntimeError('Истекло реальное время ожидания')

            if now_sim < start_stamp:
                raise RuntimeError('Время симуляции сброшено')

            if now_sim - stamp > 0.5:
                raise RuntimeError('Измерение положения устарело')

            if stamp == previous_stamp:
                continue

            if not all(math.isfinite(v) for v in measurement):
                raise RuntimeError('Некорректные данные положения')

            if stamp < previous_stamp or stamp - previous_stamp > 0.2:
                raise RuntimeError('Нарушена последовательность измерений')

            previous_stamp = stamp
            elapsed = stamp - start_stamp
            error = target_x - x

            if abs(y - start_y) > 0.03 or abs(yaw) > 0.05:
                raise RuntimeError('Робот отклонился от прямого движения')

            if hold_start is None:
                if elapsed > REACH_TIME:
                    raise RuntimeError('Цель не достигнута вовремя')

                if abs(error) <= STOP_ERROR:
                    send_speed(0.0)
                    hold_start = stamp
                    reached_at = elapsed
                    print(f'Начинаем удержание на {elapsed:.2f} с')
                else:
                    speed = max(-MAX_SPEED, min(MAX_SPEED, 0.8 * error))
                    send_speed(speed)
                    continue

            send_speed(0.0)

            if abs(error) > TOLERANCE:
                raise RuntimeError('Во время удержания X вышел за допуск')

            minimum = min(minimum, x)
            maximum = max(maximum, x)
            count += 1

            if stamp - hold_start >= HOLD_TIME:
                print('Проверка пройдена')
                print(f'Цель X: {target_x:.5f} м')
                print(f'X при удержании: {minimum:.5f}–{maximum:.5f} м')
                print(f'Время достижения: {reached_at:.2f} с симуляции')
                print(f'Удержание: {stamp - hold_start:.2f} с симуляции')
                print(f'Допуск: ±{TOLERANCE} м')
                print(f'Количество измерений удержания: {count}')
                break

    finally:
        for _ in range(10):
            send_speed(0.0)
            rclpy.spin_once(node, timeout_sec=0.02)
            time.sleep(0.02)

        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()