import time

import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node
from rclpy.parameter import Parameter


SPEED = 0.1       # Скорость вперёд, м/с.
DURATION = 3.0    # Время движения в симуляции, с.


def main():
    rclpy.init()
    node = Node(
        'move_base',
        parameter_overrides=[Parameter('use_sim_time', value=True)],
    )

    publisher = node.create_publisher(
        TwistStamped,
        '/base_controller/cmd_vel',
        10,
    )

    def send_speed(speed):
        message = TwistStamped()
        message.header.stamp = node.get_clock().now().to_msg()
        message.header.frame_id = 'base_link'
        message.twist.linear.x = speed
        message.twist.angular.z = 0.0
        publisher.publish(message)

    try:
        print('Ожидаем часы симуляции и контроллер...')
        deadline = time.monotonic() + 10.0

        while (
            node.get_clock().now().nanoseconds == 0
            or publisher.get_subscription_count() == 0
        ):
            rclpy.spin_once(node, timeout_sec=0.05)

            if time.monotonic() > deadline:
                raise RuntimeError('Нет часов симуляции или контроллера')

        start = node.get_clock().now().nanoseconds
        deadline = time.monotonic() + 30.0

        print(f'Движение: {SPEED} м/с, {DURATION} с')

        while True:
            rclpy.spin_once(node, timeout_sec=0.02)

            elapsed = (
                node.get_clock().now().nanoseconds - start
            ) / 1_000_000_000

            if elapsed < 0:
                raise RuntimeError('Время симуляции сброшено')

            if elapsed >= DURATION:
                break

            if time.monotonic() > deadline:
                raise RuntimeError('Истекло время ожидания движения')

            send_speed(SPEED)

    finally:
        print('Отправляем остановку')

        for _ in range(10):
            send_speed(0.0)
            rclpy.spin_once(node, timeout_sec=0.02)
            time.sleep(0.02)

        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()