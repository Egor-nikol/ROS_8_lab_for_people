import argparse
import math
import time

import rclpy
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import TwistStamped
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from tf2_msgs.msg import TFMessage
from trajectory_msgs.msg import JointTrajectoryPoint


def seconds(stamp):
    return stamp.sec + stamp.nanosec / 1e9


class InspectionMission(Node):
    def __init__(self):
        super().__init__(
            'inspection_mission',
            parameter_overrides=[Parameter('use_sim_time', value=True)],
        )
        self.pose = None
        self.shoulder = None
        self.request = None
        self.result = None

        self.create_subscription(TFMessage, '/gazebo/poses', self.on_pose, 10)
        self.create_subscription(
            JointState, '/gazebo/joint_states', self.on_joints, 10
        )
        self.base = self.create_publisher(
            TwistStamped, '/base_controller/cmd_vel', 10
        )
        self.arm = ActionClient(
            self, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory'
        )

    def on_pose(self, msg):
        for tf in msg.transforms:
            if (tf.header.frame_id == 'inspection'
                    and tf.child_frame_id == 'aircraft_inspector'):
                p = tf.transform.translation
                self.pose = (seconds(tf.header.stamp), time.monotonic(), p.x, p.y)
                break

    def on_joints(self, msg):
        if 'shoulder_joint' not in msg.name:
            return
        i = msg.name.index('shoulder_joint')
        if i < len(msg.position):
            self.shoulder = (
                seconds(msg.header.stamp), time.monotonic(), msg.position[i]
            )

    def sim_time(self):
        return self.get_clock().now().nanoseconds / 1e9

    def fresh(self, sample):
        return (
            sample is not None
            and self.sim_time() > 0
            and time.monotonic() - sample[1] <= 0.5
            and -0.1 <= self.sim_time() - sample[0] <= 0.5
            and all(math.isfinite(value) for value in sample[2:])
        )

    def speed(self, value):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.twist.linear.x = float(value)
        self.base.publish(msg)

    def wait_ready(self):
        deadline = time.monotonic() + 10.0
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.02)
            if (self.fresh(self.pose) and self.fresh(self.shoulder)
                    and self.base.get_subscription_count() > 0
                    and self.arm.server_is_ready()):
                return
        raise RuntimeError('Контроллеры или измерения не готовы за 10 с')

    def tick(self):
        rclpy.spin_once(self, timeout_sec=0.02)
        now = self.sim_time()
        wall = time.monotonic()
        if wall >= self.deadline:
            raise RuntimeError('Истекло общее время миссии')
        if now < self.last_clock:
            raise RuntimeError('Время Gazebo сбросилось')
        if now > self.last_clock:
            self.last_clock, self.clock_seen = now, wall
        if wall - self.clock_seen > 1.0:
            raise RuntimeError('Остановились часы Gazebo')
        if not self.fresh(self.pose) or not self.fresh(self.shoulder):
            raise RuntimeError('Нет свежих измерений Gazebo')
        return now

    def drive(self, distance):
        start_x, start_y = self.pose[2:]
        target_x = start_x + distance
        start = self.sim_time()
        braking = False
        stop_stamp = None
        last_stamp = None

        self.get_logger().info(f'DRIVE: цель X = {target_x:.3f} м')
        while self.tick() - start <= 25.0:
            stamp, _, x, y = self.pose
            if stamp == last_stamp:
                continue
            last_stamp = stamp

            error = target_x - x
            if abs(y - start_y) > 0.03:
                raise RuntimeError('База отклонилась от прямой')
            if abs(error) > 0.02:
                braking, stop_stamp = False, None
            if abs(error) <= 0.005:
                braking = True

            if not braking:
                self.speed(max(-0.1, min(0.1, 0.8 * error)))
                continue

            self.speed(0.0)
            if stop_stamp is None or math.hypot(x - stop_x, y - stop_y) > 0.002:
                stop_stamp, stop_x, stop_y = stamp, x, y
            if stamp - stop_stamp >= 1.0:
                self.get_logger().info(f'BASE_STOPPED: X = {x:.5f} м')
                return target_x, x, y

        raise RuntimeError('База не достигла цели с остановкой за 25 с симуляции')

    def scan(self, angle, target_x, stop_x, stop_y):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = [
            'turret_joint', 'shoulder_joint', 'elbow_joint',
            'camera_tilt_joint', 'camera_pan_joint',
        ]
        final_tilt = 0.559 - (angle + 0.150)
        waypoints = [
            (8, [1.466, 0.200, 0.180, -0.158, 0.0],
                [0.0, 0.0, 0.0, 0.0, 0.0]),
            (12, [1.466, 0.030, -0.040, 0.174, 0.0],
                 [0.0, -0.044, -0.060, 0.090, 0.0]),
            (16, [1.466, angle, -0.300, final_tilt, 0.0],
                 [0.0, 0.0, 0.0, 0.0, 0.0]),
        ]
        for t, positions, velocities in waypoints:
            point = JointTrajectoryPoint()
            point.positions = positions
            point.velocities = velocities
            point.time_from_start.sec = t
            goal.trajectory.points.append(point)

        def scan_tick():
            now = self.tick()
            x, y = self.pose[2:]
            if (abs(x - target_x) > 0.02
                    or math.hypot(x - stop_x, y - stop_y) > 0.003):
                raise RuntimeError('База сдвинулась во время прохода камеры')
            return now

        log = self.get_logger()
        log.info('SCAN: нижняя поза, затем плавный проход вверх')
        start = self.sim_time()
        self.request = self.arm.send_goal_async(goal)

        while not self.request.done():
            if scan_tick() - start > 3.0:
                raise RuntimeError('Контроллер руки не ответил')
        handle = self.request.result()
        if not handle.accepted:
            raise RuntimeError('Контроллер руки отклонил траекторию')

        self.result = handle.get_result_async()
        while not self.result.done():
            if scan_tick() - start > 20.0:
                raise RuntimeError('Проход камеры не завершился за 20 с симуляции')
        response = self.result.result()
        if response.status != GoalStatus.STATUS_SUCCEEDED or response.result.error_code:
            raise RuntimeError(f'Ошибка контроллера руки: {response.result.error_string}')

        log.info('HOLD: проверяем конечный угол плеча')
        finished = self.sim_time()
        hold_start = None
        while scan_tick() - finished <= 3.0:
            stamp, _, measured = self.shoulder
            if stamp <= finished:
                continue
            if abs(measured - angle) > 0.03:
                raise RuntimeError(f'Угол плеча вне допуска: {measured:.5f} рад')
            if hold_start is None:
                hold_start = stamp
            if stamp - hold_start >= 2.0:
                log.info(f'Плечо: {measured:.5f} рад, удержание 2 с')
                return
        raise RuntimeError('Не удалось подтвердить удержание плеча')

    def run(self, distance, angle):
        self.get_logger().info(f'WAIT: расстояние {distance:.3f} м, угол {angle:.3f} рад')
        self.wait_ready()
        self.last_clock = self.sim_time()
        self.clock_seen = time.monotonic()
        self.deadline = self.clock_seen + 90.0
        self.scan(angle, *self.drive(distance))

    def stop(self):
        until = time.monotonic() + 0.5
        while time.monotonic() < until:
            self.speed(0.0)
            rclpy.spin_once(self, timeout_sec=0.02)

        if (self.request is not None and self.request.done()
                and self.request.exception() is None):
            handle = self.request.result()
            if handle is not None and handle.accepted and (
                self.result is None or not self.result.done()
            ):
                cancel = handle.cancel_goal_async()
                rclpy.spin_until_future_complete(self, cancel, timeout_sec=1.0)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--distance', type=float, required=True)
    parser.add_argument('--angle', type=float, required=True)
    args = parser.parse_args()
    if not 0.2 <= args.distance <= 0.8 or not -0.20 <= args.angle <= -0.10:
        parser.error('Расстояние: 0.2–0.8 м; конечный угол плеча: от −0.20 до −0.10 рад')

    rclpy.init()
    node = InspectionMission()
    status = 1
    try:
        node.run(args.distance, args.angle)
        node.get_logger().info('SUCCESS: база стоит, проход камеры выполнен')
        status = 0
    except (RuntimeError, KeyboardInterrupt) as exc:
        node.get_logger().error(f'FAILED: {exc or "миссия прервана"}')
    finally:
        try:
            if rclpy.ok():
                node.stop()
        finally:
            node.destroy_node()
            rclpy.try_shutdown()
    return status


if __name__ == '__main__':
    raise SystemExit(main())