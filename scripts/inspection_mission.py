import math
import time

import rclpy
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import TwistStamped
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from tf2_msgs.msg import TFMessage


def seconds(stamp):
    return stamp.sec + stamp.nanosec / 1e9


class InspectionMission(Node):
    def __init__(self):
        super().__init__('inspection_mission', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.pose = None
        self.shoulder = None
        self.request = None
        self.result = None

        self.create_subscription(TFMessage, '/gazebo/poses', self.on_pose, 10)
        self.create_subscription(JointState, '/gazebo/joint_states', self.on_joints, 10)
        self.base = self.create_publisher(TwistStamped, '/base_controller/cmd_vel', 10)
        self.arm = ActionClient(self, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')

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
            self.shoulder = (seconds(msg.header.stamp), time.monotonic(), msg.position[i])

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

    def stop(self):
        until = time.monotonic() + 0.5
        while time.monotonic() < until:
            self.speed(0.0)
            rclpy.spin_once(self, timeout_sec=0.02)

        if (self.request is not None and self.request.done()
                and self.request.exception() is None):
            handle = self.request.result()
            if handle is not None and handle.accepted and (self.result is None or not self.result.done()):
                cancel = handle.cancel_goal_async()
                rclpy.spin_until_future_complete(self, cancel, timeout_sec=1.0)
