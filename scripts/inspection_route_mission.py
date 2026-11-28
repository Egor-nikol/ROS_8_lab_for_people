import argparse
import cmath
import math
import time

import rclpy
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import TwistStamped
from trajectory_msgs.msg import JointTrajectoryPoint

from inspection_mission import InspectionMission


JOINTS = [
    'turret_joint', 'shoulder_joint', 'elbow_joint',
    'camera_tilt_joint', 'camera_pan_joint',
]


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class RouteMission(InspectionMission):
    def on_pose(self, msg):
        super().on_pose(msg)
        for tf in msg.transforms:
            if (tf.header.frame_id == 'inspection'
                    and tf.child_frame_id == 'aircraft_inspector'):
                q = tf.transform.rotation
                self.yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                                      1 - 2 * (q.y * q.y + q.z * q.z)
                                    )
                break

    def on_joints(self, msg):
        super().on_joints(msg)
        positions = dict(zip(msg.name, msg.position))
        if all(name in positions for name in JOINTS):
            self.arm_positions = [positions[name] for name in JOINTS]

    def turn(self, heading):
        self.get_logger().info(f'TURN: цель {math.degrees(heading):.0f}°')
        begun = self.sim_time()
        settled = None
        last_stamp = None

        while self.tick() - begun < 15:
            stamp = self.pose[0]
            if stamp == last_stamp:
                continue
            last_stamp = stamp
            error = wrap(heading - self.yaw)

            msg = TwistStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            if abs(error) <= 0.012:
                if settled is None:
                    settled = stamp
            else:
                settled = None
                msg.twist.angular.z = max(-0.5, min(0.5, 1.8 * error))
            self.base.publish(msg)

            if settled is not None and stamp - settled >= 0.5:
                self.speed(0)
                return

        raise RuntimeError('База не закончила поворот за 15 с симуляции')

    def approach(self):
        self.get_logger().info('APPROACH: подъезд к фюзеляжу до Y = 0.42 м')
        begun = self.sim_time()
        settled = None
        last_stamp = None

        while self.tick() - begun < 20:
            stamp, _, x, y = self.pose
            if stamp == last_stamp:
                continue
            last_stamp = stamp
            error = 0.42 - y

            if abs(error) > 0.005:
                settled = None
                self.speed(max(-0.08, min(0.08, 0.8 * error)))
                continue

            self.speed(0)
            if settled is None or math.hypot(x - settled[1], y - settled[2]) > 0.002:
                settled = (stamp, x, y)
            if stamp - settled[0] >= 1.0:
                return

        raise RuntimeError('База не остановилась у точки подъезда')

    def make_arc(self, end_angle, base_y):
        center = complex(1.25 - base_y, 1.28)
        shoulder_origin = complex(0.002093, 0.5375)
        upper_arm = complex(-0.67770, 0.425119)
        forearm = complex(0.88406, 0.168615)
        camera_offset = complex(0.19005, 0.029433)

        def pose(t):
            u = max(0.0, min(1.0, t / 16))
            u = u * u * (3 - 2 * u)
            phi = math.radians(-45 + (end_angle + 45) * u)
            camera = center + 0.52 * complex(-math.cos(phi), math.sin(phi))
            rotation = 0.1532 + phi
            wrist = camera - shoulder_origin - camera_offset * cmath.exp(-1j * rotation)

            cos_delta = (
                (abs(wrist)**2 - abs(upper_arm)**2 - abs(forearm)**2)
                / (2 * abs(upper_arm) * abs(forearm))
            )
            if not -1 <= cos_delta <= 1:
                raise RuntimeError('Камера не достаёт до точки дуги')

            delta = -math.acos(cos_delta)
            shoulder = wrap(
                cmath.phase(upper_arm) - cmath.phase(wrist)
                + cmath.phase(abs(upper_arm) + abs(forearm) * cmath.exp(1j * delta))
            )
            elbow = wrap(cmath.phase(forearm) - cmath.phase(upper_arm) - delta)
            tilt = wrap(rotation - shoulder - elbow)

            if not (-0.5 <= shoulder <= 0.8 and -1.5 <= elbow <= 0.5
                    and -math.pi / 2 <= tilt <= math.pi / 2):
                raise RuntimeError(
                    f'Дуга {math.degrees(phi):.1f}°, база Y={base_y:.3f} м: '
                    f'плечо={shoulder:.3f}, локоть={elbow:.3f}, '
                    f'наклон камеры={tilt:.3f} рад')

            return [1.466, shoulder, elbow, tilt, 0.0]

        return pose

    def arc_points(self, pose, reverse=False):
        points = []
        for i in range(17):
            t = 16 - i if reverse else i
            point = JointTrajectoryPoint()
            point.positions = pose(t)
            if i in (0, 16):
                point.velocities = [0.0] * 5
            else:
                step = -0.01 if reverse else 0.01
                before, after = pose(t - step), pose(t + step)
                point.velocities = [(b - a) / 0.02 for a, b in zip(before, after)]
            point.time_from_start.sec = (1 if reverse else 12) + i
            points.append(point)

        if reverse:
            zero = JointTrajectoryPoint()
            zero.positions = [0.0] * 5
            zero.velocities = [0.0] * 5
            zero.time_from_start.sec = 29
            points.append(zero)

        return points

    def move_arm(self, points, stop_x, stop_y):
        def arm_tick():
            now = self.tick()
            x, y = self.pose[2:]
            if math.hypot(x - stop_x, y - stop_y) > 0.003:
                raise RuntimeError('База сдвинулась во время движения руки')
            return now

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = JOINTS
        goal.trajectory.points = points

        begun = self.sim_time()
        self.result = None
        self.request = self.arm.send_goal_async(goal)
        while not self.request.done():
            if arm_tick() - begun > 3:
                raise RuntimeError('Контроллер руки не ответил')
        handle = self.request.result()
        if not handle.accepted:
            raise RuntimeError('Контроллер отклонил траекторию')

        self.result = handle.get_result_async()
        while not self.result.done():
            if arm_tick() - begun > points[-1].time_from_start.sec + 5:
                raise RuntimeError('Рука не закончила движение вовремя')
        response = self.result.result()
        if response.status != GoalStatus.STATUS_SUCCEEDED or response.result.error_code:
            raise RuntimeError(f'Ошибка контроллера: {response.result.error_string}')

        finished = self.sim_time()
        hold = None
        target = points[-1].positions

        while arm_tick() - finished <= 3:
            stamp = self.shoulder[0]
            if stamp <= finished or not hasattr(self, 'arm_positions'):
                continue
            if any(not math.isfinite(a) or abs(a - b) > 0.03
                   for a, b in zip(self.arm_positions, target)):
                hold = None
                continue
            if hold is None:
                hold = stamp
            if stamp - hold >= 2:
                self.get_logger().info(
                    f'HOLD: 2 с, плечо {self.shoulder[2]:.5f} рад'
                )
                return

        raise RuntimeError('Не удалось подтвердить удержание позы руки')

    def run(self, distance, angle):
        log = self.get_logger()
        log.info('WAIT: готовим маршрут из двух точек')
        self.wait_ready()
        self.last_clock = self.sim_time()
        self.clock_seen = time.monotonic()
        self.deadline = self.clock_seen + 360

        self.turn(math.pi / 2)
        self.approach()
        self.turn(0.0)

        log.info('SCAN 1: первый проход камеры')
        x, y = self.pose[2:]
        arc = self.make_arc(angle, y)
        self.move_arm(self.arc_points(arc), x, y)

        log.info('STOW: возвращаем руку перед переездом')
        self.move_arm(self.arc_points(arc, reverse=True), x, y)

        log.info('DRIVE 2: переезд вдоль фюзеляжа')
        _, x, y = self.drive(distance)
        log.info('SCAN 2: второй проход камеры')
        arc = self.make_arc(angle, y)
        self.move_arm(self.arc_points(arc), x, y)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--distance', type=float, required=True)
    parser.add_argument('--angle', type=float, required=True)
    args = parser.parse_args()
    if not 0.2 <= args.distance <= 0.8 or not 25 <= args.angle <= 45:
        parser.error('Расстояние между точками: 0.2–0.8 м; конец дуги: 25–45°')

    rclpy.init()
    node = RouteMission()
    try:
        node.run(args.distance, args.angle)
        node.get_logger().info('SUCCESS: обе полосы пройдены, база остановлена')
        return 0
    except (RuntimeError, KeyboardInterrupt) as exc:
        node.get_logger().error(f'FAILED: {exc or "миссия прервана"}')
        return 1
    finally:
        try:
            if rclpy.ok():
                node.stop()
        finally:
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
