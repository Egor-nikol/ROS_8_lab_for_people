import argparse
import math
from pathlib import Path
from queue import Empty, Queue
import signal
import subprocess
import sys
from threading import Thread
import time

import rclpy

from check_inspection_route import Observer, displacement, require, stamp
from inspection_route_mission import RouteMission, wrap


FAULT = 'FAULT_INJECTED: прекращаем принимать углы суставов'
ERROR = 'Нет свежих измерений Gazebo'


class FaultMission(RouteMission):
    def __init__(self, broken):
        self.injected = False
        self.broken = broken
        super().__init__()

    def on_joints(self, msg):
        if not self.injected:
            super().on_joints(msg)

    def tick(self):
        now = super().tick()
        if not self.injected and self.yaw >= 0.25:
            self.injected = True
            print(FAULT, flush=True)
        return now

    def fresh(self, sample):
        if self.broken and self.injected and sample is self.shoulder:
            return True
        return super().fresh(sample)


class PoseObserver(Observer):
    def on_pose(self, msg):
        for tf in msg.transforms:
            if (tf.header.frame_id == 'inspection'
                    and tf.child_frame_id == 'aircraft_inspector'):
                p, q = tf.transform.translation, tf.transform.rotation
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                self.record(self.poses, stamp(tf.header), p.x, p.y, yaw)
                break


def run_mission(broken):
    rclpy.init()
    node = FaultMission(broken)
    try:
        node.run(0.4, 45)
        print('SUCCESS: миссия дошла до конца')
        return 0
    except (RuntimeError, KeyboardInterrupt) as exc:
        print(f'FAILED: {exc or "миссия прервана"}', flush=True)
        return 1
    finally:
        try:
            if rclpy.ok():
                node.stop()
        finally:
            node.destroy_node()
            rclpy.try_shutdown()


def check(broken):
    rclpy.init()
    node = PoseObserver()
    child = None
    try:
        ready_by = time.monotonic() + 10
        while not node.poses:
            require(time.monotonic() < ready_by, 'Нет позы базы из Gazebo')
            rclpy.spin_once(node, timeout_sec=0.02)
        require(abs(node.poses[-1][3]) < 0.05, 'База не в исходном положении: перезапусти сцену')

        command = [sys.executable, '-u', str(Path(__file__).resolve()), '--worker']
        if broken:
            command.append('--broken')
        child = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1)
        output = Queue()

        def read_output():
            with child.stdout as stream:
                for line in stream:
                    output.put((time.monotonic(), line.rstrip()))

        reader = Thread(target=read_output, daemon=True)
        reader.start()
        injected = detected = None
        success = False

        def drain():
            nonlocal injected, detected, success
            while True:
                try:
                    when, line = output.get_nowait()
                except Empty:
                    return
                print(line, flush=True)
                if line == FAULT:
                    injected = when
                elif line == f'FAILED: {ERROR}':
                    detected = when
                elif line.startswith('SUCCESS:'):
                    success = True

        start = time.monotonic()
        while child.poll() is None:
            drain()
            now = time.monotonic()
            require(now - start < 45, 'Внешний таймаут теста')
            require(injected is None or now - injected < 4,
                    'Миссия не завершилась за 4 с после потери данных')
            rclpy.spin_once(node, timeout_sec=0.02)
        reader.join(timeout=1)
        require(not reader.is_alive(), 'Не удалось прочитать вывод миссии')
        drain()
        require(injected is not None, 'Сбой не был введён')
        require(child.returncode == 1 and not success and detected is not None, 'Миссия не сообщила об ожидаемой потере данных')
        require(0 <= detected - injected <= 2.0, 'Обнаружение потери данных заняло больше 2 с')

        # После выхода миссии проверяем неподвижность базы по свежим позам.
        since = node.now()
        end_by = time.monotonic() + 10
        while node.poses[-1][0] < since + 1.15:
            require(time.monotonic() < end_by, 'Нет свежих поз после отказа')
            rclpy.spin_once(node, timeout_sec=0.02)

        samples = [p for p in node.poses if p[0] > since]
        require(len(samples) >= 2 and samples[0][0] - since <= 0.15
                and samples[-1][0] - samples[0][0] >= 1.0
                and all(b[0] - a[0] <= 0.15 for a, b in zip(samples, samples[1:])),
                'Недостаточно свежих поз для проверки остановки')

        drift = max(displacement(p, samples[0]) for p in samples)
        rotation = max(abs(wrap(p[3] - samples[0][3])) for p in samples)
        require(drift <= 0.003 and rotation <= 0.01, f'База продолжила движение: {drift:.5f} м, {rotation:.5f} рад')
        print(f'Реакция: {detected - injected:.2f} с реального времени')
        print(f'После отказа: смещение {drift:.5f} м, поворот {rotation:.5f} рад '
              f'за {samples[-1][0] - samples[0][0]:.2f} с симуляции')
        print('PASS: потеря данных обнаружена, база остановилась')
        return 0
    except (RuntimeError, KeyboardInterrupt) as exc:
        print(f'FAIL: {exc or "тест прерван"}', file=sys.stderr)
        return 1
    finally:
        if child is not None and child.poll() is None:
            child.send_signal(signal.SIGINT)
            try:
                child.wait(timeout=3)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait(timeout=3)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--broken', action='store_true')
    parser.add_argument('--worker', action='store_true', help=argparse.SUPPRESS)
    args = parser.parse_args()
    raise SystemExit(run_mission(args.broken) if args.worker else check(args.broken))
