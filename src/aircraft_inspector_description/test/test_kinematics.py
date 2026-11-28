
import math
from pathlib import Path
import subprocess
import tempfile
import time
import uuid

from ament_index_python.packages import (
    get_package_prefix,
    get_package_share_directory,
)
import pytest
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformException, TransformListener
import xml.etree.ElementTree as ET
import yaml


def test_camera_position_in_two_poses():
    package = Path(get_package_share_directory('aircraft_inspector_description'))
    model = (package / 'urdf' / 'inspector.urdf').read_text(encoding='utf-8')
    joints = [joint.attrib['name'] for joint in ET.fromstring(model).findall('joint')
              if joint.attrib['type'] != 'fixed']

    x, y, z = 0.39727727120834, 0.02764452665650, 1.16066759184554
    poses = [
        ('pose_1', {}, (x, y, z)),
        ('pose_2', {'base_x_joint': 0.5, 'turret_joint': math.pi / 2},
         (0.5 - y, x, z)),
    ]

    prefix = '/kinematics_' + uuid.uuid4().hex
    remaps = [
        '-r', '/tf:=' + prefix + '/tf',
        '-r', '/tf_static:=' + prefix + '/tf_static',
        '-r', 'joint_states:=' + prefix + '/joint_states',
        '-r', 'robot_description:=' + prefix + '/robot_description',
    ]
    executable = (Path(get_package_prefix('robot_state_publisher'))
                  / 'lib/robot_state_publisher/robot_state_publisher')

    with tempfile.TemporaryDirectory() as directory:
        parameters = Path(directory) / 'parameters.yaml'
        parameters.write_text(yaml.safe_dump({
            '/**': {'ros__parameters': {
                'robot_description': model,
                'publish_frequency': 100.0,
                'use_sim_time': False,
            }},
        }), encoding='utf-8')

        context = Context()
        rclpy.init(context=context)
        node = Node('camera_kinematics_test', namespace=prefix, context=context,
                    cli_args=['--ros-args', *remaps], use_global_arguments=False)
        executor = SingleThreadedExecutor(context=context)
        executor.add_node(node)
        buffer = Buffer(node=node)
        listener = TransformListener(buffer, node)
        publisher = node.create_publisher(JointState, prefix + '/joint_states', 10)
        process = None

        with (Path(directory) / 'publisher.log').open('w+') as log:
            try:
                process = subprocess.Popen(
                    [str(executable), '--ros-args', '--params-file', str(parameters),
                     '-r', '__node:=kinematics_publisher', *remaps],
                    stdout=log, stderr=subprocess.STDOUT,
                )

                for label, changes, expected in poses:
                    actual = None
                    deadline = time.monotonic() + 20.0
                    while time.monotonic() < deadline and actual is None:
                        if process.poll() is not None:
                            log.flush()
                            log.seek(0)
                            pytest.fail('robot_state_publisher завершился:\n' + log.read())

                        message = JointState()
                        message.header.stamp = node.get_clock().now().to_msg()
                        message.name = joints
                        message.position = [float(changes.get(name, 0.0)) for name in joints]
                        publisher.publish(message)
                        stamp = Time.from_msg(message.header.stamp)

                        for _ in range(10):
                            executor.spin_once(timeout_sec=0.02)
                            try:
                                transform = buffer.lookup_transform(
                                    'world', 'camera_optical_frame', stamp)
                            except TransformException:
                                continue
                            p = transform.transform.translation
                            actual = (p.x, p.y, p.z)
                            break

                    assert actual is not None, f'{label}: TF не получен за 20 секунд'
                    print(f'\n{label}: expected={expected}, TF={actual}')
                    assert actual == pytest.approx(expected, abs=0.0001, rel=0), label
            finally:
                if process is not None and process.poll() is None:
                    process.terminate()
                    try:
                        process.wait(timeout=5)
                    except subprocess.TimeoutExpired:
                        process.kill()
                        process.wait(timeout=5)
                listener.unregister()
                executor.remove_node(node)
                executor.shutdown()
                node.destroy_node()
                rclpy.shutdown(context=context)
