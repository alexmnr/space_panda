"""Exercise the link with mock manager services; no robot or shared TF topics."""

import copy
import math
import os
from pathlib import Path
import signal
import subprocess
import threading
import time
import uuid

import pytest
import rclpy
from geometry_msgs.msg import TransformStamped
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.executors import SingleThreadedExecutor
from robot_manager_interfaces.msg import PoseServo
from robot_manager_interfaces.srv import StartAdmittancePoseServo
from std_srvs.srv import Trigger
from tf2_ros import StaticTransformBroadcaster
import yaml


def wait_for(predicate, timeout=10.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(0.02)
    raise AssertionError('Timed out waiting for mock link condition')


@pytest.fixture
def link(tmp_path):
    token = 'link_test_' + uuid.uuid4().hex
    remaps = ['--ros-args', '-r', f'/tf:=/{token}/tf',
              '-r', f'/tf_static:=/{token}/tf_static']
    context = rclpy.context.Context()
    rclpy.init(context=context)
    node = rclpy.create_node(token, context=context, cli_args=remaps)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    thread = threading.Thread(target=executor.spin)
    thread.start()

    source = Path(__file__).resolve().parents[1] / 'config' / 'space_panda_link.yaml'
    config = yaml.safe_load(source.read_text())
    params = config['/**/space_panda_link']['ros__parameters']
    leader, follower = token + '_leader', token + '_follower'
    params.update(leader_ns=leader, follower_ns=follower)
    params['wrench_passthrough']['enabled'] = False
    params['damping']['enabled'] = False
    params['mimicing']['scale'] = 0.5
    # Distinct values ensure every request field is loaded from YAML.
    params['admittance'] = {
        'target_wrench': [1.0, -2.0, 3.0, -0.1, 0.2, -0.3],
        'selection_vector': [True, False, True, False, True, False],
        'mass': [11.0, 12.0, 13.0, 1.1, 1.2, 1.3],
        'damping': [101.0, 102.0, 103.0, 2.1, 2.2, 2.3],
        'stiffness': [201.0, 202.0, 203.0, 3.1, 3.2, 3.3],
        'max_velocity': [0.11, 0.12, 0.13, 0.21, 0.22, 0.23],
    }
    frames = []
    for child in [leader + '_ft_frame', follower + '_tool0']:
        frame = TransformStamped()
        frame.header.frame_id = 'world'
        frame.child_frame_id = child
        frame.transform.rotation.w = 1.0
        frames.append(frame)
    broadcaster = StaticTransformBroadcaster(node)
    broadcaster.sendTransform(frames)

    class MockLink:
        starts = []
        stops = 0
        poses = []
        accept = True
        start_delay = 0.0
        process = None

        def launch(self):
            path = tmp_path / 'link.yaml'
            path.write_text(yaml.safe_dump(config))
            self.log = (tmp_path / 'link.log').open('w+')
            self.process = subprocess.Popen(
                ['ros2', 'run', 'space_panda_link', 'space_panda_link',
                 *remaps, '-r', f'__ns:=/{token}', '--params-file', str(path)],
                stdout=self.log, stderr=subprocess.STDOUT,
                start_new_session=True)

        def stop_process(self):
            if self.process and self.process.poll() is None:
                os.killpg(self.process.pid, signal.SIGINT)
                try:
                    self.process.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    os.killpg(self.process.pid, signal.SIGKILL)
                    self.process.wait(timeout=5)
                    raise

        def move_leader(self):
            frames[0].transform.translation.x = 0.2
            frames[0].transform.rotation.z = math.sin(0.2)
            frames[0].transform.rotation.w = math.cos(0.2)
            broadcaster.sendTransform(frames)

        def set_enabled(self, value, name='enabled'):
            client = node.create_client(SetParameters, f'/{token}/space_panda_link/set_parameters')
            assert client.wait_for_service(timeout_sec=5.0)
            request = SetParameters.Request(parameters=[Parameter(
                name=name, value=ParameterValue(
                    type=ParameterType.PARAMETER_BOOL, bool_value=value))])
            future = client.call_async(request)
            wait_for(future.done)
            assert future.result().results[0].successful
            node.destroy_client(client)

    mock = MockLink()

    def start(request, response):
        mock.starts.append(copy.deepcopy(request))
        time.sleep(mock.start_delay)
        response.success = mock.accept
        response.message = 'mock start'
        return response

    def stop(request, response):
        mock.stops += 1
        response.success = True
        return response

    node.create_service(StartAdmittancePoseServo, f'/{follower}/start_admittance_pose_servo', start)
    node.create_service(Trigger, f'/{follower}/stop_admittance_pose_servo', stop)
    node.create_subscription(PoseServo, f'/{follower}/admittance_pose_servo', mock.poses.append, 10)
    mock.params = params
    mock.follower = follower
    try:
        yield mock
    finally:
        try:
            mock.stop_process()
        finally:
            if mock.process:
                mock.log.seek(0)
                print(mock.log.read())
                mock.log.close()
            executor.shutdown()
            thread.join(timeout=5)
            node.destroy_node()
            context.shutdown()


def test_config_stream_disable_and_shutdown(link):
    link.launch()
    wait_for(lambda: len(link.poses) >= 5)
    assert len(link.starts) == 1
    request = link.starts[0]
    expected = link.params['admittance']
    wrench = request.target_wrench
    assert [wrench.force.x, wrench.force.y, wrench.force.z,
            wrench.torque.x, wrench.torque.y, wrench.torque.z] == expected['target_wrench']
    for field in ['selection_vector', 'mass', 'damping', 'stiffness', 'max_velocity']:
        assert list(getattr(request, field)) == expected[field]
    pose = link.poses[-1]
    assert pose.frame_id == 'follower_reference'
    assert pose.target_id == link.follower + '_tool0'
    assert pose.target_pose.orientation.w == pytest.approx(1.0)
    assert pose.target_pose.position.x == pytest.approx(0.0)
    link.move_leader()
    wait_for(lambda: abs(link.poses[-1].target_pose.position.x - 0.1) < 1e-6)
    assert link.poses[-1].target_pose.orientation.z == pytest.approx(math.sin(0.1))

    link.set_enabled(False)
    assert link.stops == 1
    time.sleep(0.1)  # Drain messages already in DDS queues.
    count = len(link.poses)
    time.sleep(0.1)
    assert len(link.poses) == count
    link.set_enabled(True)
    wait_for(lambda: len(link.poses) > count)
    assert len(link.starts) == 2
    link.set_enabled(False, 'mimicing.enabled')
    assert link.stops == 2
    link.set_enabled(True, 'mimicing.enabled')
    wait_for(lambda: len(link.starts) == 3)
    wait_for(lambda: len(link.poses) > count + 5)
    link.stop_process()
    assert link.process.returncode == 0
    assert link.stops == 3


def test_rejected_start_does_not_stream_or_stop_another_controller(link):
    link.accept = False
    link.launch()
    wait_for(lambda: len(link.starts) == 1)
    time.sleep(0.2)
    assert not link.poses
    link.stop_process()
    assert link.stops == 0


def test_late_start_is_stopped_without_streaming(link):
    link.start_delay = 5.5  # Exceed the link's response deadline.
    link.launch()
    wait_for(lambda: link.stops == 1)
    assert not link.poses


def test_shutdown_waits_for_inflight_start_and_stops_it(link):
    link.start_delay = 0.5
    link.launch()
    wait_for(lambda: len(link.starts) == 1)
    link.stop_process()
    assert link.stops == 1
    assert not link.poses


@pytest.mark.parametrize('field,values', [
    ('mass', [1.0]),
    ('mass', [0.0] * 6),
    ('damping', [-1.0] * 6),
    ('max_velocity', [-0.1] * 6),
    ('selection_vector', [True] * 5),
])
def test_invalid_admittance_config_is_rejected(link, field, values):
    link.params['admittance'][field] = values
    link.launch()
    link.process.wait(timeout=5)
    assert link.process.returncode != 0
    assert not link.starts
    assert not link.poses
