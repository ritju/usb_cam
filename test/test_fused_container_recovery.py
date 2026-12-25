# Copyright 2026 usb_cam Authors
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
Regression tests: a failed camera startup must restart the fused container.

A composable container catches a component constructor exception and keeps
running, and the stock launch_ros LoadComposableNodes action only logs the
failure.  Without a restart the fused camera stack stays alive without its
camera forever.  These tests cover both layers:

* the failure-aware component loader terminates the container process on a
  failed load / timeout / exception, and
* the launch container is built with respawn=True, wired to that loader, and
  actually respawns after a component load failure or a camera startup
  exception.
"""

import importlib.util
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import textwrap
import threading
import time
from types import SimpleNamespace
import unittest

REPO_ROOT = Path(__file__).resolve().parents[1]
LAUNCH_DIR = REPO_ROOT / 'launch'
sys.path.insert(0, str(LAUNCH_DIR))

if (importlib.util.find_spec('launch') is None or
        importlib.util.find_spec('launch_ros') is None):
    raise unittest.SkipTest('ROS 2 launch_ros is not available')

import component_loader  # noqa: E402
import fused_camera_container as fused  # noqa: E402
import pytest  # noqa: E402


class _FakeFuture:
    """Future returned by the fake load_node client."""

    def __init__(self, response=None, error=None, done=True):
        self._response = response
        self._error = error
        self._done = done
        self._callbacks = []
        self.cancelled = False

    def add_done_callback(self, callback):
        if self._done:
            callback(self)
        else:
            self._callbacks.append(callback)

    def exception(self):
        return self._error

    def result(self):
        return self._response

    def cancel(self):
        self.cancelled = True


class _FakeClient:
    """Minimal rclpy client double for the loader unit tests."""

    def __init__(self, response=None, error=None, available=True, done=True):
        self._response = response
        self._error = error
        self._available = available
        self._done = done

    def wait_for_service(self, timeout_sec=1.0):
        return self._available

    def call_async(self, request):
        return _FakeFuture(self._response, self._error, self._done)


def _request():
    return SimpleNamespace(node_name='fused_rgb_cam_front',
                           plugin_name='usb_cam::UsbCamNode')


def _context():
    return SimpleNamespace(is_shutdown=False)


def _make_loader(monkeypatch, *, pid=4321, timeout_s=60.0, alive=True):
    container = SimpleNamespace(node_name='fused_usbcam_front')
    loader = component_loader.LoadComposableNodesOrRestart(
        composable_node_descriptions=[],
        target_container=container,
        container_pid=pid,
        timeout_s=timeout_s,
    )
    kills = []
    monkeypatch.setattr(component_loader, 'terminate_process',
                        lambda value: kills.append(value) or True)
    monkeypatch.setattr(component_loader, 'process_alive', lambda value: alive)
    monkeypatch.setattr(component_loader, 'add_node_name',
                        lambda context, name: None)
    return loader, kills


def test_terminate_process_sends_sigkill(monkeypatch):
    calls = []
    monkeypatch.setattr(component_loader.os, 'kill',
                        lambda pid, sig: calls.append((pid, sig)))
    assert component_loader.terminate_process(1234) is True
    assert calls == [(1234, signal.SIGKILL)]
    assert component_loader.terminate_process(None) is False

    def _gone(pid, sig):
        raise ProcessLookupError

    monkeypatch.setattr(component_loader.os, 'kill', _gone)
    assert component_loader.terminate_process(1234) is False


def test_process_alive_detects_gone_process():
    child = subprocess.Popen([sys.executable, '-c', 'pass'])
    child.wait()
    assert component_loader.process_alive(child.pid) is False
    assert component_loader.process_alive(os.getpid()) is True
    assert component_loader.process_alive(None) is True


def test_process_alive_detects_zombie():
    child = subprocess.Popen([sys.executable, '-c', 'pass'])
    try:
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline and child.poll() is None:
            time.sleep(0.02)
        # The child exited but has not been waited for yet: it is a zombie and
        # must be treated as dead (a respawned loader must take over).
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline and component_loader.process_alive(child.pid):
            time.sleep(0.02)
        assert component_loader.process_alive(child.pid) is False
    finally:
        child.wait()


def test_loader_success_keeps_container(monkeypatch):
    loader, kills = _make_loader(monkeypatch)
    loaded = []
    monkeypatch.setattr(component_loader, 'add_node_name',
                        lambda context, name: loaded.append(name))
    client = _FakeClient(response=SimpleNamespace(
        success=True, full_node_name='/fused_rgb_cam_front', error_message=''))
    assert loader._load_one(_request(), _context(), client,
                            time.monotonic() + 10.0) is True
    assert kills == []
    assert loaded == ['/fused_rgb_cam_front']


def test_loader_failed_response_restarts_container(monkeypatch):
    loader, kills = _make_loader(monkeypatch)
    client = _FakeClient(response=SimpleNamespace(
        success=False, full_node_name='', error_message='constructor threw'))
    assert loader._load_one(_request(), _context(), client,
                            time.monotonic() + 10.0) is False
    assert kills == [4321]


def test_loader_exception_restarts_container(monkeypatch):
    loader, kills = _make_loader(monkeypatch)
    client = _FakeClient(error=RuntimeError('service gone'))
    assert loader._load_one(_request(), _context(), client,
                            time.monotonic() + 10.0) is False
    assert kills == [4321]


def test_loader_timeout_without_service_restarts_container(monkeypatch):
    loader, kills = _make_loader(monkeypatch, timeout_s=0.0)
    client = _FakeClient(available=False)
    assert loader._load_one(_request(), _context(), client,
                            time.monotonic() - 1.0) is False
    assert kills == [4321]


def test_loader_timeout_waiting_for_response_restarts_container(monkeypatch):
    loader, kills = _make_loader(monkeypatch)
    client = _FakeClient(done=False)
    assert loader._load_one(_request(), _context(), client,
                            time.monotonic() + 0.05) is False
    assert kills == [4321]


def test_loader_does_not_kill_when_container_is_already_dead(monkeypatch):
    loader, kills = _make_loader(monkeypatch, alive=False)
    client = _FakeClient(available=False)
    assert loader._load_one(_request(), _context(), client,
                            time.monotonic() + 10.0) is False
    assert kills == []


def test_camera_container_actions_respawn_and_loader_wiring(monkeypatch):
    captured = {}

    class _FakeContainer:
        """Capture container kwargs without starting a ROS process."""

        def __init__(self, **kwargs):
            captured['container_kwargs'] = kwargs
            self.node_name = kwargs['name']

    def _fake_on_process_start(*, target_action, on_start):
        captured['on_start'] = on_start
        return 'on-process-start-handler'

    monkeypatch.setattr(fused, 'ComposableNodeContainer', _FakeContainer)
    monkeypatch.setattr(fused, 'OnProcessStart', _fake_on_process_start)
    monkeypatch.setattr(fused, 'RegisterEventHandler',
                        lambda handler: ('registered', handler))

    camera = fused.CameraSpec(
        name='rgb_camera_front',
        param_file='/tmp/front.yaml',
        remappings=(('image_raw', 'rgb_camera_front/image_raw'),),
    )
    actions = fused.camera_container_actions(
        camera, ('camera',), {}, {}, respawn_delay=1.0)

    kwargs = captured['container_kwargs']
    assert kwargs['name'] == 'fused_usbcam_front'
    assert kwargs['respawn'] is True
    assert kwargs['respawn_delay'] == 1.0
    assert actions[0].__class__ is _FakeContainer
    assert actions[1] == ('registered', 'on-process-start-handler')

    loader_actions = captured['on_start'](SimpleNamespace(pid=4321), None)
    assert len(loader_actions) == 1
    loader = loader_actions[0]
    assert isinstance(loader, component_loader.LoadComposableNodesOrRestart)
    assert loader.container_pid == 4321
    assert loader.container_name == 'fused_usbcam_front'


def _wait_for_lines(proc, predicate, timeout_s):
    lines = []

    def _reader():
        for line in proc.stdout:
            lines.append(line)

    thread = threading.Thread(target=_reader, daemon=True)
    thread.start()
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if predicate(''.join(lines)):
            break
        if proc.poll() is not None and not thread.is_alive():
            break
        time.sleep(0.1)
    return ''.join(lines)


def _stop_launch(proc, pgid):
    for sig in (signal.SIGINT, signal.SIGKILL):
        try:
            os.killpg(pgid, sig)
        except (ProcessLookupError, PermissionError):
            pass
        try:
            proc.wait(timeout=4)
            break
        except subprocess.TimeoutExpired:
            continue
    # Clean up any child (e.g. a respawned container) left in the process group.
    try:
        os.killpg(pgid, signal.SIGKILL)
    except (ProcessLookupError, PermissionError):
        pass


def _run_launch(launch_file, env, predicate, timeout_s):
    ros2 = shutil.which('ros2')
    if ros2 is None:
        pytest.skip('ros2 launch is not available in this test environment')
    proc = subprocess.Popen(
        [ros2, 'launch', str(launch_file)],
        env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
        text=True, start_new_session=True)
    pgid = os.getpgid(proc.pid)
    try:
        output = _wait_for_lines(proc, predicate, timeout_s)
    finally:
        _stop_launch(proc, pgid)
    return output


def _launch_env(base=None):
    env = os.environ.copy() if base is None else base
    env['ROS_DOMAIN_ID'] = str(120 + os.getpid() % 50)
    env['ROS_LOCALHOST_ONLY'] = '1'
    return env


def test_launch_respawns_container_after_component_load_failure(tmp_path):
    launch_file = tmp_path / 'loader_respawn.launch.py'
    launch_file.write_text(textwrap.dedent(f"""\
        import sys
        sys.path.insert(0, {str(LAUNCH_DIR)!r})
        from launch import LaunchDescription
        from launch.actions import RegisterEventHandler
        from launch.event_handlers import OnProcessStart
        from launch_ros.actions import ComposableNodeContainer
        from launch_ros.descriptions import ComposableNode
        from component_loader import LoadComposableNodesOrRestart


        def generate_launch_description():
            container = ComposableNodeContainer(
                name='fused_usbcam_test', namespace='',
                package='rclcpp_components', executable='component_container_mt',
                output='screen', respawn=True, respawn_delay=1.0)

            def on_start(event, context):
                return [LoadComposableNodesOrRestart(
                    composable_node_descriptions=[ComposableNode(
                        package='usb_cam', plugin='usb_cam::MissingPlugin',
                        name='missing_node')],
                    target_container=container, container_pid=event.pid)]

            return LaunchDescription([
                container,
                RegisterEventHandler(OnProcessStart(
                    target_action=container, on_start=on_start)),
            ])
    """), encoding='utf-8')

    output = _run_launch(
        launch_file, _launch_env(),
        lambda text: (
            "terminating container '/fused_usbcam_test'" in text
            and text.count('process started with pid') >= 2),
        timeout_s=15.0)

    assert "terminating container '/fused_usbcam_test'" in output, output
    assert output.count('process started with pid') >= 2, output


def _usb_cam_launch_env():
    try:
        from ament_index_python.packages import get_package_share_directory
        share = Path(get_package_share_directory('usb_cam'))
    except Exception:
        pytest.skip('usb_cam package share directory is not available')
    prefix = share.parents[1]
    env = _launch_env()
    env['AMENT_PREFIX_PATH'] = f"{prefix}:{env.get('AMENT_PREFIX_PATH', '')}"
    env['LD_LIBRARY_PATH'] = f"{prefix / 'lib'}:{env.get('LD_LIBRARY_PATH', '')}"
    return env


def test_launch_respawns_container_after_camera_startup_exception(tmp_path):
    camera_yaml = tmp_path / 'bad_camera.yaml'
    camera_yaml.write_text(textwrap.dedent("""\
        /**:
            ros__parameters:
              video_device: "/dev/does_not_exist"
              framerate: 10.0
              io_method: "mmap"
              frame_id: "camera"
              pixel_format: "mjpeg2rgb"
              av_device_format: "YUV422P"
              image_width: "not_an_int"
              image_height: 480
              camera_name: "front_camera"
              camera_info_url: ""
              undistort_image: false
              pub_raw: true
              pub_compressed: false
    """), encoding='utf-8')
    launch_file = tmp_path / 'camera_recovery.launch.py'
    launch_file.write_text(textwrap.dedent(f"""\
        import sys
        sys.path.insert(0, {str(LAUNCH_DIR)!r})
        from launch import LaunchDescription
        from fused_camera_container import CameraSpec, camera_container_actions


        def generate_launch_description():
            camera = CameraSpec(
                name='rgb_camera_front',
                param_file={str(camera_yaml)!r},
                remappings=(('image_raw', 'rgb_camera_front/image_raw'),),
            )
            return LaunchDescription(camera_container_actions(
                camera, ('camera',), {{}}, {{}}, respawn_delay=1.0))
    """), encoding='utf-8')

    output = _run_launch(
        launch_file, _usb_cam_launch_env(),
        lambda text: (
            'Camera startup failed' in text
            and text.count('process started with pid') >= 2),
        timeout_s=15.0)

    assert 'Camera startup failed' in output, output
    assert output.count('process started with pid') >= 2, output
