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
Shared builder for the fused camera-container launches.

Both the back-camera launch (``back_camera_container.py``) and the
multi-camera launch (``camera.launch.py``) use this module for:

* the per-camera ``component_container_mt`` with deferred component loading
  (the respawn/remapping fix);
* resolving ``image_record.yaml`` recording parameters and the
  fused / configuration-error / independent recorder decision;
* the shared startup log lines and record-related environment defaults.
"""

from dataclasses import dataclass
import math
from pathlib import Path
import sys

_LAUNCH_DIR = str(Path(__file__).resolve().parent)
if _LAUNCH_DIR not in sys.path:
    sys.path.insert(0, _LAUNCH_DIR)

from component_loader import LoadComposableNodesOrRestart  # noqa: E402
from image_record_config import (  # noqa: E402
    camera_node_name,
    classify_record_topic,
    container_name,
    default_record_environment,
    ensure_recorder_package,
    extract_publication_overrides,
    load_image_record_config,
    MODE_FUSED,
    MODE_INDEPENDENT,
    recorder_component,
    recorder_node,
    recorder_parameters,
)
from launch.actions import RegisterEventHandler, SetEnvironmentVariable  # noqa: E402
from launch.event_handlers import OnProcessStart  # noqa: E402
from launch.substitutions import LaunchConfiguration  # noqa: E402
from launch_ros.actions import ComposableNodeContainer  # noqa: E402
from launch_ros.descriptions import ComposableNode  # noqa: E402

RESPAWN_DELAY_S = 10


@dataclass(frozen=True)
class CameraSpec:
    """Camera node description shared by all fused-container launches."""

    name: str
    param_file: str
    namespace: str = ''
    remappings: tuple = ()
    # Parameter dictionaries appended after the parameter file (launch args or
    # forced node overrides).  Copied for every container start.
    parameter_overrides: tuple = ()


def announce_cameras(cameras, components):
    """Print the shared startup lines for the selected cameras/components."""
    print(f'[usb_cam] container components: {"+".join(components)}')
    for camera in cameras:
        print(f'[usb_cam] {camera.name} remappings: {list(camera.remappings)}')


def record_environment_actions(environ=None):
    """
    Launch actions providing the record environment defaults.

    Only variables missing from ``environ`` (the process environment when not
    given) are set; externally supplied TZ / VIDEO_SAVE_DAYS are passed through
    unchanged.
    """
    defaults = default_record_environment(environ)
    return [SetEnvironmentVariable(name, value) for name, value in defaults.items()]


def _parse_positive_int(value, name):
    try:
        parsed = int(value)
    except ValueError as error:
        raise ValueError(f'{name} must be an integer, got {value!r}') from error
    if parsed <= 0:
        raise ValueError(f'{name} must be positive, got {parsed}')
    return parsed


def _parse_positive_float(value, name):
    try:
        parsed = float(value)
    except ValueError as error:
        raise ValueError(f'{name} must be a number, got {value!r}') from error
    if not math.isfinite(parsed) or parsed <= 0:
        raise ValueError(f'{name} must be finite and positive, got {value!r}')
    return parsed


def parameter_overrides_from_launch_args(context):
    """
    Return camera parameter overrides from the optional launch arguments.

    Empty launch arguments mean "no override"; non-empty values are validated
    and returned as a dictionary (``image_width``, ``image_height``,
    ``framerate``).  The launch configurations use the ``usb_cam_`` prefix
    because ROS 2 launch configurations are global and generic names like
    ``params_file`` collide with sibling launches of a bringup file.
    """
    overrides = {}
    width = LaunchConfiguration('usb_cam_image_width').perform(context).strip()
    height = LaunchConfiguration('usb_cam_image_height').perform(context).strip()
    rate = LaunchConfiguration('usb_cam_framerate').perform(context).strip()
    if width:
        overrides['image_width'] = _parse_positive_int(width, 'image_width')
    if height:
        overrides['image_height'] = _parse_positive_int(height, 'image_height')
    if rate:
        overrides['framerate'] = _parse_positive_float(rate, 'framerate')
    return overrides


def resolve_recording_plan(cameras, components):
    """
    Resolve image_record.yaml for all cameras.

    Returns ``(recorder_params, recorder_modes)`` keyed by camera name; both
    empty when ``stream`` is not selected.  Raises on configuration errors
    (missing package/config/entry, topic mismatch).
    """
    if 'stream' not in components:
        return {}, {}
    ensure_recorder_package()
    record_config = load_image_record_config()
    print(f'[usb_cam] recording configuration: {record_config["path"]}')
    recorder_params = {}
    recorder_modes = {}
    for camera in cameras:
        parameters = recorder_parameters(
            camera.name, record_config, camera.param_file)
        publication_overrides = extract_publication_overrides(
            camera.parameter_overrides)
        # Fuse the recorder only when it records a topic this camera
        # publishes; a topic under the camera prefix must be published
        # (config error otherwise), any other prefix runs independently.
        mode = classify_record_topic(
            parameters['stream_topic'], camera.name, camera.namespace or '',
            camera.param_file, publication_overrides=publication_overrides or None)
        recorder_params[camera.name] = parameters
        recorder_modes[camera.name] = mode
        print(
            f'[usb_cam] {camera.name}: mode={mode} '
            f'record_topic={parameters["stream_topic"]} '
            f'compressed={parameters["is_compressed_image"]} '
            f'stream={parameters["stream_name"]} '
            f'topic={parameters["stream_enable_topic"]} '
            f'dir={parameters["video_dir"]}')
    return recorder_params, recorder_modes


def camera_container_actions(camera, components, recorder_params, recorder_modes, *,
                             extra_nodes=None, respawn_delay=RESPAWN_DELAY_S):
    """
    Build the container action and its deferred component loading.

    ``extra_nodes`` is an optional callable returning fresh ComposableNodes for
    every container start (used for the back camera's AprilTag component).
    """
    namespace = camera.namespace or ''
    container = ComposableNodeContainer(
        name=container_name(camera.name),
        namespace=namespace,
        package='rclcpp_components',
        executable='component_container_mt',
        # Loaded by the OnProcessStart handler below, so a respawned container
        # gets its components loaded again (the built-in one-shot load does not
        # re-run after respawn).
        composable_node_descriptions=[],
        output='screen',
        respawn=True,
        respawn_delay=respawn_delay,
    )

    def make_nodes():
        # Fresh objects for every container start: launch_ros keeps remappings
        # in a generator that is consumed by the first load.
        nodes = [
            ComposableNode(
                package='usb_cam', plugin='usb_cam::UsbCamNode',
                name=camera_node_name(camera.name),
                namespace=namespace,
                parameters=[camera.param_file] + [
                    dict(overrides) for overrides in camera.parameter_overrides],
                remappings=list(camera.remappings),
            )
        ]
        if 'stream' in components and recorder_modes.get(camera.name) == MODE_FUSED:
            nodes.append(recorder_component(camera.name, recorder_params[camera.name]))
        if extra_nodes is not None:
            nodes.extend(extra_nodes())
        return nodes

    def on_start(event, context):
        # Load through LoadComposableNodesOrRestart instead of the stock
        # LoadComposableNodes: the stock action only logs a failed load, which
        # leaves the container alive (without the failed camera component) and
        # therefore never triggers the respawn policy above.
        return [LoadComposableNodesOrRestart(
            composable_node_descriptions=make_nodes(),
            target_container=container,
            container_pid=event.pid,
        )]

    return [
        container,
        RegisterEventHandler(OnProcessStart(
            target_action=container,
            on_start=on_start,
        )),
    ]


def independent_recorder_actions(cameras, components, recorder_params, recorder_modes):
    """Build standalone recorder nodes for topics produced outside the camera."""
    actions = []
    for camera in cameras:
        if recorder_modes.get(camera.name) == MODE_INDEPENDENT:
            print(f'[usb_cam] {camera.name}: recorder starts independently')
            actions.append(recorder_node(camera.name, recorder_params[camera.name]))
    return actions
