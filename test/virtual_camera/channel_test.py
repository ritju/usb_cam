#!/usr/bin/env python3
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

"""Channel-order test for the published image, driven by solid R/G/B frames.

The virtual camera (``v4l2_virtual_camera.cpp``) is set to solid-colour mode
(``USB_CAM_VIRTUAL_SOLID=red|green|blue``), so every captured frame is a known
pure colour.  The test starts the real node for each colour, subscribes to
``/rgb_camera_back/image_raw`` and checks the centre patch **after decoding the
bytes according to the message encoding** -- which is exactly what a downstream
consumer (AprilTag, recorder, ...) does.

Two cases are covered by default:

* ``undistort=on``  -- the node publishes ``bgr8`` (``undistortImage()``
  converts the capture ``rgb8`` buffer to BGR before publishing);
* ``undistort=off`` -- the node publishes the capture encoding ``rgb8``.

Any R/B (or other) channel swap shows up as a solid colour whose dominant
channel is wrong, e.g. a red input decoded as ``(0, 0, 255)``.

Usage:
    ./channel_test.py                 # both configurations, all three colours
    ./channel_test.py --undistort on  # only the undistorted path
    ./channel_test.py --undistort on --frames 8 --verbose
"""

import argparse
import os
import signal
import subprocess
import sys
import tempfile
import time

try:
    import numpy as np
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image
except ImportError as exc:  # pragma: no cover - environment problem
    sys.exit(f'ROS 2 python environment missing ({exc}); source install/setup.bash first')

IMAGE_TOPIC = '/rgb_camera_back/image_raw'
COLOURS = (
    ('red', (255, 0, 0)),
    ('green', (0, 255, 0)),
    ('blue', (0, 0, 255)),
)
CENTER_PATCH = 40
# Measured values on a correct pipeline are exactly 255 / 0; keep a margin for
# JPEG rounding and sws colour conversion.
DOMINANT_MIN = 180
OTHER_MAX = 80

_UNSET_VARS = (
    'USB_CAM_VIRTUAL_FRAMES',
    'USB_CAM_VIRTUAL_SOLID',
    'USB_CAM_VIRTUAL_WITHOUT_UNDISTORT',
    'USB_CAM_VIRTUAL_UNDISTORT_GPU',
    'USB_CAM_VIRTUAL_BAD_FRAME_EVERY',
    'USB_CAM_VIRTUAL_FPS',
)


class Collector(Node):
    """Collect image messages and keep the raw payload for channel checks."""

    def __init__(self):
        super().__init__('virtual_camera_channel_test')
        self.messages = []
        self.create_subscription(
            Image, IMAGE_TOPIC, self.on_image, qos_profile_sensor_data)

    def on_image(self, message):
        if len(self.messages) < 64:
            self.messages.append(message)


def _decode(message):
    """Return (rgb array, encoding) for a sensor_msgs/Image payload."""
    width = message.width
    height = message.height
    step = message.step
    raw = np.frombuffer(bytes(message.data), dtype=np.uint8)
    if raw.size != step * height:
        raise ValueError(f'data is {raw.size} bytes, expected step*height={step * height}')
    pixels = raw.reshape(height, step)[:, :width * 3].reshape(height, width, 3)
    if message.encoding == 'rgb8':
        return pixels, message.encoding
    if message.encoding == 'bgr8':
        return pixels[:, :, ::-1], message.encoding
    raise ValueError(f'unexpected encoding {message.encoding!r}')


def _center_median(message):
    rgb, encoding = _decode(message)
    height, width = rgb.shape[0], rgb.shape[1]
    half = CENTER_PATCH // 2
    centre = rgb[height // 2 - half:height // 2 + half,
                 width // 2 - half:width // 2 + half]
    medians = np.median(centre.reshape(-1, 3), axis=0)
    return tuple(int(round(value)) for value in medians), encoding


def _terminate(process):
    try:
        os.killpg(os.getpgid(process.pid), signal.SIGTERM)
    except ProcessLookupError:
        return
    try:
        process.wait(timeout=5)
    except subprocess.TimeoutExpired:
        try:
            os.killpg(os.getpgid(process.pid), signal.SIGKILL)
        except ProcessLookupError:
            pass
        process.wait()


def run_case(run_script, collector, colour, undistort, frames, timeout, verbose):
    """Start the node once for one solid colour; return per-frame medians."""
    env = os.environ.copy()
    for name in _UNSET_VARS:
        env.pop(name, None)
    env['USB_CAM_VIRTUAL_SOLID'] = colour
    if not undistort:
        env['USB_CAM_VIRTUAL_WITHOUT_UNDISTORT'] = '1'

    collector.messages.clear()
    log = tempfile.NamedTemporaryFile(prefix=f'vcam-{colour}-', suffix='.log',
                                      delete=False)
    log_path = log.name
    try:
        process = subprocess.Popen(
            [run_script, '-p', 'device_open_delay_ms:=0'],
            env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    finally:
        log.close()

    try:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and len(collector.messages) < frames:
            rclpy.spin_once(collector, timeout_sec=0.5)
        captured = list(collector.messages[:frames])
    finally:
        _terminate(process)

    if verbose:
        print(f'    node log: {log_path}')
    if len(captured) < frames:
        with open(log_path, 'r', encoding='utf-8', errors='replace') as handle:
            tail = ''.join(handle.readlines()[-10:])
        raise RuntimeError(
            f'only {len(captured)}/{frames} frames captured for {colour} '
            f'(undistort={undistort}); node log:\n{tail}')

    return [(_center_median(message), message) for message in captured]


def expected_encoding(undistort):
    return 'bgr8' if undistort else 'rgb8'


def check_case(undistort, colour, expected_rgb, results):
    failures = []
    for (measured, encoding), message in results:
        wrong_encoding = encoding != expected_encoding(undistort)
        dominant = measured.index(max(measured))
        others = [value for index, value in enumerate(measured) if index != dominant]
        wrong_colour = (max(measured) < DOMINANT_MIN or max(others) > OTHER_MAX or
                        dominant != expected_rgb.index(255))
        if wrong_encoding or wrong_colour:
            failures.append(
                f'{colour}: encoding={encoding} rgb={measured} '
                f'frame={message.header.stamp.sec}.{message.header.stamp.nanosec:09d}')

    status = 'PASS' if not failures else 'FAIL'
    # Report the last frame: with the historical encoding bug the first frame
    # is still correct and only later frames are swapped.
    last = results[-1][0] if results else ((0, 0, 0), '?')
    print(f'  [{status}] undistort={"on" if undistort else "off":3s} {colour:5s} '
          f'encoding={last[1]:5s} last_rgb={str(last[0]):15s} frames={len(results)}')
    for failure in failures[:5]:
        print(f'         {failure}')
    return not failures


def main():
    parser = argparse.ArgumentParser(
        description='Verify the published image channel order with solid R/G/B frames.')
    parser.add_argument('--undistort', choices=('on', 'off', 'both'), default='both',
                        help='which undistort configuration to test (default: both)')
    parser.add_argument('--frames', type=int, default=5,
                        help='frames to inspect per colour (default: 5)')
    parser.add_argument('--timeout', type=float, default=25.0,
                        help='seconds to wait for each colour (default: 25)')
    parser.add_argument('--verbose', action='store_true', help='print node log paths')
    args = parser.parse_args()

    run_script = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                              'run_virtual_camera.sh')
    if not os.access(run_script, os.X_OK):
        sys.exit(f'run script not found or not executable: {run_script}')

    rclpy.init()
    collector = Collector()
    ok = True
    try:
        for undistort in ([True] if args.undistort == 'on' else
                          [False] if args.undistort == 'off' else [True, False]):
            for colour, expected_rgb in COLOURS:
                results = run_case(run_script, collector, colour, undistort,
                                   args.frames, args.timeout, args.verbose)
                ok = check_case(undistort, colour, expected_rgb, results) and ok
    finally:
        collector.destroy_node()
        rclpy.shutdown()

    print('RESULT:', 'PASS' if ok else 'FAIL')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
