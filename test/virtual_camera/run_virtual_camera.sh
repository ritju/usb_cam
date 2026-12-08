#!/usr/bin/env bash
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
#
# Run usb_cam against the LD_PRELOAD virtual V4L2 camera.
#
#   ./run_virtual_camera.sh                       # 640x480, CPU undistort
#   USB_CAM_VIRTUAL_UNDISTORT_GPU=1 ./run_virtual_camera.sh
#   USB_CAM_VIRTUAL_WITHOUT_UNDISTORT=1 ./run_virtual_camera.sh
#   USB_CAM_VIRTUAL_WIDTH=1280 USB_CAM_VIRTUAL_HEIGHT=1024 ./run_virtual_camera.sh
#   USB_CAM_VIRTUAL_BAD_FRAME_EVERY=5 ./run_virtual_camera.sh   # frame-sanity test
#   USB_CAM_VIRTUAL_SOLID=red ./run_virtual_camera.sh           # solid R/G/B frame
#
# Any extra arguments are forwarded to the node, e.g.
#   ./run_virtual_camera.sh -p publish_rate:=5.0
#
# Publishes (same names as the deployed back camera):
#   /rgb_camera_back/image_raw, /rgb_camera_back/camera_info

set -euo pipefail

script_dir=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)

# shellcheck source=env.sh
source "$script_dir/env.sh"

if ! ros2 pkg prefix usb_cam >/dev/null 2>&1; then
  echo "usb_cam 不在 ROS 环境里，请先构建并 source install/setup.bash" >&2
  exit 1
fi
prefix=$(ros2 pkg prefix usb_cam)

shim=${USB_CAM_VIRTUAL_SHIM:-$prefix/lib/usb_cam/libusb_cam_virtual_camera.so}
if [ ! -f "$shim" ]; then
  cat >&2 <<EOF
找不到虚拟相机垫片: $shim
先构建（BUILD_TESTING 默认开启，需要 libjpeg）：
  colcon build --merge-install --cmake-args -DCMAKE_PREFIX_PATH="/opt/opencv_lib;/opt/pcl_lib;/opt/depends/install"
EOF
  exit 1
fi

frames=${USB_CAM_VIRTUAL_FRAMES:-$script_dir/frames}
if [ -n "${USB_CAM_VIRTUAL_SOLID:-}" ]; then
  # Solid-colour mode ignores the frame directory entirely.
  unset USB_CAM_VIRTUAL_FRAMES || true
elif [ -d "$frames" ] && compgen -G "$frames/*.jpg" >/dev/null; then
  export USB_CAM_VIRTUAL_FRAMES=$frames
else
  cat >&2 <<EOF
帧目录为空: $frames
可以用真实 back 相机录制抽取一帧序列（脚本只依赖 python3 标准库）：
  $script_dir/extract_frames.py \\
      --bag /home/sherlock/data/rosbags/imu_3d_lidar_full/mk29/bag_recordings/recording_20260605_171202 \\
      --topic /rgb_camera_back/compressed --out "$frames"
本次将回退到内置测试图案继续运行。
EOF
  unset USB_CAM_VIRTUAL_FRAMES || true
fi

export USB_CAM_VIRTUAL_DEVICE=${USB_CAM_VIRTUAL_DEVICE:-/dev/null}
width=${USB_CAM_VIRTUAL_WIDTH:-640}
height=${USB_CAM_VIRTUAL_HEIGHT:-480}

if [ "${USB_CAM_VIRTUAL_WITHOUT_UNDISTORT:-0}" = "1" ]; then
  undistort=false
else
  undistort=true
fi
if [ "${USB_CAM_VIRTUAL_UNDISTORT_GPU:-0}" = "1" ]; then
  gpu=true
else
  gpu=false
fi

executable=$prefix/lib/usb_cam/usb_cam_node_exe
if [ ! -x "$executable" ]; then
  echo "找不到节点可执行文件: $executable" >&2
  exit 1
fi

export LD_PRELOAD="$shim${LD_PRELOAD:+:$LD_PRELOAD}"
exec "$executable" --ros-args \
  -r __node:=rgb_camera_back \
  -p video_device:="$USB_CAM_VIRTUAL_DEVICE" \
  -p io_method:=mmap \
  -p pixel_format:=mjpeg2rgb \
  -p av_device_format:=YUV422P \
  -p image_width:="$width" \
  -p image_height:="$height" \
  -p framerate:=10.0 \
  -p camera_name:=rgb_camera_back \
  -p camera_info_url:=package://usb_cam/config/camera_info_front.yaml \
  -p frame_id:=rgb_camera_back \
  -p undistort_image:="$undistort" \
  -p undistort_image_gpu:="$gpu" \
  -p pub_compressed:=false \
  -r image_raw:=/rgb_camera_back/image_raw \
  -r camera_info:=/rgb_camera_back/camera_info \
  "$@"
