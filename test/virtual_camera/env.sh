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
# Shared environment setup for the virtual camera tools.  Source it:
#   source env.sh
# It is deliberately side-effect free apart from exporting the environment.

_vcam_dir=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)

# Non-interactive shells do not read ~/.bashrc: source ROS if ros2 is missing.
if ! command -v ros2 >/dev/null 2>&1; then
  for _vcam_candidate in /opt/ros2_humble/install/setup.bash /opt/ros/humble/setup.bash \
      /opt/ros/*/setup.bash; do
    if [ -f "$_vcam_candidate" ]; then
      # ROS setup scripts dereference unset variables; relax `set -u` while
      # sourcing them.
      set +u
      # shellcheck disable=SC1090
      source "$_vcam_candidate"
      set -u
      break
    fi
  done
fi

# GPU images keep some runtime libraries outside the ROS prefix (this image:
# /opt/depends, /opt/opencv_lib, /opt/pcl_lib).  rclpy itself needs libspdlog
# from /opt/depends/install/lib, so add the directories that exist.
for _vcam_lib_dir in ${USB_CAM_VIRTUAL_EXTRA_LIB_DIRS:-/opt/depends/install/lib /opt/opencv_lib/lib /opt/pcl_lib/lib}; do
  if [ -d "$_vcam_lib_dir" ]; then
    case ":${LD_LIBRARY_PATH:-}:" in
      *":$_vcam_lib_dir:"*) ;;
      *) export LD_LIBRARY_PATH="$_vcam_lib_dir${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" ;;
    esac
  fi
done

# Source the workspace overlay (walk up until install/setup.bash appears).
if ! ros2 pkg prefix usb_cam >/dev/null 2>&1; then
  _vcam_probe=$_vcam_dir
  for _ in 1 2 3 4 5 6; do
    _vcam_probe=$(dirname "$_vcam_probe")
    if [ -f "$_vcam_probe/install/setup.bash" ]; then
      set +u
      # shellcheck disable=SC1091
      source "$_vcam_probe/install/setup.bash"
      set -u
      break
    fi
  done
fi

unset _vcam_candidate _vcam_lib_dir _vcam_probe
