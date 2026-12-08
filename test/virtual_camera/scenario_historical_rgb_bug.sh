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
# Scenario 2: prove that the channel test detects the historical undistort
# R/B-swap bug (commit 7be554d "修正颜色通道").
#
# It temporarily reverts that fix in src/usb_cam_node.cpp, rebuilds, runs the
# channel test and REQUIRES it to fail; then restores the file, rebuilds and
# REQUIRES the test to pass again.  The working tree is restored on exit (trap).
#
# Preconditions: src/usb_cam_node.cpp must be clean (the script edits it).
#
#   ./scenario_historical_rgb_bug.sh

set -euo pipefail

script_dir=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
repo=$(git -C "$script_dir" rev-parse --show-toplevel)
# The git repository lives at <workspace>/src/usb_cam, so the colcon workspace
# root is *above* the repository root; building from $repo would install into
# the package directory and the test would keep using the old overlay.
workspace=$(dirname "$repo")
while [ "$workspace" != "/" ] && [ ! -d "$workspace/src" ]; do
  workspace=$(dirname "$workspace")
done
if [ ! -d "$workspace/src" ] || [ "$workspace" = "$repo" ]; then
  echo "cannot locate the colcon workspace root above $repo" >&2
  exit 1
fi
source_file=src/usb_cam_node.cpp
patch_file=$script_dir/patches/reintroduce_color_channel_bug.patch
fix_commit=7be554d

# shellcheck source=env.sh
source "$script_dir/env.sh"

build() {
  echo "[build] $workspace"
  if ! ( cd "$workspace" && colcon build --merge-install \
      --cmake-args -DCMAKE_PREFIX_PATH="/opt/opencv_lib;/opt/pcl_lib;/opt/depends/install" \
      --packages-select usb_cam >/dev/null ); then
    echo "[build] FAILED" >&2
    return 1
  fi
  echo "[build] done, usb_cam prefix: $(ros2 pkg prefix usb_cam)"
}

restore() {
  git -C "$repo" checkout -- "$source_file"
  if build; then
    echo "[restore] src/usb_cam_node.cpp restored and rebuilt"
  else
    echo "[restore] WARNING: rebuild failed; run colcon build manually" >&2
  fi
}

if ! git -C "$repo" diff --quiet -- "$source_file"; then
  echo "src/usb_cam_node.cpp has local changes; refusing to edit it" >&2
  echo "(commit or stash them first; this scenario restores the file with git checkout)" >&2
  exit 2
fi

trap restore EXIT

echo "== 1/3 apply the historical hunk (reverse of $fix_commit 修正颜色通道)"
git -C "$repo" apply "$patch_file"
build

echo "== 2/3 run the channel test on the historical code (it must fail)"
set +e
buggy_output=$("$script_dir/channel_test.py" --undistort on --frames 5 2>&1)
buggy_rc=$?
set -e
printf '%s\n' "$buggy_output"

if [ "$buggy_rc" -eq 0 ]; then
  echo "RESULT: FAIL - the test passed on the historical code, bug NOT reproduced" >&2
  exit 1
fi
echo "[expected] channel test failed with exit code $buggy_rc: bug reproduced"

echo "== 3/3 restore the fixed code and run the channel test again (it must pass)"
restore
set +e
fixed_output=$("$script_dir/channel_test.py" --undistort on --frames 5 2>&1)
fixed_rc=$?
set -e
printf '%s\n' "$fixed_output"

if [ "$fixed_rc" -ne 0 ]; then
  echo "RESULT: FAIL - the fixed code does not pass the channel test" >&2
  exit 1
fi

trap - EXIT
echo "RESULT: PASS - historical R/B swap reproduced and the fixed code passes"
