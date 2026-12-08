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
# Scenario 1: pure R/G/B frames must reach the published image with the correct
# channel order, both with and without undistortion.
#
#   ./scenario_channel_order.sh
#   ./scenario_channel_order.sh --frames 8 --verbose

set -euo pipefail

script_dir=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
# shellcheck source=env.sh
source "$script_dir/env.sh"

exec "$script_dir/channel_test.py" --undistort both "$@"
