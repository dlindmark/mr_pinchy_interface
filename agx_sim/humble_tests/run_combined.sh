#!/usr/bin/env bash
set -eo pipefail

source /opt/ros/humble/setup.bash
source /ws/install/setup.bash
export PYTHONDONTWRITEBYTECODE=1
launch_log=$(mktemp /tmp/pinchy-agx-bringup.XXXXXX)
env --default-signal=INT ros2 launch mr_pinchy_interface bluerov2_agx_bringup.launch.py waypoint:=true rviz:=true >"$launch_log" 2>&1 &
launch_pid=$!

finish() {
    kill -INT "$launch_pid" 2>/dev/null || true
    wait "$launch_pid" || true
    cat "$launch_log"
    rm -f "$launch_log"
}
trap finish EXIT

test_dir=$(dirname -- "$0")
timeout 120s python3 -m pytest -q -s "$test_dir/test_checkpoint5.py" \
    "$test_dir/test_checkpoint2.py::test_adapter_pairs_stamps_and_preserves_covariance"
