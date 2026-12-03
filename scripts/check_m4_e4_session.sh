#!/usr/bin/env bash
# Use the prebuilt Humble compatibility image from check_humble_container.sh.
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$root"
out="${1:-results/milestone4_stop_sign/$(date +e4_session_humble_%Y%m%d_%H%M%S)}"
mkdir -p "$(dirname "$out")"
mkdir "$out"
out="$(cd "$out" && pwd)"
docker run --rm --network none -e ROS_DOMAIN_ID=96 -e ROS_LOCALHOST_ONLY=1 \
  -e SLY_STOP_WEIGHTS=/source/results/milestone4_stop_sign/models/yolo11n.pt \
  -e SLY_ROAD_USER_WEIGHTS="${SLY_HUMBLE_ROAD_WEIGHTS:-/source/results/milestone4_stop_sign/models/person_cone_best.pt}" \
  -e RESULT_UID="$(id -u)" -e RESULT_GID="$(id -g)" \
  -v "$root:/source:ro" -v "$out:/out" sly-humble-compat:local bash -lc '
    set -eo pipefail
    trap '\''chown -R "$RESULT_UID:$RESULT_GID" /out'\'' EXIT
    source /opt/ros/humble/setup.bash
    mkdir -p /driver /test
    cd /driver
    colcon build --base-paths /source/gem_ws/src/hardware_drivers/as_drivers/pacmod2_msgs >/out/build_driver.log 2>&1
    source install/local_setup.bash
    cd /test
    cp -r /source/src /source/scripts /source/models .
    colcon build --base-paths src --symlink-install >/out/build_project.log 2>&1
    source install/local_setup.bash
    export PYTHONPATH="$PWD/src/sly_lane_following:$PYTHONPATH"
    export SLY_DRIVER_WS=/driver SLY_TEST_FIELD_CLI=1
    for fault in terminal_separate_recovery terminal_separate_record terminal_separate_outage terminal_separate_lane_outage terminal_separate_status_gap terminal_separate_path_gap terminal_separate_stop_gap terminal_separate_aux_gap terminal_separate_unknown terminal_separate_obstacle terminal_separate_compete terminal_ctrl_c terminal_kill terminal_stall observe key_release key_kill deadman override feedback; do
      python3 src/sly_lane_following/test/ros_m4_e4_session.py run "/out/$fault" "$fault"
    done
    for fault in terminal_separate_recovery terminal_separate_reauthorize terminal_separate_pair_gap terminal_separate_range_loss terminal_separate_unknown terminal_separate_outage deadman override; do
      python3 src/sly_lane_following/test/ros_m4_e4_session.py run "/out/range_$fault" "$fault" stop-range
    done
  '
