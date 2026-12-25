#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
case "${1:-P1}" in
  P1) POSE='61.090909 24.135922 0.08 0 0 1.57079632679';;
  P2) POSE='183.054545 24.135922 0.08 0 0 1.57079632679';;
  *) echo "Usage: bash run_prius.sh [P1|P2] [ROS launch arguments...]" >&2; exit 2;;
esac
if [[ $# -gt 0 ]]; then shift; fi
SHARE="$(ros2 pkg prefix nav_driver)/share/nav_driver"
[[ -f "$SHARE/model/prius/model.sdf" ]] || { echo "nav_driver Prius sensors not installed. Build and source your ROS workspace first." >&2; exit 1; }
export IGN_GAZEBO_RESOURCE_PATH="$ROOT${IGN_GAZEBO_RESOURCE_PATH:+:$IGN_GAZEBO_RESOURCE_PATH}"
exec ros2 launch nav_driver traffic_light.launch.py \
  world:="$ROOT/island_v06.sdf" \
  prius_sensors:="$SHARE/model/prius/model.sdf" \
  prius_pose:="$POSE" prius_cameras:=front traffic_signal:=false \
  centerlines:=false "$@"
