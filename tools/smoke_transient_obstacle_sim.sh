#!/usr/bin/env bash
set -euo pipefail
repo_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "${repo_dir}"
docker compose run --rm \
  -e FASTDDS_BUILTIN_TRANSPORTS="${FASTDDS_BUILTIN_TRANSPORTS:-DEFAULT}" \
  -e SMOKE_OBSTACLE_MODE="${SMOKE_OBSTACLE_MODE:-transient}" \
  -e ROS_DOMAIN_ID="${SMOKE_ROS_DOMAIN_ID:-133}" \
  -e GZ_PARTITION="${SMOKE_GZ_PARTITION:-salus-transient-obstacle-$$}" \
  -e SMOKE_RUN_TOKEN="${SMOKE_RUN_TOKEN:-direct}" \
  -e SMOKE_RUNTIME_DIR="${SMOKE_RUNTIME_DIR:-/tmp/salus-smoke-runtime/transient-obstacle}" \
  ros2 bash -lc '
  set -eo pipefail
  source /opt/ros/humble/setup.bash
  source /ros2_ws/install/setup.bash
  set -u
  source /ros2_ws/tools/smoke_harness.sh
  smoke_init transient-obstacle
  trap smoke_cleanup EXIT
  params="$(ros2 pkg prefix salus_navigation)/share/salus_navigation/config/nav2_core_sim.yaml"
  fixture="$(mktemp)"
  trap "rm -f \"$fixture\"; smoke_cleanup" EXIT
  cp "$params" "$fixture"
  printf "\npath_health:\n  ros__parameters:\n    costmap_topic: /smoke_transient_obstacle/costmap\n" >> "$fixture"
  free_world="$(ros2 pkg prefix salus_simulation)/share/salus_simulation/worlds/free.world"
  smoke_start_launch transient_obstacle "ros2 launch salus_bringup integration_sim.launch.py launch_routes:=true route_execution_mode:=single_checkpoint world:=$free_world nav2_params_file:=$fixture"
  smoke_run transient_obstacle_probe "python3 /ros2_ws/tools/smoke_transient_obstacle_sim.py"
'
