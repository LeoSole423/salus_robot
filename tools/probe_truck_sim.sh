#!/usr/bin/env bash
set -euo pipefail
experiment_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "${SALUS_SIM_WORKSPACE:-${experiment_dir}/..}"
overlay=()
if [[ -n "${SALUS_SIM_OVERLAY:-}" ]]; then
  overlay=(-v "${SALUS_SIM_OVERLAY}:/experiment_overlay:ro")
fi
docker compose run --rm "${overlay[@]}" \
  -v "${experiment_dir}:/experiment:ro" \
  -e ROS_DOMAIN_ID="${SMOKE_ROS_DOMAIN_ID:-119}" \
  -e GZ_PARTITION="salus-truck-$$" -e IGN_PARTITION="salus-truck-$$" -e ROS_LOCALHOST_ONLY=1 \
  -v "${experiment_dir}/../src/salus_navigation/launch/navigation_core_sim.launch.py:/ros2_ws/build/salus_navigation/launch/navigation_core_sim.launch.py:ro" \
  -v "${experiment_dir}/../src/salus_bringup/launch/integration_sim.launch.py:/ros2_ws/src/salus_bringup/launch/integration_sim.launch.py:ro" \
  -v "${experiment_dir}/../src/salus_navigation/launch/safety_arbitration_sim.launch.py:/ros2_ws/build/salus_navigation/launch/safety_arbitration_sim.launch.py:ro" \
  -v "${experiment_dir}/../src/salus_navigation:/experiment_navigation:ro" \
  -e TRUCK_PHYSICAL_COLLISION="${TRUCK_PHYSICAL_COLLISION:-false}" \
  -e EXPERIMENTAL_COLLISION_HOLD="${EXPERIMENTAL_COLLISION_HOLD:-false}" \
  -e TRUCK_CONFIRMATION_S="${TRUCK_CONFIRMATION_S:-1.0}" \
  -e TRUCK_OFFSET_M="${TRUCK_OFFSET_M:--0.85}" \
  ros2 bash -lc '
set -eo pipefail
source /opt/ros/humble/setup.bash
source /ros2_ws/install/setup.bash
if [[ -f /experiment_overlay/local_setup.bash ]]; then
  source /experiment_overlay/local_setup.bash
fi
source /ros2_ws/tools/smoke_harness.sh
if [[ "$EXPERIMENTAL_COLLISION_HOLD" == true ]]; then
  if [[ "$TRUCK_PHYSICAL_COLLISION" == true ]]; then
    smoke_init truck-hold-obstacle
  else
    smoke_init truck-hold-restart
  fi
else
  smoke_init truck-baseline
fi
params_file="$(mktemp --suffix=.yaml)"
trap '"'"'smoke_cleanup; rm -f "$params_file"'"'"' EXIT
cp /experiment_navigation/config/nav2_core_sim.yaml "$params_file"
printf "\npath_health:\n  ros__parameters:\n    far_persistence_s: %s\n" "$TRUCK_CONFIRMATION_S" >> "$params_file"
smoke_note "truck_confirmation_s=$TRUCK_CONFIRMATION_S"
export PYTHONPATH="/experiment_navigation:${PYTHONPATH}"
smoke_start_launch truck "ros2 launch salus_bringup integration_sim.launch.py world:=/ros2_ws/src/salus_simulation/worlds/free.world nav2_params_file:=$params_file experimental_collision_hold:=$EXPERIMENTAL_COLLISION_HOLD"
if [[ "$EXPERIMENTAL_COLLISION_HOLD" == true ]]; then
  hold_args=--verify-collision-hold
  if [[ "$TRUCK_PHYSICAL_COLLISION" == true ]]; then
    hold_args+=" --physical-obstacle"
  fi
  smoke_run truck_probe "python3 /experiment/probe_truck_sim.py $hold_args"
else
  smoke_run truck_probe "python3 /experiment/probe_truck_sim.py --offset=${TRUCK_OFFSET_M}"
fi
'
