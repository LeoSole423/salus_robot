#!/usr/bin/env python3
"""Observe a simulated route after a physical box enters the LiDAR field."""

import argparse
from collections import Counter
import json
import os
from pathlib import Path
import subprocess
import time

from nav2_msgs.msg import Costmap
import rclpy

from smoke_navigation_core_sim import (
    NavigationSmoke, get_state, rviz_goal_from_current_pose, wait_for,
)
from smoke_runtime import SmokeRuntime


def run(node, offset):
    stamps = []
    node.create_subscription(
        Costmap, "/global_costmap/costmap_raw",
        lambda msg: stamps.append(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9), 10,
    )
    wait_for(node, lambda: node.startup.active and node.odom and node.raw_odom,
             45, "simulated navigation startup incomplete")
    wait_for(node, lambda: node.rviz_goal.get_subscription_count() > 0,
             5, "no goal subscriber")
    origin = node.raw_odom[-1].pose.pose.position
    node.rviz_goal.publish(rviz_goal_from_current_pose(node, forward_m=23.0))
    wait_for(node, lambda: node.plans and any(c.twist.linear.x > .2 for c in node.final),
             15, "no initial plan or autonomous advance")
    sdf = ('<sdf version="1.6"><model name="truck_proxy"><static>true</static>'
           '<link name="body"><collision name="collision"><geometry><box>'
           '<size>4 2.5 2</size></box></geometry></collision><visual name="visual">'
           '<geometry><box><size>4 2.5 2</size></box></geometry></visual></link>'
           '</model></sdf>')
    x, y = origin.x + 10.5, origin.y + offset
    before = len(node.path_health)
    result = subprocess.run(
        ["ign", "service", "-s", "/world/salus_empty/create", "--reqtype",
         "ignition.msgs.EntityFactory", "--reptype", "ignition.msgs.Boolean",
         "--timeout", "5000", "--req",
         f"sdf: {json.dumps(sdf)} pose: {{position: {{x: {x} y: {y} z: 1}} "
         "orientation: {w: 1}}"], capture_output=True, text=True, timeout=8, check=True)
    if "data: true" not in result.stdout:
        raise RuntimeError(f"Gazebo refused truck spawn: {result.stdout} {result.stderr}")
    end = time.monotonic() + 32
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=.1)
    state = get_state(node)
    return {
        "truck_center_world_m": [x, y],
        "plans": len(node.plans),
        "health_reasons_after_spawn": dict(Counter(m.reason for m in node.path_health[before:])),
        "costmap_stamp_intervals_s": [round(b-a, 6) for a, b in zip(stamps, stamps[1:])],
        "last_odom_world_m": [node.raw_odom[-1].pose.pose.position.x,
                              node.raw_odom[-1].pose.pose.position.y],
        "goal_active": state.goal_active,
        "goal_result": state.nav_result_status,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--offset", type=float, default=-.85)
    args = parser.parse_args()
    rclpy.init()
    node = NavigationSmoke()
    directory = Path(os.environ.get("SMOKE_ARTIFACT_DIR", "."))
    node.runtime = SmokeRuntime(node, "truck-probe", directory / "truck_runtime.json")
    try:
        result = run(node, args.offset)
        output = directory / "truck_probe.json"
        output.write_text(json.dumps(result, indent=2) + "\n")
        print(json.dumps(result, indent=2))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
