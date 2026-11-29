#!/usr/bin/env python3
"""Observe a simulated route after a physical box enters the LiDAR field."""

import argparse
from collections import Counter
import json
import os
from pathlib import Path
import subprocess
import time

from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Twist
from nav2_msgs.msg import Costmap
from salus_interfaces.msg import ControllerPathEvent, NavEvent
import rclpy

from smoke_navigation_core_sim import (
    NavigationSmoke, get_state, rviz_goal_from_current_pose, wait_for,
)
from smoke_runtime import SmokeRuntime


def spawn_truck(x, y):
    sdf = ('<sdf version="1.6"><model name="truck_proxy"><static>true</static>'
           '<link name="body"><collision name="collision"><geometry><box>'
           '<size>4 2.5 2</size></box></geometry></collision><visual name="visual">'
           '<geometry><box><size>4 2.5 2</size></box></geometry></visual></link>'
           '</model></sdf>')
    result = subprocess.run(
        ["ign", "service", "-s", "/world/salus_empty/create", "--reqtype",
         "ignition.msgs.EntityFactory", "--reptype", "ignition.msgs.Boolean",
         "--timeout", "5000", "--req",
         f"sdf: {json.dumps(sdf)} pose: {{position: {{x: {x} y: {y} z: 1}} "
         "orientation: {w: 1}}"], capture_output=True, text=True, timeout=8, check=True)
    if "data: true" not in result.stdout:
        raise RuntimeError(f"Gazebo refused truck spawn: {result.stdout} {result.stderr}")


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
    x, y = origin.x + 10.5, origin.y + offset
    before = len(node.path_health)
    spawn_truck(x, y)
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


def verify_collision_hold(node, *, physical_obstacle=False):
    """Exercise the collision hold and retry pulse with a live simulated goal."""
    events = []
    diagnostics = []
    node.create_subscription(DiagnosticArray, "/diagnostics", diagnostics.append, 10)
    node.create_subscription(NavEvent, "/nav_command_server/events", events.append, 10)
    controller_events = []
    topic = "/controller_server/path_events"
    node.create_subscription(ControllerPathEvent, topic, controller_events.append, 10)
    alert = node.create_publisher(ControllerPathEvent, topic, 10)
    retry = node.create_publisher(Twist, "/cmd_vel_safe", 10)
    wait_for(node, lambda: node.startup.active and node.odom and node.raw_odom,
             45, "simulated navigation startup incomplete")
    wait_for(node, lambda: node.rviz_goal.get_subscription_count() > 0
             and alert.get_subscription_count() > 0 and retry.get_subscription_count() > 0,
             5, "missing simulated command connections")
    node.rviz_goal.publish(rviz_goal_from_current_pose(node, forward_m=23.0))
    wait_for(node, lambda: any(c.twist.linear.x > .2 for c in node.final),
             15, "no initial autonomous advance")
    wait_for(node, lambda: any(e.kind == ControllerPathEvent.PLAN_RECEIVED for e in controller_events),
             5, "controller did not report accepting a plan")
    plan = next(e for e in controller_events if e.kind == ControllerPathEvent.PLAN_RECEIVED)
    if physical_obstacle:
        position = node.raw_odom[-1].pose.pose.position
        spawn_truck(position.x + 3.2, position.y)
        wait_for(node, lambda: any(
            e.kind == ControllerPathEvent.COLLISION_PREDICTED for e in controller_events),
            10, "physical obstacle did not produce an RPP prediction")
    else:
        alert.publish(ControllerPathEvent(
            stamp=node.get_clock().now().to_msg(), path_header=plan.path_header,
            pose_count=plan.pose_count,
            plan_sequence=plan.plan_sequence, kind=ControllerPathEvent.COLLISION_PREDICTED))
    wait_for(node, lambda: any(e.code == "PREDICTED_COLLISION_LATCHED" for e in events),
             5, "no collision latch event")
    evidence = next(
        (e for e in controller_events if e.kind == ControllerPathEvent.COLLISION_PREDICTED), plan)
    restart_evidence = [
        {value.key: value.value for value in status.values}
        for sample in diagnostics for status in sample.status
        if status.name == "path_health/evaluation"
        and any(value.key == "restart_local_arc_clear" for value in status.values)
    ]
    if not restart_evidence:
        raise RuntimeError("no restart-arc diagnostic for the planned route")
    first = len(node.final)
    pulse = Twist()
    pulse.linear.x = 1.2
    for _ in range(12):
        retry.publish(pulse)
        until = time.monotonic() + .05
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=.01)
    samples = node.final[first:]
    if not samples or any(c.twist.linear.x != 0. or c.brake_pct != 100 for c in samples):
        raise RuntimeError("retry pulse escaped the collision hold")
    restart_speed = None
    if not physical_obstacle:
        wait_for(node, lambda: any(e.code == "COLLISION_HOLD_RELEASED" for e in events)
                 and any(c.twist.linear.x > 0 for c in node.final[first:]),
                 16, "clear-world restart could not be validated")
        restart_speed = next(c.twist.linear.x for c in node.final[first:] if c.twist.linear.x > 0)
        if restart_speed != 1.2:
            raise RuntimeError(f"first restart command was {restart_speed} m/s")

    return {"commands_after_latch": len(samples), "positive_commands": 0, "brake_pct": 100,
            "physical_obstacle": physical_obstacle,
            "restart_evidence": restart_evidence[-1],
            "first_restart_command_mps": restart_speed,
            "controller_plan_sequence": evidence.plan_sequence,
            "controller_plan_poses": evidence.pose_count}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--offset", type=float, default=-.85)
    parser.add_argument("--verify-collision-hold", action="store_true")
    parser.add_argument("--physical-obstacle", action="store_true")
    args = parser.parse_args()
    rclpy.init()
    node = NavigationSmoke()
    directory = Path(os.environ.get("SMOKE_ARTIFACT_DIR", "."))
    node.runtime = SmokeRuntime(node, "truck-probe", directory / "truck_runtime.json")
    try:
        result = (verify_collision_hold(node, physical_obstacle=args.physical_obstacle)
                  if args.verify_collision_hold else run(node, args.offset))
        output = directory / "truck_probe.json"
        output.write_text(json.dumps(result, indent=2) + "\n")
        print(json.dumps(result, indent=2))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
