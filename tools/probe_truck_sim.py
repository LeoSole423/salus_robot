#!/usr/bin/env python3
"""Observe a simulated route after a physical box enters the LiDAR field."""

import argparse
from collections import Counter
import json
import math
import os
from pathlib import Path
import subprocess
import time

from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Pose, Twist
from nav2_msgs.msg import Costmap
from salus_interfaces.msg import ControllerPathEvent, NavEvent
from tf2_msgs.msg import TFMessage
import rclpy

from smoke_navigation_core_sim import (
    NavigationSmoke, get_state, rviz_goal_from_current_pose, wait_for,
)
from smoke_runtime import SmokeRuntime


def spawn_truck(x, y, length=4.0, name="truck_proxy"):
    sdf = (f'<sdf version="1.6"><model name="{name}"><static>true</static>'
           '<link name="body"><collision name="collision"><geometry><box>'
           f'<size>{length} 2.5 2</size></box></geometry></collision><visual name="visual">'
           f'<geometry><box><size>{length} 2.5 2</size></box></geometry></visual></link>'
           '</model></sdf>')
    result = subprocess.run(
        ["ign", "service", "-s", "/world/salus_empty/create", "--reqtype",
         "ignition.msgs.EntityFactory", "--reptype", "ignition.msgs.Boolean",
         "--timeout", "5000", "--req",
         f"sdf: {json.dumps(sdf)} pose: {{position: {{x: {x} y: {y} z: 1}} "
         "orientation: {w: 1}}"], capture_output=True, text=True, timeout=8, check=True)
    if "data: true" not in result.stdout:
        raise RuntimeError(f"Gazebo refused truck spawn: {result.stdout} {result.stderr}")


def footprint_bounds(pose):
    q = pose.orientation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    pose = pose.position
    c, s = math.cos(yaw), math.sin(yaw)
    corners = [(pose.x + c * x - s * y, pose.y + s * x + c * y)
               for x in (-.17, 1.10) for y in (-.43, .43)]
    xx, yy = zip(*corners)
    return min(xx), max(xx), min(yy), max(yy)


def trailer_metrics(poses, x, y, length):
    rear, front = x - length / 2, x + length / 2
    right, left = y - 1.25, y + 1.25
    minimum_gap = math.inf
    minimum_lateral = math.inf
    passed = False
    for sample in poses:
        xmin, xmax, ymin, ymax = footprint_bounds(sample)
        dx = max(rear - xmax, xmin - front, 0.)
        dy = max(right - ymax, ymin - left, 0.)
        minimum_gap = min(minimum_gap, math.hypot(dx, dy))
        if xmin <= front and xmax >= rear:
            minimum_lateral = min(minimum_lateral, dy)
        passed |= xmin > front
    return {
        "minimum_footprint_gap_lower_bound_m": minimum_gap,
        "minimum_lateral_gap_beside_trailer_m": (
            minimum_lateral if math.isfinite(minimum_lateral) else None),
        "entire_footprint_passed_trailer": passed,
    }


def run(node, offset, *, long_trailer=False, restart_beside=False):
    stamps = []
    events = []
    world_poses = []
    controller_events = []
    if restart_beside:
        topic = "/controller_server/path_events"
        alert = node.create_publisher(ControllerPathEvent, topic, 10)
        node.create_subscription(ControllerPathEvent, topic, controller_events.append, 10)
    if long_trailer:
        def capture_pose(message):
            for item in message.transforms:
                if item.child_frame_id == "salus_ackermann":
                    transform = item.transform
                    point = Pose()
                    point.position.x = transform.translation.x
                    point.position.y = transform.translation.y
                    point.orientation = transform.rotation
                    world_poses.append(point)
                    return
        node.create_subscription(TFMessage, "/truck/world_poses", capture_pose, 10)
    node.create_subscription(NavEvent, "/nav_command_server/events", events.append, 10)
    node.create_subscription(
        Costmap, "/global_costmap/costmap_raw",
        lambda msg: stamps.append(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9), 10,
    )
    wait_for(node, lambda: node.startup.active and node.odom and node.raw_odom,
             45, "simulated navigation startup incomplete")
    wait_for(node, lambda: node.rviz_goal.get_subscription_count() > 0,
             5, "no goal subscriber")
    if long_trailer:
        wait_for(node, lambda: bool(world_poses), 10, "missing Gazebo model world pose")
    origin = world_poses[-1].position if long_trailer else node.raw_odom[-1].pose.pose.position
    goal = rviz_goal_from_current_pose(node, forward_m=30.0 if long_trailer else 23.0)
    if long_trailer:
        # Force a return to the road axis independent of initial yaw estimate.
        map_origin = node.odom[-1].pose.pose.position
        blocked_goal = os.environ.get("TRUCK_BLOCK_GOAL") == "true"
        goal.pose.position.x = map_origin.x + (14.5 if blocked_goal else 30.)
        goal.pose.position.y = map_origin.y + (offset if blocked_goal else 0.)
        goal.pose.orientation.z = 0.
        goal.pose.orientation.w = 1.
    node.rviz_goal.publish(goal)
    wait_for(node, lambda: node.plans and any(c.twist.linear.x > .2 for c in node.final),
             15, "no initial plan or autonomous advance")
    center_distance = float(os.environ.get("TRUCK_CENTER_X_M", "14.5")) if long_trailer else 10.5
    x, y = origin.x + center_distance, origin.y + offset
    before = len(node.path_health)
    length = 12.0 if long_trailer else 4.0
    first_odom = len(node.raw_odom)
    first_world_pose = len(world_poses)
    spawn_truck(x, y, length)
    first_restart_command = None
    stopped_world_m = None
    restart_delay_s = None
    if restart_beside:
        wait_for(node, lambda: world_poses[-1].position.x > x - length / 2 + 1.0
                 and bool(controller_events), 35, "never reached the side of the trailer")
        plan = controller_events[-1]
        started = time.monotonic()
        alert.publish(ControllerPathEvent(
            stamp=node.get_clock().now().to_msg(), path_header=plan.path_header,
            pose_count=plan.pose_count, plan_sequence=plan.plan_sequence,
            kind=ControllerPathEvent.COLLISION_PREDICTED))
        wait_for(node, lambda: any(e.code == "PREDICTED_COLLISION_LATCHED" for e in events),
                 4, "no collision latch beside trailer")
        index = len(node.final)
        wait_for(node, lambda: abs(node.local_odom[-1].twist.twist.linear.x) <= .05,
                 5, "rover did not come to rest beside trailer")
        position = world_poses[-1].position
        stopped_world_m = [position.x, position.y]
        if not x - length / 2 < position.x < x + length / 2:
            raise RuntimeError("the rover did not stop alongside the trailer")
        wait_for(node, lambda: any(c.twist.linear.x > 0 for c in node.final[index:])
                 and any(e.code == "COLLISION_HOLD_RELEASED" for e in events),
                 25, "no autonomous restart beside trailer")
        first_restart_command = next(c.twist.linear.x for c in node.final[index:] if c.twist.linear.x > 0)
        restart_delay_s = time.monotonic() - started
        if first_restart_command != 1.2:
            raise RuntimeError(f"invalid first restart command: {first_restart_command} m/s")
    end = time.monotonic() + (40 if restart_beside else 58 if long_trailer else 32)
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=.1)
    state = get_state(node)
    poses = (world_poses[first_world_pose:] if long_trailer else
             [m.pose.pose for m in node.raw_odom[first_odom:]])
    if not poses:
        raise RuntimeError("no trajectory samples after spawning obstacle")
    final = poses[-1].position
    return {
        "truck_center_world_m": [x, y],
        "truck_length_m": length,
        "first_restart_command_mps": first_restart_command,
        "stopped_world_m": stopped_world_m,
        "restart_wall_delay_s": restart_delay_s,
        "orientation_source": os.environ.get("TRUCK_ORIENTATION_SOURCE"),
        "target_map_m": [goal.pose.position.x, goal.pose.position.y],
        "lateral_error_from_road_axis_m": abs(final.y - origin.y),
        "pose_source": "gazebo_world" if long_trailer else "odom_raw",
        **trailer_metrics(poses, x, y, length),
        "collision_hold_events": dict(Counter(
            e.code for e in events if e.code in ("PREDICTED_COLLISION_LATCHED", "COLLISION_HOLD_RELEASED"))),
        "plans": len(node.plans),
        "health_reasons_after_spawn": dict(Counter(m.reason for m in node.path_health[before:])),
        "costmap_stamp_intervals_s": [round(b-a, 6) for a, b in zip(stamps, stamps[1:])],
        "last_position_m": [final.x, final.y],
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
    parser.add_argument("--long-trailer", action="store_true")
    parser.add_argument("--restart-beside", action="store_true")
    args = parser.parse_args()
    rclpy.init()
    node = NavigationSmoke()
    directory = Path(os.environ.get("SMOKE_ARTIFACT_DIR", "."))
    node.runtime = SmokeRuntime(node, "truck-probe", directory / "truck_runtime.json")
    try:
        result = (verify_collision_hold(node, physical_obstacle=args.physical_obstacle)
                  if args.verify_collision_hold else run(node, args.offset, long_trailer=args.long_trailer, restart_beside=args.restart_beside))
        output = directory / "truck_probe.json"
        output.write_text(json.dumps(result, indent=2) + "\n")
        print(json.dumps(result, indent=2))
        if args.restart_beside and (
            result["goal_result"] != 4 or not result["entire_footprint_passed_trailer"]
            or result["minimum_footprint_gap_lower_bound_m"] < .35
        ):
            raise RuntimeError("restarted route did not complete the trailer bypass with margin")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
