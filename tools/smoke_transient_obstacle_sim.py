#!/usr/bin/env python3
"""Exercise a rejected candidate in Gazebo with real Nav2 and a costmap fixture."""

from array import array
import os
from pathlib import Path
import time

import rclpy
from lifecycle_msgs.srv import GetState
from nav2_msgs.msg import Costmap
from salus_interfaces.msg import PathHealth

from smoke_route_executor_sim import Smoke, call, request_from_pose, route_event
from smoke_runtime import AsyncServicePoller, SmokeRuntime


def main():
    rclpy.init()
    node = Smoke()
    runtime = SmokeRuntime(
        node, "transient-obstacle",
        Path(os.environ.get("SMOKE_ARTIFACT_DIR", ".")) / "transient_obstacle.json",
        global_timeout_s=160.0,
    )
    node.runtime = runtime
    publisher = node.create_publisher(Costmap, "/smoke_transient_obstacle/costmap", 1)
    mode = os.environ.get("SMOKE_OBSTACLE_MODE", "transient")
    if mode not in ("transient", "stale", "persistent"):
        raise ValueError(f"unknown obstacle scenario {mode}")
    obstacle_present = True
    stale_costmap = False
    latest_inputs = None

    def update_inputs(message):
        nonlocal latest_inputs
        latest_inputs = message.reason

    def relay_costmap(message):
        if obstacle_present:
            # Make the actual Nav2 candidate fail the PathHealth margin check
            # without preventing Nav2 from proposing it in the first place.
            message.data = array("B", [130]) * len(message.data)
        if stale_costmap:
            message.header.stamp.sec -= 15
        publisher.publish(message)

    node.create_subscription(Costmap, "/global_costmap/costmap_raw", relay_costmap, 1)
    node.create_subscription(PathHealth, "/path_health/inputs", update_inputs, 1)

    lifecycle = AsyncServicePoller(
        node.bt_state, GetState.Request, interval_s=0.25, response_timeout_s=2.0)

    def poll_lifecycle():
        lifecycle.poll()
        if lifecycle.latest is not None:
            node.bt_state_label = lifecycle.latest.current_state.label
        node.bt_state_requests = lifecycle.sent
        node.bt_state_timeouts = lifecycle.timeouts

    def retry_events():
        return [event for event in node.events if event.code == "ROUTE_BLOCKED_RETRYING"]

    def assert_stopped_until(stamp_ns):
        commands = [command for stamp, command in node.final_stamped if stamp < stamp_ns]
        assert commands
        assert all(abs(command.twist.linear.x) < 1e-6 and abs(command.twist.angular.z) < 1e-6
                   for command in commands), "motion before path validation"

    success = False
    error = None
    try:
        runtime.wait(
            "Nav2 and planning inputs ready",
            lambda: node.startup_ready() and latest_inputs == "inputs_fresh",
            65, stimulate=poll_lifecycle, observe=node.startup_evidence,
        )
        request = request_from_pose(node.odom[-1].pose.pose)
        for field in ("lats", "lons", "yaws_deg", "waypoint_action_jsons"):
            setattr(request, field, list(getattr(request, field))[-1:])
        request.leg_spacing_m = 0.0
        assert call(node, node.set, request).ok
        runtime.wait(
            "Nav2 candidate rejected for insufficient clearance",
            lambda: any(health.reason == "candidate_invalid:clearance_degraded"
                        for health in node.path_health),
            20,
        )
        if mode == "stale":
            stale_costmap = True
            runtime.wait(
                "route waiting on stale costmap",
                lambda: route_event(node, "ROUTE_BLOCKED_WAITING_DATA"),
                25,
            )
            waiting = route_event(node, "ROUTE_BLOCKED_WAITING_DATA")
            details = {item.key: item.value for item in waiting.details}
            assert details["reason"] == "COSTMAP_STALE" and details["attempt"] == "0"
            wait_until = time.monotonic() + 6.0  # Exceed the normal five-second retry delay.
            runtime.wait("stale wait outlasted retry delay", lambda: time.monotonic() >= wait_until, 8)
            assert not retry_events()
            stale_costmap = False
            obstacle_present = False
        elif mode == "transient":
            runtime.wait("first same-waypoint retry", lambda: bool(retry_events()), 35)
            runtime.wait("first retry rejected", lambda: route_event(node, "ROUTE_BLOCKED_RETRY_FAILED"), 20)
            obstacle_present = False

        if mode == "persistent":
            runtime.wait("operator intervention requested",
                         lambda: route_event(node, "ROUTE_BLOCKED_NEEDS_OPERATOR"), 55)
            assert route_event(node, "ROUTE_BLOCKED_CLEARED") is None
            assert route_event(node, "ROUTE_CHECKPOINT_REACHED") is None
            assert_stopped_until(node.get_clock().now().nanoseconds)
            expected_retries = 3
        else:
            runtime.wait("route resumed", lambda: route_event(node, "ROUTE_BLOCKED_CLEARED"), 25)
            runtime.wait("same waypoint reached", lambda: route_event(node, "ROUTE_CHECKPOINT_REACHED", 0), 30)
            validated_at = next(
                health.stamp.sec * 1_000_000_000 + health.stamp.nanosec
                for health in node.path_health
                if health.state == PathHealth.KEEP_PATH and health.checked_samples > 0
            )
            assert_stopped_until(validated_at)
            expected_retries = 1 if mode == "stale" else 2

        dispatches = node.dispatch_evidence()
        assert len(retry_events()) == expected_retries and len(dispatches) == expected_retries + 1
        assert all(item["input_indices"] == [0] for item in dispatches)
        assert all(item["poses_xy"] == dispatches[0]["poses_xy"] for item in dispatches)
        success = True
    except Exception as exc:
        error = exc
        raise
    finally:
        runtime.finish(success, error=error, evidence={
            "scenario": mode,
            "route_events": [
                {"code": event.code, **{item.key: item.value for item in event.details}}
                for event in node.events if event.component == "route_executor"
            ],
            "path_health_reasons": list(dict.fromkeys(health.reason for health in node.path_health)),
        })
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
