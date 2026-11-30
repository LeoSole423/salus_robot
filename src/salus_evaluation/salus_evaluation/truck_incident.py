"""Reduced closed-loop experiment for the November 29 truck incident."""

import argparse
from dataclasses import asdict, dataclass, replace
import itertools
import json
import math
from pathlib import Path
import random


DT = 0.05
TARGET_SPEED = 1.6
MIN_START_SPEED = 1.2
TRUCK_X = 14.0
GOAL_X = 30.0
WHEELBASE = 0.9
PADDING = 0.35
REACTION = 0.25
RETRIES = 3
SEEDS = (29, 33, 47)


@dataclass(frozen=True)
class Profile:
    latch: bool = False
    margin: bool = False


PROFILES = {"base": Profile(), "stop": Profile(latch=True),
            "margin": Profile(margin=True), "combined": Profile(True, True)}
SCENES = ("truck", "bypass", "blocked", "clear")


def stopping_distance(speed, decel):
    return speed * REACTION + speed ** 2 / (2 * decel)


def admissible_speed(gap, decel):
    return max(0., math.sqrt((decel * REACTION) ** 2 + 2 * decel * max(0., gap - PADDING))
               - decel * REACTION)


@dataclass
class Vehicle:
    x: float = 0.
    y: float = 0.
    yaw: float = 0.
    speed: float = 0.

    def step(self, command, steer, brake, decel):
        acceleration = decel if brake else (1.2 if command > self.speed else .31)
        self.speed += max(-acceleration * DT, min(acceleration * DT, command - self.speed))
        self.x += self.speed * math.cos(self.yaw) * DT
        self.y += self.speed * math.sin(self.yaw) * DT
        self.yaw += self.speed * math.tan(steer) / WHEELBASE * DT

    def clearance(self, obstacle_x, obstacle_half_width, center_y=0.):
        # Axis-aligned envelope of the configured footprint in the vehicle pose.
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        corners = [(self.x + c*x - s*y, self.y + s*x + c*y)
                   for x, y in itertools.product((-.17, 1.1), (-.43, .43))]
        xx, yy = zip(*corners)
        dx = max(obstacle_x - max(xx), min(xx) - (obstacle_x + 4), 0.)
        dy = max(center_y - obstacle_half_width - max(yy),
                 min(yy) - (center_y + obstacle_half_width), 0.)
        return math.hypot(dx, dy)


def bypass_command(vehicle, truck, bypass_speed):
    heading = math.atan2(2.5 - vehicle.y, 2.0)
    return (bypass_speed if vehicle.x <= truck + 5. else TARGET_SPEED,
            max(-.22, min(.22, heading - vehicle.yaw)))


def emergency_stop_is_clear(vehicle, steer, truck, half_width, center_y, decel):
    """Check a reaction delay and active stop on the current steering arc."""
    predicted = replace(vehicle)
    for _ in range(math.ceil(REACTION / DT)):
        predicted.step(predicted.speed, steer, False, decel)
        if predicted.clearance(truck, half_width, center_y) < PADDING:
            return False
    while predicted.speed > 0.:
        predicted.step(0., steer, True, decel)
        if predicted.clearance(truck, half_width, center_y) < PADDING:
            return False
    return True


def bypass_is_clear(vehicle, truck, half_width, center_y, decel, bypass_speed):
    predicted = replace(vehicle)
    for _ in range(400):
        if predicted.clearance(truck, half_width, center_y) < PADDING:
            return False
        if predicted.x > truck + 5:
            return True
        command, steer = bypass_command(predicted, truck, bypass_speed)
        if not emergency_stop_is_clear(predicted, steer, truck, half_width, center_y, decel):
            return False
        predicted.step(command, steer, False, decel)
    return False


def trial(scene, profile, seed, *, stale=False, decel=1.1, min_start_speed=MIN_START_SPEED):
    """Run one isolated model trial. Physics and planner are explicit proxies."""
    bypass_speed = max(.8, min_start_speed)
    rng = random.Random(seed)
    truck = TRUCK_X + rng.uniform(-.15, .15)
    half_width = 20. if scene == "blocked" else 1.25
    center_y = -1.25 if scene == "bypass" else 0.
    vehicle = Vehicle()
    alerted = None
    stopped = None
    validated = None
    clearance = math.inf
    advances = 0
    attempts = 0
    brake_steps = 0
    contact = False
    complete = False
    exhausted = False
    for tick in range(1200):
        now = tick * DT
        gap = math.inf if scene == "clear" else vehicle.clearance(truck, half_width, center_y)
        clearance = min(clearance, gap)
        contact |= gap == 0.
        command, steer = TARGET_SPEED, 0.
        # Approximate the recorded collision warning followed by a recovery pulse.
        if scene != "clear" and alerted is None and gap <= 4.5:
            alerted = now, vehicle.x
        if profile.margin and scene != "clear" and gap <= 7.:
            command = min(command, admissible_speed(gap, decel), .8)
        brake = False
        if alerted and validated is None:
            age = now - alerted[0]
            if profile.latch:
                command = 0.
                brake = age >= REACTION
            elif age >= .2:
                command = 1.2 if .25 <= age <= .35 else 0.
            if command > 0:
                advances += 1
            if vehicle.speed <= .05 and age >= .4:
                if stopped is None:
                    stopped = now, vehicle.x
                since_stop = now - stopped[0]
                attempts = min(RETRIES, max(0, int(since_stop) + 1))
                # The bypass candidate requires fresh inputs and clearance for
                # the initial turn. The truck and blocked scenes stay stopped.
                if scene == "bypass" and not stale and since_stop >= 1. and bypass_is_clear(
                        vehicle, truck, half_width, center_y, decel, bypass_speed):
                    validated = now
                elif since_stop >= RETRIES:
                    exhausted = True
                    break
        if validated is not None:
            command, steer = bypass_command(vehicle, truck, bypass_speed)
        brake_steps += brake
        vehicle.step(command, steer, brake, decel)
        if vehicle.x >= GOAL_X:
            complete = True
            break

    return {
        "scene": scene, "seed": seed, "stale": stale, "profile": asdict(profile),
        "min_start_speed_mps": min_start_speed, "bypass_speed_mps": bypass_speed,
        "contact": contact, "completed": complete, "intervention": exhausted,
        "minimum_clearance_m": None if math.isinf(clearance) else clearance,
        "stop_distance_m": stopped[1] - alerted[1] if stopped else None,
        "stop_time_s": stopped[0] - alerted[0] if stopped else None,
        "pre_validation_advance_commands": advances, "brake_samples": brake_steps,
        "replan_attempts": attempts, "auto_resumed": validated is not None,
        "elapsed_s": now,
    }


def run():
    rows = [
        {"variant": name, **trial(scene, profile, seed)}
        for (name, profile), scene, seed in itertools.product(PROFILES.items(), SCENES, SEEDS)
    ]
    rows.append({"variant": "combined", **trial("bypass", PROFILES["combined"], 29, stale=True)})
    return rows


def sensitivity_trials():
    """Repeat matched cases across plausible model decelerations and stale inputs."""
    return [
        {"variant": name, "deceleration_mps2": decel,
         **trial(scene, profile, seed, stale=stale, decel=decel)}
        for (name, profile), (scene, stale), seed, decel in itertools.product(
            PROFILES.items(),
            [(scene, False) for scene in SCENES] + [("bypass", True)],
            SEEDS,
            (.8, 1.1, 1.5),
        )
    ]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    calibration = {str(v): {str(a): stopping_distance(v, a) for a in (.8, 1.1, 1.5)}
                   for v in (.8, 1.2, 1.6)}
    result = {"time_step_s": DT, "braking_sensitivity_m": calibration, "trials": run(),
              "sensitivity_trials": sensitivity_trials()}
    args.output.write_text(json.dumps(result, indent=2) + "\n")


if __name__ == "__main__":
    main()
