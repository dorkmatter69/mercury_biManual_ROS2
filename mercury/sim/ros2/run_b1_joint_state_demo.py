#!/usr/bin/env python3
import argparse
import json
import math
import time
from pathlib import Path


JOINTS = [
    "body",
    "head",
    "eye",
    "joint1_L",
    "joint2_L",
    "joint3_L",
    "joint4_L",
    "joint5_L",
    "joint6_L",
    "joint7_L",
    "joint1_R",
    "joint2_R",
    "joint3_R",
    "joint4_R",
    "joint5_R",
    "joint6_R",
    "joint7_R",
]


def load_trajectory(path: str | Path) -> dict:
    with Path(path).open() as handle:
        document = json.load(handle)
    return extract_trajectory(document)


def extract_trajectory(document: dict) -> dict:
    if _looks_like_trajectory(document):
        return document
    if _looks_like_trajectory(document.get("trajectory")):
        return document["trajectory"]
    if _looks_like_trajectory(document.get("selected_trajectory")):
        return document["selected_trajectory"]
    plan_step = document.get("steps", {}).get("plan_dual_joint", {})
    if _looks_like_trajectory(plan_step.get("trajectory")):
        return plan_step["trajectory"]
    raise ValueError("JSON document does not contain a Mercury planned trajectory")


def trajectory_position_at(trajectory: dict, t: float) -> list[float]:
    waypoints = trajectory.get("waypoints") or []
    if not waypoints:
        raise ValueError("trajectory has no waypoints")
    if t <= waypoints[0]["t"]:
        return waypoint_positions(trajectory, waypoints[0])
    for previous, current in zip(waypoints, waypoints[1:]):
        if t <= current["t"]:
            dt = current["t"] - previous["t"]
            alpha = 0.0 if dt <= 0.0 else (t - previous["t"]) / dt
            start = waypoint_positions(trajectory, previous)
            goal = waypoint_positions(trajectory, current)
            return [a + (b - a) * alpha for a, b in zip(start, goal)]
    return waypoint_positions(trajectory, waypoints[-1])


def waypoint_positions(trajectory: dict, waypoint: dict) -> list[float]:
    if trajectory.get("unit") != "degrees":
        raise ValueError("only degree-based Mercury trajectories are supported")

    body = [0.0, 0.0, 0.0]
    if trajectory.get("arm") == "dual":
        left = waypoint["left_angles_deg"]
        right = waypoint["right_angles_deg"]
    elif trajectory.get("arm") == "left":
        left = waypoint["angles_deg"]
        right = [0.0] * 7
    elif trajectory.get("arm") == "right":
        left = [0.0] * 7
        right = waypoint["angles_deg"]
    else:
        raise ValueError(f"unsupported trajectory arm: {trajectory.get('arm')}")
    if len(left) != 7 or len(right) != 7:
        raise ValueError("Mercury B1 visual replay expects 7 joints per arm")
    return [math.radians(value) for value in body + left + right]


def demo_positions(elapsed: float, duration_s: float) -> list[float]:
    phase = elapsed * 2.0 * math.pi / duration_s
    return [
        math.radians(4.0) * math.sin(phase),
        math.radians(8.0) * math.sin(phase),
        math.radians(-8.0),
        math.radians(-20.0) * math.sin(phase),
        math.radians(25.0 + 8.0 * math.sin(phase)),
        math.radians(-10.0) * math.sin(phase),
        math.radians(-30.0),
        math.radians(10.0) * math.sin(phase),
        math.radians(45.0),
        math.radians(8.0) * math.sin(phase),
        math.radians(20.0) * math.sin(phase),
        math.radians(25.0 + 8.0 * math.sin(phase)),
        math.radians(10.0) * math.sin(phase),
        math.radians(-30.0),
        math.radians(-10.0) * math.sin(phase),
        math.radians(45.0),
        math.radians(-8.0) * math.sin(phase),
    ]


def _looks_like_trajectory(value) -> bool:
    return isinstance(value, dict) and "trajectory_id" in value and "waypoints" in value


def main():
    parser = argparse.ArgumentParser(description="Publish Mercury B1 /joint_states from a demo motion or planner trajectory JSON.")
    parser.add_argument("--trajectory-json", help="Path to a PlannedTrajectory, TrajectoryPlan artifact, or verification_report.json.")
    parser.add_argument("--rate-hz", type=float, default=30.0)
    parser.add_argument("--loop", action="store_true")
    parser.add_argument("--topic", default="/joint_states")
    args = parser.parse_args()

    trajectory = load_trajectory(args.trajectory_json) if args.trajectory_json else None
    duration_s = float(trajectory["duration_s"]) if trajectory else 12.0
    rate_hz = args.rate_hz

    import rclpy
    from sensor_msgs.msg import JointState

    rclpy.init()
    node = rclpy.create_node("mercury_b1_joint_state_replay")
    pub = node.create_publisher(JointState, args.topic, 10)
    started = time.monotonic()

    try:
        while rclpy.ok():
            elapsed = time.monotonic() - started
            if args.loop:
                replay_t = elapsed % duration_s
            else:
                replay_t = min(elapsed, duration_s)
            msg = JointState()
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.name = JOINTS
            msg.position = trajectory_position_at(trajectory, replay_t) if trajectory else demo_positions(elapsed, duration_s)
            pub.publish(msg)
            rclpy.spin_once(node, timeout_sec=0.0)
            if not args.loop and elapsed >= duration_s:
                break
            time.sleep(1.0 / rate_hz)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
