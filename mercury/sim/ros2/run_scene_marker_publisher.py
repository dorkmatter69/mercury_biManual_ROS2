#!/usr/bin/env python3
import argparse
import json
import math
import time
from pathlib import Path


ROLE_COLORS = {
    "support": (0.45, 0.47, 0.50, 0.65),
    "target": (0.95, 0.70, 0.18, 0.9),
    "obstacle": (0.90, 0.10, 0.10, 0.85),
    "forbidden_zone": (0.55, 0.20, 0.80, 0.75),
    "selected_path": (0.10, 0.90, 0.25, 1.0),
    "straight_path": (1.0, 0.55, 0.10, 1.0),
}

SCENE_OBJECT_FALLBACKS = {
    "table": {"pose": [0.35, 0.0, 0.18], "size": [1.10, 0.84, 0.05]},
    "fixture": {"pose": [0.43, 0.0, 0.225], "size": [0.20, 0.24, 0.04]},
    "target_object": {"pose": [0.36, 0.02, 0.245], "size": [0.07, 0.07, 0.07]},
    "obstacle_box": {"pose": [0.30, 0.105, 0.30], "size": [0.11, 0.11, 0.11]},
    "fixture_guard": {"pose": [0.42, -0.10, 0.28], "size": [0.09, 0.16, 0.12]},
}


def load_scene_plan(path: str | Path) -> dict:
    with Path(path).open(encoding="utf-8") as handle:
        document = json.load(handle)
    if document.get("artifact_type") not in {"ScenePlannerReport", "PosePlannerReport"}:
        raise ValueError("scene marker publisher expects a ScenePlannerReport or PosePlannerReport JSON document")
    if not document.get("selected_trajectory"):
        raise ValueError("ScenePlannerReport does not contain selected_trajectory")
    return document


def marker_specs(report: dict) -> list[dict]:
    specs = []
    marker_id = 1
    scene = report.get("scene") or {}
    for item in scene.get("objects", []):
        fallback = SCENE_OBJECT_FALLBACKS.get(item.get("id"), {"pose": [0.0, 0.0, 0.0], "size": [0.05, 0.05, 0.05]})
        specs.append(
            {
                "id": marker_id,
                "kind": "box",
                "name": item.get("id", f"object_{marker_id}"),
                "role": item.get("role", "support"),
                "pose": fallback["pose"],
                "size": fallback["size"],
            }
        )
        marker_id += 1

    straight = _candidate_trajectory(report, "straight")
    selected = report.get("selected_trajectory")
    if straight:
        specs.append(
            {
                "id": marker_id,
                "kind": "line",
                "name": "straight_path",
                "role": "straight_path",
                "points": tcp_trace_from_trajectory(straight),
                "width": 0.012,
            }
        )
        marker_id += 1
    if selected:
        specs.append(
            {
                "id": marker_id,
                "kind": "line",
                "name": f"selected_path_{report.get('selected_candidate')}",
                "role": "selected_path",
                "points": tcp_trace_from_trajectory(selected),
                "width": 0.018,
            }
        )
    return specs


def tcp_trace_from_trajectory(trajectory: dict) -> list[list[float]]:
    points = []
    for waypoint in trajectory.get("waypoints", []):
        if trajectory.get("arm") == "dual":
            left = waypoint.get("left_angles_deg", [0.0] * 7)
            right = waypoint.get("right_angles_deg", [0.0] * 7)
            points.append(_approx_tcp(left, side="left"))
            points.append(_approx_tcp(right, side="right"))
        elif trajectory.get("arm") == "left":
            points.append(_approx_tcp(waypoint.get("angles_deg", [0.0] * 7), side="left"))
        elif trajectory.get("arm") == "right":
            points.append(_approx_tcp(waypoint.get("angles_deg", [0.0] * 7), side="right"))
    return points


def _approx_tcp(angles_deg: list[float], side: str) -> list[float]:
    shoulder_y = 0.105 if side == "left" else -0.105
    yaw = math.radians(float(angles_deg[0] if angles_deg else 0.0))
    lift = math.radians(float(angles_deg[1] if len(angles_deg) > 1 else 0.0))
    elbow = math.radians(float(angles_deg[3] if len(angles_deg) > 3 else 0.0))
    reach = 0.42 + 0.06 * math.cos(elbow)
    x = 0.02 + reach * math.cos(yaw) * math.cos(lift * 0.35)
    y = shoulder_y + reach * math.sin(yaw) * 0.45
    z = 0.42 + 0.16 * math.sin(lift) + 0.04 * math.cos(elbow)
    return [x, y, z]


def _candidate_trajectory(report: dict, candidate: str) -> dict | None:
    for item in report.get("candidate_results", []):
        if item.get("candidate") == candidate:
            return item.get("trajectory")
    return None


def main() -> None:
    parser = argparse.ArgumentParser(description="Publish RViz markers for a Mercury scene planning report.")
    parser.add_argument("report", help="Path to scene_plan_report.json")
    parser.add_argument("--topic", default="/mercury_scene_markers")
    parser.add_argument("--frame-id", default="base")
    parser.add_argument("--rate-hz", type=float, default=2.0)
    args = parser.parse_args()

    report = load_scene_plan(args.report)
    specs = marker_specs(report)

    import rclpy
    from geometry_msgs.msg import Point
    from visualization_msgs.msg import Marker, MarkerArray

    def to_marker(spec: dict):
        marker = Marker()
        marker.header.frame_id = args.frame_id
        marker.ns = "mercury_scene"
        marker.id = int(spec["id"])
        marker.action = Marker.ADD
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = ROLE_COLORS.get(spec["role"], (0.8, 0.8, 0.8, 0.8))
        marker.pose.orientation.w = 1.0
        if spec["kind"] == "line":
            marker.type = Marker.LINE_STRIP
            marker.scale.x = spec.get("width", 0.012)
            marker.points = [Point(x=float(x), y=float(y), z=float(z)) for x, y, z in spec.get("points", [])]
        else:
            marker.type = Marker.CUBE
            marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = [float(v) for v in spec["pose"]]
            marker.scale.x, marker.scale.y, marker.scale.z = [float(v) for v in spec["size"]]
        return marker

    rclpy.init()
    node = rclpy.create_node("mercury_scene_marker_publisher")
    pub = node.create_publisher(MarkerArray, args.topic, 10)
    try:
        while rclpy.ok():
            now = node.get_clock().now().to_msg()
            msg = MarkerArray()
            msg.markers = [to_marker(spec) for spec in specs]
            for marker in msg.markers:
                marker.header.stamp = now
            pub.publish(msg)
            rclpy.spin_once(node, timeout_sec=0.0)
            time.sleep(1.0 / args.rate_hz)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
