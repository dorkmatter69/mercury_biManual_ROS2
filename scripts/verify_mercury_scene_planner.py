#!/usr/bin/env python3
import argparse
import json
import sys
import time
import uuid
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from mercury.api.planning.router import plan_scene_aware  # noqa: E402
from mercury.api.planning.schemas import MotionLimits, SceneAwarePlanRequest  # noqa: E402


DEFAULT_LEFT_START = [0, 20, 0, -20, 0, 30, 0]
DEFAULT_LEFT_GOAL = [-20, 40, 10, -40, 20, 60, 5]
DEFAULT_RIGHT_START = [0, 20, 0, -20, 0, 30, 0]
DEFAULT_RIGHT_GOAL = [20, 40, -10, -40, -20, 60, -5]


def main() -> int:
    parser = argparse.ArgumentParser(description="Verify Mercury scene-aware candidate planner.")
    parser.add_argument("--run-id", default=None)
    parser.add_argument("--scene-id", default="tabletop_obstacle_box_v0")
    parser.add_argument("--candidate-count", type=int, default=6)
    parser.add_argument("--sample-stride", type=int, default=25)
    parser.add_argument("--duration-s", type=float, default=3.0)
    parser.add_argument("--waypoint-count", type=int, default=9)
    args = parser.parse_args()

    run_id = args.run_id or f"scene_verify_{time.strftime('%Y%m%d_%H%M%S')}_{uuid.uuid4().hex[:8]}"
    response = plan_scene_aware(
        SceneAwarePlanRequest(
            scene_id=args.scene_id,
            start_left_angles_deg=DEFAULT_LEFT_START,
            goal_left_angles_deg=DEFAULT_LEFT_GOAL,
            start_right_angles_deg=DEFAULT_RIGHT_START,
            goal_right_angles_deg=DEFAULT_RIGHT_GOAL,
            duration_s=args.duration_s,
            waypoint_count=args.waypoint_count,
            motion_limits=MotionLimits(max_velocity_deg_s=120.0, max_acceleration_deg_s2=720.0, max_segment_delta_deg=60.0),
            candidate_count=args.candidate_count,
            sample_stride=args.sample_stride,
            run_id=run_id,
        )
    )

    accepted = [item for item in response.get("candidate_results", []) if item.get("status") == "accepted"]
    straight = next((item for item in response.get("candidate_results", []) if item.get("candidate") == "straight"), None)
    selected = next(
        (item for item in response.get("candidate_results", []) if item.get("candidate") == response.get("selected_candidate")),
        None,
    )
    summary = {
        "status": response["status"],
        "run_id": run_id,
        "scene_id": response.get("scene_id"),
        "selected_candidate": response.get("selected_candidate"),
        "candidate_count": response.get("candidate_count"),
        "accepted_candidate_count": len(accepted),
        "straight_collision_cost": straight.get("collision_cost") if straight else None,
        "selected_collision_cost": selected.get("collision_cost") if selected else None,
        "selected_tracking_error_rad": selected.get("tracking_error_rad") if selected else None,
        "report": response.get("artifacts", {}).get("scene_plan_report"),
        "rviz_replay_command": response.get("rviz_replay_command"),
    }
    print(json.dumps(summary, indent=2, sort_keys=True))

    if response["status"] != "accepted":
        return 1
    if len(response.get("candidate_results", [])) < 2 or not accepted:
        return 1
    if selected is None or selected.get("collision_cost") is None:
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
