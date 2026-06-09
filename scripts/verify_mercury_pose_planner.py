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

from mercury.api.planning.router import plan_dual_pose  # noqa: E402
from mercury.api.planning.schemas import MotionLimits, PlanDualPoseRequest  # noqa: E402


def main() -> int:
    parser = argparse.ArgumentParser(description="Verify Mercury dual-pose IK scene planner.")
    parser.add_argument("--run-id", default=None)
    parser.add_argument("--scene-id", default="tabletop_obstacle_box_v0")
    parser.add_argument("--sample-stride", type=int, default=25)
    args = parser.parse_args()

    run_id = args.run_id or f"pose_verify_{time.strftime('%Y%m%d_%H%M%S')}_{uuid.uuid4().hex[:8]}"
    response = plan_dual_pose(
        PlanDualPoseRequest(
            scene_id=args.scene_id,
            left_target_pose={"x": 0.44, "y": 0.10, "z": 0.56},
            right_target_pose={"x": 0.44, "y": -0.10, "z": 0.56},
            duration_s=3.0,
            waypoint_count=9,
            motion_limits=MotionLimits(max_velocity_deg_s=120.0, max_acceleration_deg_s2=720.0, max_segment_delta_deg=80.0),
            sample_stride=args.sample_stride,
            run_id=run_id,
        )
    )
    selected = next(
        (item for item in response.get("candidate_results", []) if item.get("candidate") == response.get("selected_candidate")),
        None,
    )
    summary = {
        "status": response["status"],
        "run_id": run_id,
        "scene_id": response.get("scene_id"),
        "selected_candidate": response.get("selected_candidate"),
        "selected_collision_cost": selected.get("collision_cost") if selected else None,
        "left_ik_error_m": response.get("ik", {}).get("left", {}).get("solutions", [{}])[0].get("tcp_error_m"),
        "right_ik_error_m": response.get("ik", {}).get("right", {}).get("solutions", [{}])[0].get("tcp_error_m"),
        "report": response.get("artifacts", {}).get("pose_plan_report"),
        "rviz_replay_command": response.get("rviz_replay_command"),
    }
    print(json.dumps(summary, indent=2, sort_keys=True))
    return 0 if response["status"] == "accepted" and response.get("selected_trajectory") else 1


if __name__ == "__main__":
    raise SystemExit(main())
