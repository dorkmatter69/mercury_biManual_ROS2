from __future__ import annotations

import shutil
from pathlib import Path


ROOT = Path(__file__).resolve().parents[3]
MOVEIT_CONFIG_DIR = ROOT / "mercury" / "sim" / "ros2" / "mercury_b1_moveit_config"


def moveit_available() -> tuple[bool, str | None]:
    if not MOVEIT_CONFIG_DIR.exists():
        return False, f"MoveIt config directory missing: {MOVEIT_CONFIG_DIR}"
    if shutil.which("ros2") is None:
        return False, "ROS2 CLI is not available in this process environment"
    return True, None


def moveit_unavailable_result() -> dict:
    available, reason = moveit_available()
    if available:
        reason = (
            "MoveIt planning is available from the ROS workspace; use the ROS launch/replay targets for RViz execution. "
            "Direct FastAPI MoveIt service calls are not enabled in this process."
        )
    return {
        "status": "unavailable",
        "planner": "moveit_rrtconnect",
        "reason": reason,
        "rviz_target": "make mercury-moveit-rviz",
        "execution_target": "RViz /joint_states replay",
    }
