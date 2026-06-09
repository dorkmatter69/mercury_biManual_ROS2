import math
import unittest

from mercury.sim.ros2.run_b1_joint_state_demo import extract_trajectory, trajectory_position_at
from mercury.sim.ros2.run_scene_marker_publisher import marker_specs, tcp_trace_from_trajectory


class MercuryRos2TrajectoryReplayTest(unittest.TestCase):
    def test_extracts_trajectory_from_verification_report(self):
        trajectory = {
            "trajectory_id": "traj_unit",
            "robot_id": "mercury_b1",
            "planner": "dual_joint_lerp",
            "arm": "dual",
            "duration_s": 1.0,
            "waypoint_count": 2,
            "unit": "degrees",
            "waypoints": [
                {"index": 0, "t": 0.0, "left_angles_deg": [0] * 7, "right_angles_deg": [0] * 7},
                {"index": 1, "t": 1.0, "left_angles_deg": [10] * 7, "right_angles_deg": [-10] * 7},
            ],
        }

        extracted = extract_trajectory({"steps": {"plan_dual_joint": {"trajectory": trajectory}}})

        self.assertEqual(extracted["trajectory_id"], "traj_unit")

    def test_extracts_selected_trajectory_from_scene_plan_report(self):
        trajectory = {
            "trajectory_id": "traj_scene",
            "robot_id": "mercury_b1",
            "planner": "scene_candidate_lerp",
            "arm": "dual",
            "duration_s": 1.0,
            "waypoint_count": 2,
            "unit": "degrees",
            "waypoints": [
                {"index": 0, "t": 0.0, "left_angles_deg": [0] * 7, "right_angles_deg": [0] * 7},
                {"index": 1, "t": 1.0, "left_angles_deg": [10] * 7, "right_angles_deg": [-10] * 7},
            ],
        }

        extracted = extract_trajectory({"artifact_type": "ScenePlannerReport", "selected_trajectory": trajectory})

        self.assertEqual(extracted["trajectory_id"], "traj_scene")

    def test_marker_loader_accepts_pose_plan_report(self):
        from mercury.sim.ros2.run_scene_marker_publisher import marker_specs

        trajectory = {
            "trajectory_id": "traj_pose",
            "robot_id": "mercury_b1",
            "planner": "scene_candidate_lerp",
            "arm": "dual",
            "duration_s": 1.0,
            "waypoint_count": 2,
            "unit": "degrees",
            "waypoints": [
                {"index": 0, "t": 0.0, "left_angles_deg": [0] * 7, "right_angles_deg": [0] * 7},
                {"index": 1, "t": 1.0, "left_angles_deg": [10] * 7, "right_angles_deg": [-10] * 7},
            ],
        }
        specs = marker_specs(
            {
                "artifact_type": "PosePlannerReport",
                "scene": {"objects": [{"id": "obstacle_box", "role": "obstacle"}]},
                "selected_trajectory": trajectory,
                "candidate_results": [{"candidate": "straight", "trajectory": trajectory}],
            }
        )

        self.assertTrue(any(item["role"] == "obstacle" for item in specs))

    def test_interpolates_dual_arm_waypoint_positions_in_radians(self):
        trajectory = extract_trajectory(
            {
                "trajectory_id": "traj_unit",
                "robot_id": "mercury_b1",
                "planner": "dual_joint_lerp",
                "arm": "dual",
                "duration_s": 1.0,
                "waypoint_count": 2,
                "unit": "degrees",
                "waypoints": [
                    {"index": 0, "t": 0.0, "left_angles_deg": [0] * 7, "right_angles_deg": [0] * 7},
                    {"index": 1, "t": 1.0, "left_angles_deg": [10] * 7, "right_angles_deg": [-10] * 7},
                ],
            }
        )

        positions = trajectory_position_at(trajectory, 0.5)

        self.assertEqual(len(positions), 17)
        self.assertEqual(positions[:3], [0.0, 0.0, 0.0])
        self.assertAlmostEqual(positions[3], math.radians(5.0))
        self.assertAlmostEqual(positions[10], math.radians(-5.0))

    def test_scene_marker_specs_include_objects_and_paths(self):
        trajectory = {
            "trajectory_id": "traj_scene",
            "robot_id": "mercury_b1",
            "planner": "scene_candidate_lerp",
            "arm": "dual",
            "duration_s": 1.0,
            "waypoint_count": 2,
            "unit": "degrees",
            "waypoints": [
                {"index": 0, "t": 0.0, "left_angles_deg": [0] * 7, "right_angles_deg": [0] * 7},
                {"index": 1, "t": 1.0, "left_angles_deg": [10] * 7, "right_angles_deg": [-10] * 7},
            ],
        }
        specs = marker_specs(
            {
                "artifact_type": "ScenePlannerReport",
                "selected_candidate": "right_elbow_up",
                "scene": {
                    "objects": [
                        {"id": "table", "role": "support"},
                        {"id": "obstacle_box", "role": "obstacle"},
                        {"id": "fixture", "role": "forbidden_zone"},
                    ]
                },
                "selected_trajectory": trajectory,
                "candidate_results": [{"candidate": "straight", "trajectory": trajectory}],
            }
        )

        names = [item["name"] for item in specs]
        self.assertIn("table", names)
        self.assertIn("obstacle_box", names)
        self.assertIn("straight_path", names)
        self.assertTrue(any(name.startswith("selected_path_") for name in names))

    def test_tcp_trace_from_trajectory_returns_points(self):
        points = tcp_trace_from_trajectory(
            {
                "arm": "dual",
                "waypoints": [
                    {"left_angles_deg": [0] * 7, "right_angles_deg": [0] * 7},
                    {"left_angles_deg": [10] * 7, "right_angles_deg": [-10] * 7},
                ],
            }
        )

        self.assertEqual(len(points), 4)
        self.assertTrue(all(len(point) == 3 for point in points))


if __name__ == "__main__":
    unittest.main()
