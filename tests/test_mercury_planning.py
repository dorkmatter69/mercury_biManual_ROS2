import math
import unittest

from mercury.api.planning.router import (
    benchmark_planners,
    plan_dual_joint,
    plan_dual_pose,
    plan_joint,
    plan_pose,
    plan_scene_aware,
    planning_backends,
    planning_scenes,
    replay_command,
    validate_planned_trajectory,
)
from mercury.api.planning.ompl_backend import ompl_available
from mercury.api.planning.schemas import (
    BenchmarkRequest,
    MotionLimits,
    PlanDualJointRequest,
    PlanDualPoseRequest,
    PlanJointRequest,
    PosePlanRequest,
    ReplayCommandRequest,
    SceneAwarePlanRequest,
    ValidateTrajectoryRequest,
)


class MercuryPlanningApiTest(unittest.TestCase):
    def setUp(self):
        self.single_request = PlanJointRequest(
            arm="left",
            start_angles_deg=[0, 0, 0, -20, 0, 30, 0],
            goal_angles_deg=[-20, 40, 10, -40, 20, 60, 5],
            duration_s=1.2,
            waypoint_count=5,
        )
        self.dual_request = PlanDualJointRequest(
            start_left_angles_deg=[0, 20, 0, -20, 0, 30, 0],
            goal_left_angles_deg=[-20, 40, 10, -40, 20, 60, 5],
            start_right_angles_deg=[0, 20, 0, -20, 0, 30, 0],
            goal_right_angles_deg=[20, 40, -10, -40, -20, 60, -5],
            duration_s=1.5,
            waypoint_count=6,
        )

    def test_single_arm_plan_is_accepted(self):
        response = plan_joint(self.single_request)

        self.assertEqual(response.status, "accepted")
        self.assertEqual(response.trajectory.planner, "joint_lerp")
        self.assertEqual(response.trajectory.waypoint_count, 5)

    def test_dual_arm_plan_has_synchronized_timestamps(self):
        response = plan_dual_joint(self.dual_request)
        waypoints = response.trajectory.waypoints

        self.assertEqual(response.status, "accepted")
        self.assertEqual(response.trajectory.arm, "dual")
        self.assertEqual([item.t for item in waypoints], sorted(item.t for item in waypoints))
        self.assertEqual(waypoints[-1].t, self.dual_request.duration_s)

    def test_joint_limit_violation_is_rejected(self):
        request = PlanJointRequest(
            **{**self.single_request.model_dump(), "goal_angles_deg": [999, 0, 0, 0, 0, 0, 0]}
        )

        response = plan_joint(request)

        self.assertEqual(response.status, "rejected")
        self.assertTrue(any("outside" in item for item in response.violations))

    def test_payload_and_estop_rejections(self):
        payload_response = plan_joint(
            PlanJointRequest(**{**self.single_request.model_dump(), "safety": {"payload_kg": 1.2}})
        )
        estop_response = plan_joint(
            PlanJointRequest(**{**self.single_request.model_dump(), "safety": {"estop_ok": False}})
        )

        self.assertEqual(payload_response.status, "rejected")
        self.assertEqual(estop_response.status, "rejected")
        self.assertTrue(any("payload exceeds" in item for item in payload_response.violations))
        self.assertTrue(any("E-stop" in item for item in estop_response.violations))

    def test_non_finite_waypoint_is_rejected(self):
        response = plan_joint(self.single_request)
        response.trajectory.waypoints[1].angles_deg[0] = math.nan

        validation = validate_planned_trajectory(ValidateTrajectoryRequest(trajectory=response.trajectory))

        self.assertFalse(validation["accepted"])
        self.assertTrue(any("must be finite" in item for item in validation["violations"]))

    def test_non_monotonic_timestamp_is_rejected(self):
        response = plan_dual_joint(self.dual_request)
        response.trajectory.waypoints[2].t = response.trajectory.waypoints[1].t - 0.1

        validation = validate_planned_trajectory(ValidateTrajectoryRequest(trajectory=response.trajectory))

        self.assertFalse(validation["accepted"])
        self.assertTrue(any("monotonic" in item for item in validation["violations"]))

    def test_velocity_limit_violation_is_rejected(self):
        request = PlanJointRequest(
            **{
                **self.single_request.model_dump(),
                "duration_s": 0.1,
                "motion_limits": {"max_velocity_deg_s": 30.0},
            }
        )

        response = plan_joint(request)

        self.assertEqual(response.status, "rejected")
        self.assertTrue(any("velocity" in item for item in response.violations))

    def test_acceleration_limit_violation_is_rejected(self):
        response = plan_joint(PlanJointRequest(**{**self.single_request.model_dump(), "waypoint_count": 3}))
        response.trajectory.waypoints[1].angles_deg[0] = -20
        response.trajectory.waypoints[2].angles_deg[0] = -20

        validation = validate_planned_trajectory(
            ValidateTrajectoryRequest(
                trajectory=response.trajectory,
                motion_limits=MotionLimits(
                    max_velocity_deg_s=1000.0,
                    max_acceleration_deg_s2=10.0,
                    max_segment_delta_deg=1000.0,
                ),
            )
        )

        self.assertFalse(validation["accepted"])
        self.assertTrue(any("acceleration" in item for item in validation["violations"]))

    def test_pose_plan_accepts_reachable_target(self):
        response = plan_pose(
            PosePlanRequest(
                arm="left",
                start_angles_deg=[0, 20, 0, -20, 0, 30, 0],
                target_pose={"x": 0.44, "y": 0.10, "z": 0.56},
                duration_s=2.0,
            )
        )

        self.assertEqual(response.status, "accepted")
        self.assertEqual(response.planner, "pose_numeric_ik_v1")
        self.assertEqual(response.trajectory.arm, "left")
        self.assertEqual(response.validation["ik"]["status"], "accepted")

    def test_pose_plan_rejects_unreachable_target(self):
        response = plan_pose(PosePlanRequest(arm="left", target_pose={"x": 2.0, "y": 0.0, "z": 1.5}))

        self.assertEqual(response.status, "rejected")
        self.assertIn("unreachable", response.reason)

    def test_dual_pose_plan_returns_synchronized_trajectory(self):
        response = plan_dual_pose(
            PlanDualPoseRequest(
                left_target_pose={"x": 0.44, "y": 0.10, "z": 0.56},
                right_target_pose={"x": 0.44, "y": -0.10, "z": 0.56},
                duration_s=3.0,
                waypoint_count=9,
                run_id="unit_pose_plan",
                motion_limits={
                    "max_velocity_deg_s": 120.0,
                    "max_acceleration_deg_s2": 720.0,
                    "max_segment_delta_deg": 80.0,
                },
            )
        )

        self.assertEqual(response["status"], "accepted")
        self.assertEqual(response["artifact_type"], "PosePlannerReport")
        self.assertIn("pose_plan_report", response["artifacts"])
        waypoints = response["selected_trajectory"]["waypoints"]
        self.assertEqual([item["t"] for item in waypoints], sorted(item["t"] for item in waypoints))

    def test_mujoco_replay_returns_metrics_and_artifacts(self):
        response = plan_dual_joint(self.dual_request)

        replay = replay_command(
            ReplayCommandRequest(
                trajectory=response.trajectory,
                run_id="unit_mercury_planning",
                sample_stride=25,
            )
        )

        self.assertEqual(replay["status"], "accepted")
        self.assertEqual(replay["mujoco"]["simulator"], "mujoco")
        self.assertEqual(replay["mujoco"]["controlled_joint_count"], 17)
        self.assertIn("max_abs_joint_error_rad", replay["mujoco"])
        self.assertIn("left_tcp_final_xyz_m", replay["mujoco"])
        self.assertIn("right_tcp_final_xyz_m", replay["mujoco"])
        self.assertIn("contact_count", replay["mujoco"])
        self.assertIn("contact_pairs", replay["mujoco"])
        self.assertIn("min_left_tcp_object_distance_m", replay["mujoco"])
        self.assertIn("rollout", replay["mujoco"]["artifacts"])

    def test_scene_stub_is_available(self):
        scenes = planning_scenes()

        self.assertEqual(scenes["status"], "accepted")
        self.assertTrue(any(scene["scene_id"] == "tabletop_box_pick_v0" for scene in scenes["scenes"]))
        self.assertTrue(any(scene["scene_id"] == "tabletop_obstacle_box_v0" for scene in scenes["scenes"]))

    def test_scene_candidate_backend_is_available(self):
        backends = planning_backends()
        backend_ids = [item["id"] for item in backends["backends"]]

        self.assertIn("scene_candidate_lerp", backend_ids)
        self.assertIn("ompl_rrtconnect", backend_ids)
        self.assertIn("moveit_rrtconnect", backend_ids)

    def test_dual_joint_ompl_backend_is_feature_detected(self):
        response = plan_dual_joint(PlanDualJointRequest(**{**self.dual_request.model_dump(), "backend": "ompl_rrtconnect"}))
        ompl_ok, _ = ompl_available()

        if ompl_ok:
            self.assertEqual(response.status, "accepted")
            self.assertEqual(response.trajectory.planner, "ompl_rrtconnect")
            self.assertEqual(response.trajectory.arm, "dual")
        else:
            self.assertEqual(response.status, "rejected")
            self.assertEqual(response.planner, "ompl_rrtconnect")
            self.assertIn("OMPL", response.reason)

    def test_dual_joint_moveit_backend_reports_ros_execution_path(self):
        response = plan_dual_joint(PlanDualJointRequest(**{**self.dual_request.model_dump(), "backend": "moveit_rrtconnect"}))

        self.assertEqual(response.status, "rejected")
        self.assertEqual(response.planner, "moveit_rrtconnect")
        self.assertIn("RViz", response.validation["execution_target"])

    def test_scene_aware_planner_returns_candidate_results(self):
        response = plan_scene_aware(
            SceneAwarePlanRequest(
                **{
                    **self.dual_request.model_dump(),
                    "scene_id": "tabletop_obstacle_box_v0",
                    "duration_s": 3.0,
                    "waypoint_count": 9,
                    "candidate_count": 3,
                    "run_mujoco": True,
                    "run_id": "unit_scene_candidate",
                    "motion_limits": {
                        "max_velocity_deg_s": 120.0,
                        "max_acceleration_deg_s2": 720.0,
                        "max_segment_delta_deg": 60.0,
                    },
                }
            )
        )

        self.assertEqual(response["status"], "accepted")
        self.assertEqual(response["planner"], "scene_candidate_lerp")
        self.assertEqual(len(response["candidate_results"]), 3)
        self.assertIn("selected_candidate", response)
        self.assertIn("selected_trajectory", response)
        self.assertTrue(all("candidate" in item for item in response["candidate_results"]))
        self.assertIn("obstacle_collision_count", response["candidate_results"][0])
        timestamps = [item["t"] for item in response["selected_trajectory"]["waypoints"]]
        self.assertEqual(timestamps, sorted(timestamps))

    def test_scene_aware_planner_rejects_unknown_scene(self):
        response = plan_scene_aware(
            SceneAwarePlanRequest(
                **{
                    **self.dual_request.model_dump(),
                    "scene_id": "missing_scene",
                    "duration_s": 3.0,
                }
            )
        )

        self.assertEqual(response["status"], "rejected")
        self.assertIn("unknown scene_id", response["reason"])

    def test_benchmark_compares_backends(self):
        benchmark = benchmark_planners(
            BenchmarkRequest(
                **{
                    **self.dual_request.model_dump(),
                    "run_id": "unit_mercury_benchmark",
                    "run_mujoco": True,
                    "sample_stride": 25,
                    "backends": ["joint_lerp", "dual_joint_lerp", "ompl_rrtconnect", "moveit_rrtconnect"],
                }
            )
        )

        self.assertEqual(benchmark["artifact_type"], "PlannerBenchmarkReport")
        self.assertEqual(benchmark["status"], "complete")
        self.assertEqual(benchmark["backend_count"], 4)
        accepted = [item for item in benchmark["results"] if item["status"] == "accepted"]
        self.assertGreaterEqual(len(accepted), 2)
        self.assertTrue(all("max_tracking_error_rad" in item for item in accepted))
        self.assertIn("benchmark_report", benchmark["artifacts"])


if __name__ == "__main__":
    unittest.main()
