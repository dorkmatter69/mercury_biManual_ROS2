import unittest
from pathlib import Path

from mercury.api.control.controller import MercuryJointMPC, control_step, interpolate_trajectory
from mercury.api.control.router import (
    control_phases,
    mercury_control_policies,
    mercury_control_rollout,
    mercury_policy_evaluation,
)
from mercury.api.control.schemas import (
    MercuryControlLimits,
    MercuryControlRolloutRequest,
    MercuryControlState,
    MercuryControlStepRequest,
    MercuryPolicyEvaluationRequest,
)
from mercury.api.planning.router import plan_dual_joint
from mercury.api.planning.schemas import PlanDualJointRequest


class MercuryControlApiTest(unittest.TestCase):
    def setUp(self):
        self.plan_response = plan_dual_joint(
            PlanDualJointRequest(
                start_left_angles_deg=[0, 20, 0, -20, 0, 30, 0],
                goal_left_angles_deg=[-20, 40, 10, -40, 20, 60, 5],
                start_right_angles_deg=[0, 20, 0, -20, 0, 30, 0],
                goal_right_angles_deg=[20, 40, -10, -40, -20, 60, -5],
                duration_s=1.5,
                waypoint_count=6,
            )
        )
        self.trajectory = self.plan_response.trajectory

    def request(self, **overrides):
        payload = {
            "trajectory": self.trajectory,
            "state": MercuryControlState(
                left_angles_deg=[0, 20, 0, -20, 0, 30, 0],
                right_angles_deg=[0, 20, 0, -20, 0, 30, 0],
                t=0.0,
            ),
            "control_limits": MercuryControlLimits(max_step_deg=2.0),
        }
        payload.update(overrides)
        return MercuryControlStepRequest(**payload)

    def test_control_phases_registered(self):
        response = control_phases()

        self.assertEqual(response["status"], "accepted")
        self.assertIn("PICK_TOOL", response["phases"])
        self.assertIn("ABORT", response["phases"])

    def test_interpolation_returns_dual_arm_target(self):
        target = interpolate_trajectory(self.trajectory, 0.3)

        self.assertEqual(len(target["left"]), 7)
        self.assertEqual(len(target["right"]), 7)

    def test_joint_mpc_bounds_next_step(self):
        delta = MercuryJointMPC().compute_delta(
            MercuryControlState(
                left_angles_deg=[0, 20, 0, -20, 0, 30, 0],
                right_angles_deg=[0, 20, 0, -20, 0, 30, 0],
                t=0.0,
            ),
            self.trajectory,
            MercuryControlLimits(max_step_deg=0.5),
        )

        self.assertTrue(all(abs(value) <= 0.5 for value in delta["left"]))
        self.assertTrue(all(abs(value) <= 0.5 for value in delta["right"]))

    def test_free_space_step_is_accepted(self):
        response = control_step(self.request())

        self.assertEqual(response.status, "accepted")
        self.assertEqual(response.safety_mode, "NORMAL")
        self.assertEqual(response.command["arm"], "dual")
        self.assertEqual(response.command["source"], "mercury_control_mpc_dry_run")

    def test_soft_contact_scales_motion(self):
        normal = control_step(self.request())
        contact = control_step(
            self.request(
                state=MercuryControlState(
                    left_angles_deg=[0, 20, 0, -20, 0, 30, 0],
                    right_angles_deg=[0, 20, 0, -20, 0, 30, 0],
                    t=0.0,
                    contact_state="SOFT_CONTACT",
                )
            )
        )

        self.assertEqual(contact.safety_mode, "CONTACT")
        self.assertLessEqual(abs(contact.applied_delta_deg["left"][0]), abs(normal.applied_delta_deg["left"][0]))

    def test_jammed_enters_recover_and_slows(self):
        response = control_step(
            self.request(
                state=MercuryControlState(
                    left_angles_deg=[0, 20, 0, -20, 0, 30, 0],
                    right_angles_deg=[0, 20, 0, -20, 0, 30, 0],
                    t=0.9,
                    phase="PULL",
                    contact_state="JAMMED",
                )
            )
        )

        self.assertEqual(response.phase, "RECOVER")
        self.assertEqual(response.safety_mode, "HIGH_FORCE")

    def test_emergency_stop_zeroes_action(self):
        response = control_step(
            self.request(
                state=MercuryControlState(
                    left_angles_deg=[0, 20, 0, -20, 0, 30, 0],
                    right_angles_deg=[0, 20, 0, -20, 0, 30, 0],
                    t=0.3,
                    contact_state="EMERGENCY_STOP",
                )
            )
        )

        self.assertEqual(response.status, "accepted")
        self.assertEqual(response.phase, "ABORT")
        self.assertTrue(all(value == 0.0 for value in response.applied_delta_deg["left"]))
        self.assertTrue(all(value == 0.0 for value in response.applied_delta_deg["right"]))

    def test_payload_rejection_blocks_command_candidate(self):
        response = control_step(self.request(safety={"payload_kg": 1.2}))

        self.assertEqual(response.status, "rejected")
        self.assertTrue(any("payload exceeds" in item for item in response.violations))

    def test_rollout_writes_episode_metrics_and_recording(self):
        response = mercury_control_rollout(
            MercuryControlRolloutRequest(
                trajectory=self.trajectory,
                initial_state=MercuryControlState(
                    left_angles_deg=[0, 20, 0, -20, 0, 30, 0],
                    right_angles_deg=[0, 20, 0, -20, 0, 30, 0],
                ),
                control_limits=MercuryControlLimits(max_step_deg=3.0),
                dt=0.1,
                sample_stride=2,
                run_id="unit_mercury_control_rollout",
            )
        )

        self.assertEqual(response.status, "complete")
        self.assertEqual(response.metrics["simulator"], "mujoco")
        self.assertEqual(response.metrics["controlled_joint_count"], 17)
        self.assertIn("max_abs_joint_error_rad", response.metrics)
        self.assertIn("left_tcp_final_xyz_m", response.metrics)
        self.assertIn("right_tcp_final_xyz_m", response.metrics)
        self.assertIn("recording_url", response.metrics)
        self.assertTrue(Path(response.artifacts["episode"]).exists())
        self.assertTrue(Path(response.artifacts["metrics"]).exists())
        self.assertTrue(Path(response.artifacts["commands"]).exists())
        self.assertTrue(Path(response.artifacts["observations"]).exists())
        self.assertTrue(Path(response.artifacts["recording"]).exists())

    def test_rollout_contact_events_drive_recovery_phase(self):
        response = mercury_control_rollout(
            MercuryControlRolloutRequest(
                trajectory=self.trajectory,
                initial_state=MercuryControlState(
                    left_angles_deg=[0, 20, 0, -20, 0, 30, 0],
                    right_angles_deg=[0, 20, 0, -20, 0, 30, 0],
                ),
                control_limits=MercuryControlLimits(max_step_deg=3.0),
                dt=0.1,
                sample_stride=2,
                run_id="unit_mercury_contact_rollout",
                contact_events=[
                    {"t": 0.4, "contact_state": "SOFT_CONTACT"},
                    {"t": 0.9, "contact_state": "JAMMED"},
                ],
            )
        )

        self.assertEqual(response.status, "complete")
        self.assertIn("CONTACT", response.metrics["safety_modes"])
        self.assertIn("HIGH_FORCE", response.metrics["safety_modes"])
        self.assertIn("RECOVER", response.metrics["phase_history"])

    def test_rollout_rejects_invalid_safety_context(self):
        response = mercury_control_rollout(
            MercuryControlRolloutRequest(
                trajectory=self.trajectory,
                safety={"payload_kg": 1.2},
                run_id="unit_mercury_rejected_rollout",
            )
        )

        self.assertEqual(response.status, "rejected")
        self.assertTrue(any("payload exceeds" in item for item in response.violations))

    def test_policy_backends_are_registered(self):
        response = mercury_control_policies()
        policy_ids = [item["id"] for item in response["policies"]]

        self.assertEqual(response["status"], "accepted")
        self.assertIn("mpc_residual_v1", policy_ids)
        self.assertIn("mpc_only", policy_ids)
        self.assertIn("learned_policy_stub", policy_ids)

    def test_policy_evaluation_compares_mpc_backends(self):
        response = mercury_policy_evaluation(
            MercuryPolicyEvaluationRequest(
                trajectory=self.trajectory,
                initial_state=MercuryControlState(
                    left_angles_deg=[0, 20, 0, -20, 0, 30, 0],
                    right_angles_deg=[0, 20, 0, -20, 0, 30, 0],
                ),
                control_limits=MercuryControlLimits(max_step_deg=3.0),
                dt=0.1,
                sample_stride=2,
                run_id="unit_mercury_policy_eval",
                policy_backends=["mpc_residual_v1", "mpc_only"],
            )
        )

        self.assertEqual(response.status, "complete")
        self.assertEqual(len(response.results), 2)
        self.assertIn(response.best_policy, {"mpc_residual_v1", "mpc_only"})
        self.assertTrue(Path(response.artifacts["evaluation_report"]).exists())
        self.assertTrue(Path(response.artifacts["rewards"]).exists())
        for result in response.results:
            self.assertEqual(result["status"], "complete")
            self.assertIn("total_score", result["reward"])

    def test_mpc_only_disables_residual_policy(self):
        response = mercury_policy_evaluation(
            MercuryPolicyEvaluationRequest(
                trajectory=self.trajectory,
                initial_state=MercuryControlState(
                    left_angles_deg=[0, 20, 0, -20, 0, 30, 0],
                    right_angles_deg=[0, 20, 0, -20, 0, 30, 0],
                ),
                control_limits=MercuryControlLimits(max_step_deg=3.0),
                dt=0.1,
                sample_stride=2,
                run_id="unit_mercury_mpc_only_eval",
                policy_backends=["mpc_only"],
                contact_events=[{"t": 0.4, "contact_state": "SOFT_CONTACT"}],
            )
        )

        self.assertEqual(response.status, "complete")
        commands_path = Path(response.results[0]["artifacts"]["commands"])
        self.assertTrue(commands_path.exists())
        self.assertNotIn("mpc_residual_v1", response.best_policy)

    def test_learned_policy_stub_is_explicit(self):
        response = mercury_policy_evaluation(
            MercuryPolicyEvaluationRequest(
                trajectory=self.trajectory,
                run_id="unit_mercury_learned_stub_eval",
                policy_backends=["learned_policy_stub"],
            )
        )

        self.assertEqual(response.status, "rejected")
        self.assertEqual(response.results[0]["status"], "not_implemented")
        self.assertIn("reserved", response.results[0]["reason"])

    def test_policy_evaluation_rejects_bad_safety_context(self):
        response = mercury_policy_evaluation(
            MercuryPolicyEvaluationRequest(
                trajectory=self.trajectory,
                safety={"payload_kg": 1.2},
                run_id="unit_mercury_eval_rejected",
                policy_backends=["mpc_residual_v1"],
            )
        )

        self.assertEqual(response.status, "rejected")
        self.assertTrue(any("payload exceeds" in item for item in response.violations))


if __name__ == "__main__":
    unittest.main()
