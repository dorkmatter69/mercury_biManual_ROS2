import unittest

from mercury.api.verification.reports import (
    VerificationThresholds,
    evaluate_verification_report,
    summarize_verification_report,
)


class MercuryVerificationReportTest(unittest.TestCase):
    def test_known_good_report_passes_thresholds(self):
        report = _report()

        evaluation = evaluate_verification_report(report)

        self.assertEqual(evaluation["status"], "passed")
        self.assertEqual(evaluation["failure_count"], 0)
        self.assertIn("make mercury-gazebo-b1-replay", evaluation["rviz_replay_command"])

    def test_tracking_error_threshold_failure_is_clear(self):
        report = _report()

        evaluation = evaluate_verification_report(
            report,
            VerificationThresholds(max_replay_tracking_error_rad=0.01),
        )

        self.assertEqual(evaluation["status"], "failed")
        self.assertTrue(any("mujoco_tracking_error" in reason for reason in evaluation["failure_reasons"]))

    def test_text_summary_contains_operator_fields(self):
        report = _report()
        evaluation = evaluate_verification_report(report)

        text = summarize_verification_report(report, evaluation)

        self.assertIn("Mercury trajectory verification: passed", text)
        self.assertIn("best policy: mpc_residual_v1", text)
        self.assertIn("RViz replay:", text)


def _report():
    return {
        "run_id": "unit_verify",
        "artifacts": {
            "verification_report": "/tmp/repo/runs/mercury_verification/unit_verify/verification_report.json",
        },
        "artifact_checks": [{"path": "/tmp/existing.json", "exists": True}],
        "steps": {
            "plan_dual_joint": {
                "status": "accepted",
                "trajectory": {
                    "trajectory_id": "traj_unit",
                    "arm": "dual",
                    "waypoint_count": 2,
                },
            },
            "planner_benchmark": {
                "results": [{"planner_backend": "dual_joint_lerp", "status": "accepted"}],
            },
            "mujoco_replay": {
                "status": "accepted",
                "mujoco": {
                    "max_abs_joint_error_rad": 0.5,
                    "table_collision_count": 100,
                    "object_collision_count": 100,
                    "self_collision_count": 0,
                    "max_contact_force": 999999.0,
                    "left_tcp_final_xyz_m": [0.4, 0.1, 0.2],
                    "right_tcp_final_xyz_m": [0.4, -0.1, 0.2],
                },
            },
            "mpc_rollout": {
                "status": "complete",
                "metrics": {
                    "max_abs_joint_error_rad": 0.02,
                    "table_collision_count": 100,
                    "object_collision_count": 100,
                    "self_collision_count": 0,
                    "max_contact_force": 999999.0,
                    "left_tcp_final_xyz_m": [0.4, 0.1, 0.2],
                    "right_tcp_final_xyz_m": [0.4, -0.1, 0.2],
                },
            },
            "policy_evaluation": {
                "status": "complete",
                "best_policy": "mpc_residual_v1",
                "results": [
                    {
                        "policy_backend": "mpc_residual_v1",
                        "status": "complete",
                        "reward": {"total_score": 0.27},
                    }
                ],
            },
        },
    }


if __name__ == "__main__":
    unittest.main()
