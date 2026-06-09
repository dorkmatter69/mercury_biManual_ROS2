#!/usr/bin/env python3
import argparse
import json
import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from mercury.api.verification.reports import (  # noqa: E402
    VerificationThresholds,
    evaluate_verification_report,
    summarize_verification_report,
)


def main() -> int:
    parser = argparse.ArgumentParser(description="Summarize an existing Mercury trajectory verification report.")
    parser.add_argument("report", help="Path to runs/mercury_verification/<run_id>/verification_report.json")
    parser.add_argument("--max-replay-tracking-error-rad", type=float, default=VerificationThresholds.max_replay_tracking_error_rad)
    parser.add_argument("--max-control-tracking-error-rad", type=float, default=VerificationThresholds.max_control_tracking_error_rad)
    parser.add_argument("--max-table-collision-count", type=int, default=VerificationThresholds.max_table_collision_count)
    parser.add_argument("--max-object-collision-count", type=int, default=VerificationThresholds.max_object_collision_count)
    parser.add_argument("--max-self-collision-count", type=int, default=VerificationThresholds.max_self_collision_count)
    parser.add_argument("--max-contact-force", type=float, default=None)
    parser.add_argument("--min-best-policy-score", type=float, default=VerificationThresholds.min_best_policy_score)
    parser.add_argument("--json", action="store_true", help="Print machine-readable summary JSON instead of text.")
    args = parser.parse_args()

    with Path(args.report).open(encoding="utf-8") as handle:
        report = json.load(handle)
    thresholds = VerificationThresholds(
        max_replay_tracking_error_rad=args.max_replay_tracking_error_rad,
        max_control_tracking_error_rad=args.max_control_tracking_error_rad,
        max_table_collision_count=args.max_table_collision_count,
        max_object_collision_count=args.max_object_collision_count,
        max_self_collision_count=args.max_self_collision_count,
        max_contact_force=args.max_contact_force,
        min_best_policy_score=args.min_best_policy_score,
    )
    evaluation = evaluate_verification_report(report, thresholds)
    if args.json:
        print(json.dumps(evaluation, indent=2, sort_keys=True))
    else:
        print(summarize_verification_report(report, evaluation))
    return 0 if evaluation["status"] == "passed" else 1


if __name__ == "__main__":
    raise SystemExit(main())
