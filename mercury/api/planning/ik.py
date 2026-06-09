import math


JOINT_LIMITS_DEG = [
    (-178.0, 178.0),
    (-74.0, 130.0),
    (-178.0, 178.0),
    (-180.0, 10.0),
    (-178.0, 178.0),
    (-20.0, 273.0),
    (-180.0, 180.0),
]


def solve_arm_ik(arm: str, target_pose: dict, seeds: list[list[float]] | None = None) -> dict:
    target = _target_xyz(target_pose)
    if arm not in {"left", "right"}:
        return {"status": "rejected", "reason": f"invalid arm: {arm}", "solutions": []}

    candidates = []
    for seed in seeds or _default_seeds(arm):
        solution = _solve_seeded(arm, target, seed)
        if solution is None:
            continue
        error = _distance(_approx_tcp(solution, arm), target)
        candidates.append(
            {
                "angles_deg": [round(value, 5) for value in solution],
                "tcp_xyz_m": [round(value, 6) for value in _approx_tcp(solution, arm)],
                "target_xyz_m": [round(value, 6) for value in target],
                "tcp_error_m": round(error, 6),
                "seed": seed,
            }
        )

    candidates.sort(key=lambda item: item["tcp_error_m"])
    accepted = [item for item in candidates if item["tcp_error_m"] <= 0.18]
    if not accepted:
        return {
            "status": "rejected",
            "reason": "target pose is unreachable for the simplified Mercury B1 IK model",
            "solutions": candidates,
        }
    return {"status": "accepted", "reason": "IK solution found", "solutions": accepted}


def _solve_seeded(arm: str, target: list[float], seed: list[float]) -> list[float] | None:
    shoulder_y = 0.105 if arm == "left" else -0.105
    dx = target[0] - 0.02
    dy = (target[1] - shoulder_y) / 0.45
    yaw = math.degrees(math.atan2(dy, dx))

    elbow = seed[3]
    reach = 0.42 + 0.06 * math.cos(math.radians(elbow))
    lift_arg = (target[2] - 0.42 - 0.04 * math.cos(math.radians(elbow))) / 0.16
    if lift_arg < -1.0 or lift_arg > 1.0:
        return None
    lift = math.degrees(math.asin(lift_arg))

    solution = [
        yaw,
        lift,
        seed[2],
        elbow,
        seed[4],
        seed[5],
        seed[6],
    ]
    return solution if _inside_limits(solution) else None


def _default_seeds(arm: str) -> list[list[float]]:
    wrist = 45.0
    return [
        [0.0, 20.0, 0.0, -20.0, 0.0, wrist, 0.0],
        [-20.0 if arm == "left" else 20.0, 30.0, 10.0, -40.0, 12.0, wrist, 0.0],
        [-35.0 if arm == "left" else 35.0, 40.0, 18.0, -65.0, 18.0, wrist, 0.0],
        [20.0 if arm == "left" else -20.0, 25.0, -12.0, -45.0, -12.0, wrist, 0.0],
    ]


def _inside_limits(angles: list[float]) -> bool:
    return len(angles) == 7 and all(low <= value <= high for value, (low, high) in zip(angles, JOINT_LIMITS_DEG, strict=True))


def _target_xyz(target_pose: dict) -> list[float]:
    if "position" in target_pose and isinstance(target_pose["position"], dict):
        source = target_pose["position"]
    else:
        source = target_pose
    return [float(source[key]) for key in ("x", "y", "z")]


def _approx_tcp(angles_deg: list[float], arm: str) -> list[float]:
    shoulder_y = 0.105 if arm == "left" else -0.105
    yaw = math.radians(float(angles_deg[0]))
    lift = math.radians(float(angles_deg[1]))
    elbow = math.radians(float(angles_deg[3]))
    reach = 0.42 + 0.06 * math.cos(elbow)
    x = 0.02 + reach * math.cos(yaw) * math.cos(lift * 0.35)
    y = shoulder_y + reach * math.sin(yaw) * 0.45
    z = 0.42 + 0.16 * math.sin(lift) + 0.04 * math.cos(elbow)
    return [x, y, z]


def _distance(a: list[float], b: list[float]) -> float:
    return math.sqrt(sum((x - y) ** 2 for x, y in zip(a, b, strict=True)))
