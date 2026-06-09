from fastapi import APIRouter

from .controller import PHASES, control_step
from .evaluation import evaluate_policies, policy_backends
from .rollout import rollout_control_episode
from .schemas import (
    MercuryControlRolloutRequest,
    MercuryControlRolloutResponse,
    MercuryPolicyEvaluationRequest,
    MercuryPolicyEvaluationResponse,
    MercuryControlStepRequest,
    MercuryControlStepResponse,
)


router = APIRouter(prefix="/control/mercury", tags=["Mercury control"])


@router.get("/phases")
def control_phases() -> dict:
    return {
        "status": "accepted",
        "controller": "aic_inspired_joint_mpc_v1",
        "phases": PHASES,
        "note": "Dry-run short-horizon controller. It does not execute real hardware commands.",
    }


@router.post("/step", response_model=MercuryControlStepResponse)
def mercury_control_step(request: MercuryControlStepRequest) -> MercuryControlStepResponse:
    return control_step(request)


@router.post("/rollout", response_model=MercuryControlRolloutResponse)
def mercury_control_rollout(request: MercuryControlRolloutRequest) -> MercuryControlRolloutResponse:
    return rollout_control_episode(request)


@router.get("/policies")
def mercury_control_policies() -> dict:
    return policy_backends()


@router.post("/evaluate", response_model=MercuryPolicyEvaluationResponse)
def mercury_policy_evaluation(request: MercuryPolicyEvaluationRequest) -> MercuryPolicyEvaluationResponse:
    return evaluate_policies(request)
