"""Loading and batched pose refinement using the fixed official implementations."""
from pathlib import Path
from .io import read_json, sha256


def load_solver(urdf, checkpoint_root, robot=None):
    from ikflow.model import IkflowModelParameters
    from ikflow.ikflow_solver import IKFlowSolver
    from .robot import jrl_robot
    root=Path(checkpoint_root); manifest=read_json(root/'weights_manifest.json')
    if manifest['urdf_sha256']!=sha256(urdf):
        raise ValueError('Weights and URDF hashes differ')
    if manifest['weights_sha256']!=sha256(root/'best_weights.pkl'):
        raise ValueError('Weights hash mismatch')
    hp=IkflowModelParameters()
    for k,v in manifest['network'].items():setattr(hp,k,v)
    solver=IKFlowSolver(hp,robot or jrl_robot(urdf))
    solver.load_state_dict(str(root/'best_weights.pkl'));solver.nn_model.eval()
    return solver


def refine_pose(robot, q, targets, steps=15):
    """Official CppFlow batched pose LM, clamped each step; no collision claim."""
    import torch
    from types import SimpleNamespace
    from cppflow.optimization import levenberg_marquardt_only_pose
    from cppflow.lm_hyper_parameters import ALT_LOSS_V2_1_POSE
    problem=SimpleNamespace(robot=robot,target_path=targets)
    with torch.inference_mode():
        for _ in range(steps):
            q=robot.clamp_to_joint_limits(levenberg_marquardt_only_pose(
                problem,SimpleNamespace(x=q),ALT_LOSS_V2_1_POSE))
    return q
