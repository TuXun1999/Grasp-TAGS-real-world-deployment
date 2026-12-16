GOAL_OBJECT_POSES = \
    [[-0.66,  0.71, -1.19],
    [ 0.55, -0.18,  0.95],
    [ 0.03,  0.7 , -0.98],
    [-0.38,  0.29,  0.83],
    [ 0.96,  0.11,  0.86],
    [ 0.41,  0.32, -1.32],
    [ 0.96,  0.06,  1.09],
    [ 0.13, -0.03, -0.09],
    [ 0.11, -0.94, -1.24],
    [-0.4 ,  0.13,  0.66],
    [ 0.74, -0.34,  0.76],
    [-0.97,  0.6 , -1.35],
    [-0.34, -0.6 ,  0.26],
    [ 0.18,  0.26, -1.11],
    [ 0.58, -0.01, -0.32],
    [-0.67,  0.22, -0.46],
    [ 0.38,  0.45,  0.62],
    [ 0.84,  0.99,  0.32],
    [ 0.07, -0.39, -0.22],
    [ 0.13,  0.1 ,  1.29]]


# Offline equivalent of grasp_ranking_eval.py::_select_ranked_pose_idx.
# The goal list above is user input: x/y metres and yaw radians, expressed in
# the initial object frame. This script selects grasps; it sends no robot commands.
import argparse
from dataclasses import dataclass
import math
from pathlib import Path
import re

import torch
from torch import nn
import yaml


ROOT = Path(__file__).resolve().parent
INPUT_DIM = 12  # object-in-robot SE2 (3), six arm joints (6), local goal SE2 (3)


@dataclass(frozen=True)
class GraspPose:
    pose_id: str
    position: tuple[float, ...]
    orientation: tuple[float, ...]  # Raw training quaternion, wxyz.
    joints: tuple[float, ...]  # sh0, sh1, el0, el1, wr0, wr1, f1x.


def load_grasp_poses(catalog_path, object_id):
    """Read candidates in YAML order, matching the training catalog's indexing."""
    data = yaml.safe_load(Path(catalog_path).read_text())
    objects = data.get('objects') if isinstance(data, dict) else None
    if not isinstance(objects, dict) or object_id not in objects:
        raise ValueError(f'Object {object_id!r} is not defined in {catalog_path}.')
    obj = objects[object_id]
    entries = obj.get('poses') if isinstance(obj, dict) else None
    if not isinstance(entries, dict) or not entries:
        raise ValueError(f'Object {object_id!r} must define at least one grasp pose.')

    def vector(entry, field, size, pose_id):
        values = entry.get(field)
        if (not isinstance(values, list) or len(values) != size
                or any(isinstance(v, bool) or not isinstance(v, (int, float))
                       or not math.isfinite(v) for v in values)):
            raise ValueError(f'{object_id}/{pose_id}: {field} must contain {size} finite numbers.')
        return tuple(float(v) for v in values)

    poses = []
    for pose_id, entry in entries.items():
        if not isinstance(entry, dict):
            raise ValueError(f'{object_id}/{pose_id}: grasp pose must be a mapping.')
        position = vector(entry, 'robot_position', 3, pose_id)
        orientation = vector(entry, 'robot_orientation', 4, pose_id)
        joints = vector(entry, 'joint_configuration', 7, pose_id)
        if not any(orientation):
            raise ValueError(f'{object_id}/{pose_id}: robot_orientation must be nonzero.')
        poses.append(GraspPose(str(pose_id), position, orientation, joints))
    folder = obj.get('policy_folder', object_id)
    return tuple(poses), folder


def load_return_agent(checkpoint_path):
    """Restore only the distilled Linear/ReLU return network on CPU."""
    payload = torch.load(Path(checkpoint_path), map_location='cpu', weights_only=True)
    state = payload.get('return_agent_state_dict') if isinstance(payload, dict) else None
    if not isinstance(state, dict) or not state:
        raise ValueError('Checkpoint has no return_agent_state_dict; use the final distilled model_7999.pt.')
    indices = sorted(int(match.group(1)) for name in state
                     if (match := re.fullmatch(r'(\d+)\.weight', name)))
    if not indices or indices != list(range(0, 2*len(indices), 2)):
        raise ValueError('Unsupported return-agent layer layout; expected Linear/ReLU layers.')
    layers = []
    previous = INPUT_DIM
    for index in indices:
        weight, bias = state[f'{index}.weight'], state.get(f'{index}.bias')
        if (not isinstance(weight, torch.Tensor) or weight.ndim != 2
                or weight.shape[1] != previous or weight.shape[0] <= 0
                or not isinstance(bias, torch.Tensor) or bias.shape != (weight.shape[0],)
                or not weight.is_floating_point() or not bias.is_floating_point()
                or not torch.isfinite(weight).all() or not torch.isfinite(bias).all()):
            raise ValueError(f'Invalid return-agent parameters in layer {index}; expected {previous} inputs.')
        previous = weight.shape[0]
        layers.append(nn.Linear(weight.shape[1], previous, dtype=torch.float32))
        if index != indices[-1]:
            layers.append(nn.ReLU())
    if previous != 1:
        raise ValueError('Return agent must output one estimated return per candidate.')
    model = nn.Sequential(*layers)
    model.load_state_dict(state, strict=True)
    return model.eval().requires_grad_(False)


def _object_in_robot_frame(pose):
    """Match the evaluator's raw-quaternion inverse/rotation, including 0.707 rounding."""
    position = torch.tensor(pose.position, dtype=torch.float32).view(1, 3)
    quaternion = torch.tensor(pose.orientation, dtype=torch.float32).view(1, 4)
    norm_sq = torch.sum(quaternion * quaternion, dim=-1, keepdim=True)
    if not torch.isfinite(norm_sq).all() or not (norm_sq > 0).all():
        raise ValueError(f'{pose.pose_id}: quaternion norm must be finite and nonzero.')
    inverse = torch.cat([quaternion[:, :1], -quaternion[:, 1:]], dim=-1) / norm_sq
    # Isaac Lab quat_apply(inverse, object_origin - robot_position).
    relative = -position
    xyz = inverse[:, 1:]
    t = xyz.cross(relative, dim=-1) * 2
    object_position = relative + inverse[:, :1]*t + xyz.cross(t, dim=-1)
    w, x, y, z = inverse.unbind(dim=1)
    yaw = torch.atan2(2*(w*z + x*y), 1 - 2*(y*y + z*z))
    return torch.cat([object_position[:, :2], yaw[:, None]], dim=1)


def _select_ranked_pose_idx(goal_object_poses, return_agent, poses):
    """Score each grasp for every goal and take the first maximum, as in the evaluator."""
    goals = torch.as_tensor(goal_object_poses, dtype=torch.float32)
    if goals.ndim != 2 or goals.shape[1] != 3 or not len(goals) or not torch.isfinite(goals).all():
        raise ValueError('Goal poses must be a nonempty finite [N, 3] array of x, y, yaw.')
    if not poses:
        raise ValueError('At least one candidate grasp is required.')
    # _goal_pose_local_frame with the initial object at the origin and identity
    # rotation: XY stays unchanged; yaw is obtained from the goal quaternion.
    half_yaw = goals[:, 2] / 2
    w, z = torch.cos(half_yaw), torch.sin(half_yaw)
    goal_yaw = torch.atan2(2*w*z, 1 - 2*z*z)
    goal_local = torch.cat([goals[:, :2], goal_yaw[:, None]], dim=1)
    scores = []
    with torch.inference_mode():
        for pose in poses:
            initial_object = _object_in_robot_frame(pose).repeat(len(goals), 1)
            # Exclude f1x, exactly as ARM_JOINT_NAMES_IN_ORDER[:-1] does.
            arm = torch.tensor(pose.joints[:-1], dtype=torch.float32).view(1, 6).repeat(len(goals), 1)
            inputs = torch.cat([initial_object, arm, goal_local], dim=1)
            if not torch.isfinite(inputs).all():
                raise ValueError(f'{pose.pose_id}: ranking inputs must be finite.')
            estimate = return_agent(inputs)
            if estimate.shape != (len(goals), 1) or not torch.isfinite(estimate).all():
                raise ValueError('Return agent must produce one finite score per goal.')
            scores.append(estimate)
        scores = torch.cat(scores, dim=1)
        best_pose_idx = torch.argmax(scores, dim=1)
    return best_pose_idx, scores


def build_parser():
    parser = argparse.ArgumentParser(description='Rank YAML grasps for each provided goal; no simulation or robot control.')
    parser.add_argument('--object-id', default='chair-articulated')
    parser.add_argument('--catalog', type=Path, default=ROOT / 'pre_grasping.yaml')
    parser.add_argument('--checkpoint', type=Path,
                        help='Distilled ranking checkpoint; default weights/<policy_folder>/model_7999.pt.')
    parser.add_argument('--show-scores', action='store_true', help='Also print every candidate estimated return.')
    return parser


def main(argv=None):
    args = build_parser().parse_args(argv)
    poses, folder = load_grasp_poses(args.catalog, args.object_id)
    checkpoint = args.checkpoint
    if checkpoint is None:
        if (not isinstance(folder, str) or not folder.strip() or folder in ('.', '..')
                or '/' in folder or '\\' in folder):
            raise ValueError('policy_folder must name one directory under weights.')
        checkpoint = ROOT / 'weights' / folder / 'model_7999.pt'
    model = load_return_agent(checkpoint)
    best, scores = _select_ranked_pose_idx(GOAL_OBJECT_POSES, model, poses)
    print(f'Ranking checkpoint: {checkpoint}')
    print(f'Object: {args.object_id}; candidates (0-based): '
          + ', '.join(f'{index}={pose.pose_id}' for index, pose in enumerate(poses)))
    print('Goals: [x metres, y metres, yaw radians] in the initial object frame.')
    for number, (goal, index) in enumerate(zip(GOAL_OBJECT_POSES, best.tolist(), strict=True), 1):
        line = (f'{number:02d}. goal={goal} -> grasp={poses[index].pose_id} '
                f'(index={index}, estimated_return={scores[number-1, index].item():.6f})')
        if args.show_scores:
            line += '; scores: ' + ', '.join(f'{pose.pose_id}={score:.6f}'
                                            for pose, score in zip(poses, scores[number-1].tolist(), strict=True))
        print(line)


if __name__ == '__main__':
    main()
