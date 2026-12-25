"""Geometry and top-score selection for stationary observations, independent of ROS."""
from dataclasses import dataclass

import numpy as np

from tewatashi_perception.grasp_utils import pose7_to_matrix


@dataclass
class Candidate:
    index: int
    score: float
    grasp: np.ndarray  # base_link <- GraspGenX gripper base

    def angles(self):
        """Approach from vertical down, closing axis from horizontal (degrees)."""
        return (np.degrees(np.arccos(np.clip(-self.grasp[2, 2], -1, 1))),
                np.degrees(np.arcsin(np.clip(abs(self.grasp[2, 0]), 0, 1))))

    def stages(self, tool_to_grasp):
        target = self.grasp @ np.linalg.inv(tool_to_grasp)
        pre, lift = target.copy(), target.copy()
        pre[:3, 3] -= 0.07 * self.grasp[:3, 2]
        lift[2, 3] += 0.10
        return (("pre", "PTP", pre), ("grasp", "LIN", target), ("lift", "LIN", lift))


def valid_candidates(rows):
    for index, (frame, score, pose) in enumerate(rows, 1):
        if frame != "base_link" or not np.isfinite([score, *pose]).all():
            continue
        if not 0.999 <= np.linalg.norm(pose[3:]) <= 1.001:
            continue
        yield Candidate(index, score, pose7_to_matrix(pose))


def highest_score(rows, *, collision_check, log, show=None):
    """Check geometry first. Keep original indices and break ties by input order."""
    valid = list(valid_candidates(rows))
    if not valid:
        return None
    keep = np.asarray(collision_check(np.stack([c.grasp for c in valid])))
    if keep.dtype != np.bool_ or keep.shape != (len(valid),):
        raise ValueError("invalid collision mask")
    survivors = [c for c, ok in zip(valid, keep) if ok]
    log(f"衝突フィルタ: 有効 {len(valid)} → KEEP {len(survivors)}, "
        f"DROP {len(valid) - len(survivors)}")
    selected = max(survivors, key=lambda c: c.score, default=None)
    if show is not None:
        show(valid, keep, selected)
    return selected


def plan_candidate(c, start, tool_to_grasp, plan, log):
    """plan returns (end joints, trajectory), or raises ValueError for infeasibility."""
    joints, paths = start, []
    approach, closing = c.angles()
    label = (f"#{c.index} score={c.score:.3f} "
             f"approach={approach:.1f}° closing={closing:.1f}°")
    for stage, planner, target in c.stages(tool_to_grasp):
        try:
            joints, trajectory = plan(planner, joints, target)
        except ValueError as exc:
            log(f"{label} {stage} NG ({exc})")
            return None
        paths.append(trajectory)
    log(f"{label} pre/grasp/lift 計画OK（実行なし）")
    return paths
