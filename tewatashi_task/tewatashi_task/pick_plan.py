"""Geometry and top-score selection for stationary replay, independent of ROS."""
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


def highest_score(rows):
    """Select one valid GraspGenX pose. Input order breaks exact ties."""
    best = None
    for index, (frame, score, pose) in enumerate(rows, 1):
        if frame != "base_link" or not np.isfinite([score, *pose]).all():
            continue
        if not 0.999 <= np.linalg.norm(pose[3:]) <= 1.001:
            continue
        if best is None or score > best.score:
            best = Candidate(index, score, pose7_to_matrix(pose))
    return best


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
