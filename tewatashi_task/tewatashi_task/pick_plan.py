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


def filter_candidates(rows, collision_check, log):
    valid = list(valid_candidates(rows))
    if not valid:
        return [], np.empty(0, dtype=bool)
    keep = np.asarray(collision_check(np.stack([c.grasp for c in valid])))
    if keep.dtype != np.bool_ or keep.shape != (len(valid),):
        raise ValueError("invalid collision mask")
    count = int(keep.sum())
    log(f"衝突フィルタ: 有効 {len(valid)} → KEEP {count}, DROP {len(valid) - count}")
    return valid, keep


def select_best(valid, keep):
    return max((c for c, ok in zip(valid, keep) if ok), key=lambda c: c.score, default=None)


def highest_score(rows, *, collision_check, log, show=None):
    valid, keep = filter_candidates(rows, collision_check, log)
    selected = select_best(valid, keep)
    if show is not None:
        show(valid, keep, selected)
    return selected


class PickPath:
    """One selected grasp, one initial joint vector, three dependent segments."""

    def __init__(self, candidate, start, tool_to_grasp):
        self.start = self.joints = start
        self.stages = candidate.stages(tool_to_grasp)
        self.paths = []
        approach, closing = candidate.angles()
        self.label = (f"#{candidate.index} score={candidate.score:.3f} "
                      f"approach={approach:.1f}° closing={closing:.1f}°")

    def append(self, stage, plan):
        index = len(self.paths)
        if index >= len(self.stages) or self.stages[index][0] != stage:
            raise ValueError(f"unexpected stage {stage}")
        _, planner, target = self.stages[index]
        try:
            end, path = plan(planner, self.joints, target)
        except ValueError as exc:
            raise ValueError(f"{self.label} {stage} NG ({exc})") from exc
        self.paths.append(path)
        self.joints = end


def plan_candidate(c, start, tool_to_grasp, plan, log):
    path = PickPath(c, start, tool_to_grasp)
    try:
        for stage, _, _ in path.stages:
            path.append(stage, plan)
    except ValueError as exc:
        log(str(exc))
        return None
    log(f"{path.label} pre/grasp/lift 計画OK（実行なし）")
    return path.paths
