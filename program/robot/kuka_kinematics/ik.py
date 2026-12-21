"""IK facade for the KR 10 R1100-2 simulator.

The actual solver is the MIT-licensed visose/Robots spherical-wrist solver,
ported in ``robots_solver.py``. No controller-internal KUKA source is used.
"""

from __future__ import annotations

import math
from typing import List, Optional, Sequence

import numpy as np

from .robot import RobotModel
from .robots_solver import IKSolution, solve_robots_ik, solve_robots_ik_limit_violations


Array = np.ndarray


def solve_ik(
    model: RobotModel,
    target: Array,
    seed_deg: Optional[Sequence[float]] = None,
    include_numerical_fallback: bool = True,
) -> List[IKSolution]:
    """Return unique Robots solver branches sorted by distance to the seed."""

    # Kept for API compatibility. The platform intentionally uses one
    # traceable upstream analytical solver instead of mixing in a separate
    # numerical IK implementation.
    _ = include_numerical_fallback
    return solve_robots_ik(model, target, seed_deg)


def _alternate_wrist_seeds(
    model: RobotModel,
    seed_rad: Array,
) -> List[Array]:
    """Return same-pose seeds for the opposite wrist branch near A5 = 0."""

    lower = model.lower_rad
    upper = model.upper_rad
    output = []
    for offset in (math.pi, -math.pi):
        candidate = np.asarray(seed_rad, dtype=float).copy()
        candidate[3] = float(seed_rad[3]) + offset
        if not lower[3] - 1e-9 <= candidate[3] <= upper[3] + 1e-9:
            continue
        candidate[4] = -float(seed_rad[4])
        if not lower[4] - 1e-9 <= candidate[4] <= upper[4] + 1e-9:
            continue
        raw_a6 = float(seed_rad[5]) - offset
        minimum_turn = math.ceil(
            (float(lower[5]) - 1e-10 - raw_a6) / (2.0 * math.pi)
        )
        maximum_turn = math.floor(
            (float(upper[5]) + 1e-10 - raw_a6) / (2.0 * math.pi)
        )
        nearest_turn = round(
            (float(seed_rad[5]) - raw_a6) / (2.0 * math.pi)
        )
        turn = min(max(nearest_turn, minimum_turn), maximum_turn)
        candidate[5] = float(np.clip(
            raw_a6 + turn * 2.0 * math.pi,
            lower[5],
            upper[5],
        ))
        output.append(candidate)
    return output


def _same_joint_branch(first: Array, second: Array, tolerance_deg: float = 0.5) -> bool:
    difference = np.arctan2(
        np.sin(np.asarray(first) - np.asarray(second)),
        np.cos(np.asarray(first) - np.asarray(second)),
    )
    return float(np.max(np.abs(np.degrees(difference)))) <= tolerance_deg


def _circular_distance_deg(first: Array, second: Array) -> float:
    difference = np.arctan2(
        np.sin(np.asarray(first) - np.asarray(second)),
        np.cos(np.asarray(first) - np.asarray(second)),
    )
    return float(np.degrees(np.sum(np.abs(difference))))


def solve_ik_variants(
    model: RobotModel,
    target: Array,
    seed_deg: Optional[Sequence[float]] = None,
) -> List[IKSolution]:
    """Enumerate branches from both continuous wrist-branch seeds."""

    seed_rad = (
        model.demo_pose_rad()
        if seed_deg is None
        else np.radians(np.asarray(seed_deg, dtype=float))
    )
    if seed_rad.shape != (6,):
        raise ValueError("seed_deg must contain six values")
    solutions: List[IKSolution] = []
    for seed in (seed_rad, *_alternate_wrist_seeds(model, seed_rad)):
        for solution in solve_robots_ik(model, target, np.degrees(seed)):
            if any(
                _same_joint_branch(solution.q_rad, existing.q_rad)
                for existing in solutions
            ):
                continue
            solutions.append(solution)
    solutions.sort(
        key=lambda solution: _circular_distance_deg(
            solution.q_rad,
            seed_rad,
        )
    )
    return solutions


def solve_ik_limit_violations(
    model: RobotModel,
    target: Array,
    seed_deg: Optional[Sequence[float]] = None,
) -> List[IKSolution]:
    """Return geometrically matching branches that exceed joint limits."""
    return solve_robots_ik_limit_violations(model, target, seed_deg)
