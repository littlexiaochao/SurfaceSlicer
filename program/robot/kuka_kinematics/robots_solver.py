"""Python port of the MIT-licensed visose/Robots spherical-wrist IK.

Source:
    https://github.com/visose/Robots
    src/Robots/Kinematics/SphericalWristKinematics.cs
    src/Robots/Manufacturers/KUKA/Kuka.cs

Robots license: MIT, Copyright (c) 2015 Robots Authors.
The C# solver itself notes that it was adapted from:
    https://github.com/Jmeyer1292/opw_kinematics

This module keeps the solver structure and configuration branches close to
the upstream implementation. Geometry comes from KUKA's published
kr10_r1100_2 URDF (Apache-2.0).
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

from .geometry import rotation_vector_from_matrix, rpy_rad_to_matrix
from .robot import RobotModel


Array = np.ndarray
SINGLE_AXIS_CHANGE_PENALTY = 2.0


@dataclass
class IKSolution:
    q_rad: Array
    position_error_m: float
    orientation_error_deg: float
    distance_to_seed_deg: float
    configuration: str = ""
    warnings: Optional[List[str]] = None

    def payload(self) -> Dict[str, object]:
        return {
            "joints_deg": [round(float(value), 6) for value in np.degrees(self.q_rad)],
            "position_error_mm": round(self.position_error_m * 1000.0, 9),
            "orientation_error_deg": round(self.orientation_error_deg, 9),
            "distance_to_seed_deg": round(self.distance_to_seed_deg, 6),
            "configuration": self.configuration,
            "warnings": list(self.warnings or []),
        }


def _safe_acos(value: float) -> Tuple[float, bool]:
    if not math.isfinite(value) or value < -1.0 - 1e-12 or value > 1.0 + 1e-12:
        return 0.0, True
    return math.acos(float(np.clip(value, -1.0, 1.0))), False


def _wrap_pi(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


class SphericalWristKinematics:
    """Port of visose/Robots SphericalWristKinematics."""

    _START = np.asarray([0.0, math.pi / 2.0, math.pi / 2.0, 0.0, 0.0, math.pi])
    _SIGNS = np.asarray([1.0, -1.0, -1.0, 1.0, -1.0, 1.0])
    _ALPHA = np.radians([90.0, 0.0, 90.0, -90.0, 90.0, 0.0])

    def __init__(self, model: RobotModel) -> None:
        dh = model.dh_config
        if not dh:
            raise ValueError("Model does not define Robots/OPW-compatible DH parameters")
        alpha = np.radians(np.asarray(dh["alpha_deg"], dtype=float))
        if np.max(np.abs(np.arctan2(np.sin(alpha - self._ALPHA), np.cos(alpha - self._ALPHA)))) > 1e-10:
            raise ValueError("SphericalWristKinematics requires KUKA alpha pattern")
        self.model = model
        self.a = np.asarray(dh["a_m"], dtype=float)
        self.d = np.asarray(dh["d_m"], dtype=float)
        if self.a.shape != (6,) or self.d.shape != (6,):
            raise ValueError("DH a and d must contain six values")

    def solve_configuration(
        self,
        target_dh: Array,
        shoulder: bool,
        elbow: bool,
        wrist: bool,
    ) -> Tuple[Array, List[str]]:
        """Faithful port of Robots.SphericalWristKinematics.SolveConfiguration."""

        transform = np.asarray(target_dh, dtype=float)
        errors: List[str] = []
        unreachable = False
        singularity = False

        a1 = float(self.a[0])
        a2 = -float(self.a[2])
        c1 = float(self.d[0])
        c2 = float(self.a[1])
        c3 = float(self.d[3])
        c4 = float(self.d[5])
        b = -float(self.d[1])

        origin = transform[:3, 3]
        normal = transform[:3, 2]
        center = origin - c4 * normal
        nx1 = math.sqrt(max(0.0, float(center[0] ** 2 + center[1] ** 2 - b * b))) - a1

        tmp1 = math.atan2(float(center[1]), float(center[0]))
        tmp2 = math.atan2(b, nx1 + a1)
        joints = np.zeros(6, dtype=float)
        joints[0] = tmp1 - tmp2 if not shoulder else tmp1 + tmp2 - math.pi

        tmp3 = float(center[2] - c1)
        kappa2 = a2 * a2 + c3 * c3
        c2_squared = c2 * c2
        s1_squared = nx1 * nx1 + tmp3 * tmp3
        tmp4 = nx1 + 2.0 * a1
        s2_squared = tmp4 * tmp4 + tmp3 * tmp3

        if not shoulder:
            s1 = math.sqrt(max(0.0, s1_squared))
            denominator = 2.0 * s1 * c2
            tmp13, bad = _safe_acos(
                (s1_squared + c2_squared - kappa2) / denominator
                if abs(denominator) > 1e-15
                else float("nan")
            )
            unreachable = unreachable or bad
            tmp14 = math.atan2(nx1, float(center[2] - c1))
            joints[1] = -tmp13 + tmp14 if not elbow else tmp13 + tmp14
        else:
            s2 = math.sqrt(max(0.0, s2_squared))
            denominator = 2.0 * s2 * c2
            tmp15, bad = _safe_acos(
                (s2_squared + c2_squared - kappa2) / denominator
                if abs(denominator) > 1e-15
                else float("nan")
            )
            unreachable = unreachable or bad
            tmp16 = math.atan2(nx1 + 2.0 * a1, float(center[2] - c1))
            joints[1] = tmp15 - tmp16 if not elbow else -tmp15 - tmp16

        tmp9 = 2.0 * c2 * math.sqrt(kappa2)
        tmp10 = math.atan2(a2, c3)
        if not shoulder:
            tmp11, bad = _safe_acos((s1_squared - c2_squared - kappa2) / tmp9)
            unreachable = unreachable or bad
            joints[2] = tmp11 - tmp10 if not elbow else -tmp11 - tmp10
        else:
            tmp12, bad = _safe_acos((s2_squared - c2_squared - kappa2) / tmp9)
            unreachable = unreachable or bad
            joints[2] = -tmp12 - tmp10 if not elbow else tmp12 - tmp10

        sin_q1 = math.sin(joints[0])
        cos_q1 = math.cos(joints[0])
        s23 = math.sin(joints[1] + joints[2])
        c23 = math.cos(joints[1] + joints[2])
        rotation = transform[:3, :3]

        m = (
            rotation[0, 2] * s23 * cos_q1
            + rotation[1, 2] * s23 * sin_q1
            + rotation[2, 2] * c23
        )
        wrist_x = (
            rotation[0, 2] * c23 * cos_q1
            + rotation[1, 2] * c23 * sin_q1
            - rotation[2, 2] * s23
        )
        wrist_y = rotation[1, 2] * cos_q1 - rotation[0, 2] * sin_q1
        joints[4] = math.atan2(math.hypot(wrist_x, wrist_y), m)
        if wrist:
            joints[4] = -joints[4]

        if min(abs(joints[4]), abs(math.pi - abs(joints[4]))) < 1.24e-2:
            singularity = True
            joints[3] = 0.0
            x_axis = rotation[:, 0]
            col1 = np.asarray([-sin_q1, cos_q1, 0.0])
            col2 = rotation[:, 2]
            col0 = np.cross(col1, col2)
            rotation_columns = np.column_stack((col0, col1, col2))
            x_axis_in_wrist = rotation_columns.T @ x_axis
            joints[5] = math.atan2(float(x_axis_in_wrist[1]), float(x_axis_in_wrist[0]))
        else:
            joints[3] = math.atan2(wrist_y, wrist_x)
            j5_iy = (
                rotation[0, 1] * s23 * cos_q1
                + rotation[1, 1] * s23 * sin_q1
                + rotation[2, 1] * c23
            )
            j5_ix = (
                -rotation[0, 0] * s23 * cos_q1
                - rotation[1, 0] * s23 * sin_q1
                - rotation[2, 0] * c23
            )
            joints[5] = math.atan2(j5_iy, j5_ix)

        if wrist:
            joints[3] += math.pi
            joints[5] -= math.pi

        for index in range(6):
            joints[index] = self._SIGNS[index] * joints[index] + self._START[index]
            joints[index] = _wrap_pi(float(joints[index]))
            if not math.isfinite(float(joints[index])):
                joints[index] = 0.0
                unreachable = True

        if unreachable:
            errors.append("Target out of reach.")
        if singularity:
            errors.append("Target near singularity.")
        return joints, errors


def target_tool0_to_dh(model: RobotModel, target_tool0: Array) -> Array:
    """Convert a tool0 pose to the standard-DH end frame used by Robots."""

    conversion = model.kuka_conversion
    rpy = conversion.get("dh_to_tool0_rotation_rpy_rad") or [0.0, 0.0, math.pi]
    dh_to_tool = rpy_rad_to_matrix(float(rpy[0]), float(rpy[1]), float(rpy[2]))
    return np.asarray(target_tool0, dtype=float) @ np.linalg.inv(dh_to_tool)


def dh_to_kuka_rad(model: RobotModel, q_dh_rad: Sequence[float]) -> Array:
    conversion = model.kuka_conversion
    offset = np.asarray(
        conversion.get("external_zero_to_dh_offset_rad") or [0, 0, math.pi / 2, 0, 0, 0],
        dtype=float,
    )
    signs = np.asarray(
        conversion.get("external_to_dh_sign") or [-1, -1, -1, -1, -1, -1], dtype=float
    )
    return (np.asarray(q_dh_rad, dtype=float) - offset) / signs


def _wrapped_kuka_candidates(model: RobotModel, q_rad: Array) -> List[Array]:
    per_joint: List[List[float]] = []
    for index, angle in enumerate(q_rad):
        candidates: List[float] = []
        for turn in range(-3, 4):
            value = float(angle) + turn * 2.0 * math.pi
            if (
                model.lower_rad[index] - 1e-10
                <= value
                <= model.upper_rad[index] + 1e-10
            ):
                candidates.append(
                    float(np.clip(value, model.lower_rad[index], model.upper_rad[index]))
                )
        if not candidates:
            return []
        per_joint.append(candidates)

    output: List[Array] = []
    for q0 in per_joint[0]:
        for q1 in per_joint[1]:
            for q2 in per_joint[2]:
                for q3 in per_joint[3]:
                    for q4 in per_joint[4]:
                        for q5 in per_joint[5]:
                            output.append(np.asarray([q0, q1, q2, q3, q4, q5]))
    return output


def _nearest_unbounded_kuka(model: RobotModel, q_rad: Array, seed_rad: Array) -> Array:
    """Pick the nearest 2-pi turn per joint without enforcing joint limits."""
    del model
    nearest = []
    for angle, seed in zip(q_rad, seed_rad):
        base = float(angle)
        nearest.append(min(
            (base + turn * 2.0 * math.pi for turn in range(-8, 9)),
            key=lambda value: abs(value - float(seed)),
        ))
    return np.asarray(nearest, dtype=float)


def solve_robots_ik_limit_violations(
    model: RobotModel,
    target_tool0: Array,
    seed_deg: Optional[Sequence[float]] = None,
) -> List[IKSolution]:
    """Find geometrically valid IK branches that require out-of-range joints."""
    target_tool0 = np.asarray(target_tool0, dtype=float)
    if target_tool0.shape != (4, 4):
        raise ValueError("Target must be a 4x4 homogeneous transform")
    seed_rad = (
        model.demo_pose_rad()
        if seed_deg is None
        else np.radians(np.asarray(seed_deg, dtype=float))
    )
    if seed_rad.shape != (6,):
        raise ValueError("seed_deg must contain six values")

    solver = SphericalWristKinematics(model)
    target_dh = target_tool0_to_dh(model, target_tool0)
    position_tolerance = float(model.solver_config.get("position_tolerance_m", 5e-5))
    orientation_tolerance_deg = float(
        model.solver_config.get("orientation_tolerance_deg", 0.01)
    )
    candidates = []
    for shoulder in (False, True):
        for elbow in (False, True):
            for wrist in (False, True):
                q_dh, _ = solver.solve_configuration(target_dh, shoulder, elbow, wrist)
                q_base = dh_to_kuka_rad(model, q_dh)
                q_unbounded = _nearest_unbounded_kuka(model, q_base, seed_rad)
                if model.within_limits(q_unbounded, tolerance_rad=1e-8):
                    continue
                final_pose = model.forward(q_unbounded).flange_matrix
                position_error = float(
                    np.linalg.norm(target_tool0[:3, 3] - final_pose[:3, 3])
                )
                orientation_error_deg = float(
                    np.degrees(
                        np.linalg.norm(
                            rotation_vector_from_matrix(
                                target_tool0[:3, :3] @ final_pose[:3, :3].T
                            )
                        )
                    )
                )
                if (
                    position_error <= position_tolerance
                    and orientation_error_deg <= orientation_tolerance_deg
                ):
                    candidates.append(IKSolution(
                        q_rad=q_unbounded,
                        position_error_m=position_error,
                        orientation_error_deg=orientation_error_deg,
                        distance_to_seed_deg=_distance_deg(q_unbounded, seed_rad),
                        configuration="{}{}{}".format(
                            "S" if shoulder else "s",
                            "E" if elbow else "e",
                            "W" if wrist else "w",
                        ),
                        warnings=["Joint limit exceeded."],
                    ))
    candidates = _dedupe(model, candidates)
    candidates.sort(key=lambda item: item.distance_to_seed_deg)
    return candidates


def _distance_deg(a: Array, b: Array) -> float:
    return float(np.degrees(np.sum(np.abs(np.asarray(a) - np.asarray(b)))))


def _selection_score_deg(a: Array, b: Array) -> float:
    """Prefer smooth branches while penalizing one-axis concentration."""

    difference = np.abs(np.asarray(a, dtype=float) - np.asarray(b, dtype=float))
    total_change = np.sum(difference)
    maximum_change = np.max(difference)
    return float(np.degrees(
        total_change + SINGLE_AXIS_CHANGE_PENALTY * maximum_change
    ))


def _circular_max_difference_deg(a: Array, b: Array) -> float:
    difference = np.arctan2(np.sin(a - b), np.cos(a - b))
    return float(np.degrees(np.max(np.abs(difference))))


def _dedupe(model: RobotModel, solutions: List[IKSolution]) -> List[IKSolution]:
    tolerance = float(model.solver_config.get("dedupe_tolerance_deg", 0.1))
    groups: List[List[IKSolution]] = []
    for solution in solutions:
        for group in groups:
            if _circular_max_difference_deg(solution.q_rad, group[0].q_rad) <= tolerance:
                group.append(solution)
                break
        else:
            groups.append([solution])
    return [min(group, key=lambda item: item.distance_to_seed_deg) for group in groups]


def _continuity_fix_singular(
    model: RobotModel,
    q_kuka: Array,
    seed_rad: Array,
) -> Array:
    """Resolve the free A4/A6 combination at an A5 wrist singularity."""

    if abs(float(q_kuka[4])) > 0.02:
        return q_kuka
    angle_sum = float(q_kuka[3] + q_kuka[5])
    q4_candidates = [
        float(np.clip(seed_rad[3], model.lower_rad[3], model.upper_rad[3])),
        float(q_kuka[3]),
    ]
    q4_candidates.extend(
        _wrapped_kuka_candidates(
            model,
            np.asarray([q_kuka[0], q_kuka[1], q_kuka[2], q_kuka[3], q_kuka[4], q_kuka[5]]),
        )
    )
    best = q_kuka
    best_score = _selection_score_deg(q_kuka, seed_rad)
    for candidate in q4_candidates:
        q4 = float(candidate[3] if isinstance(candidate, np.ndarray) else candidate)
        for q6_turn in range(-3, 4):
            q6 = angle_sum - q4 + q6_turn * 2.0 * math.pi
            if model.lower_rad[5] - 1e-10 <= q6 <= model.upper_rad[5] + 1e-10:
                q = q_kuka.copy()
                q[3] = q4
                q[5] = float(np.clip(q6, model.lower_rad[5], model.upper_rad[5]))
                score = _selection_score_deg(q, seed_rad)
                if score < best_score:
                    best = q
                    best_score = score
    return best


def solve_robots_ik(
    model: RobotModel,
    target_tool0: Array,
    seed_deg: Optional[Sequence[float]] = None,
) -> List[IKSolution]:
    """Solve IK using the ported Robots spherical-wrist solver."""

    target_tool0 = np.asarray(target_tool0, dtype=float)
    if target_tool0.shape != (4, 4):
        raise ValueError("Target must be a 4x4 homogeneous transform")
    if seed_deg is None:
        seed_rad = model.demo_pose_rad()
    else:
        seed_rad = np.radians(np.asarray(seed_deg, dtype=float))
    if seed_rad.shape != (6,):
        raise ValueError("seed_deg must contain six values")

    solver = SphericalWristKinematics(model)
    target_dh = target_tool0_to_dh(model, target_tool0)
    position_tolerance = float(model.solver_config.get("position_tolerance_m", 5e-5))
    orientation_tolerance_deg = float(
        model.solver_config.get("orientation_tolerance_deg", 0.01)
    )

    raw: List[IKSolution] = []
    for shoulder in (False, True):
        for elbow in (False, True):
            for wrist in (False, True):
                q_dh, errors = solver.solve_configuration(
                    target_dh, shoulder, elbow, wrist
                )
                q_kuka_base = dh_to_kuka_rad(model, q_dh)
                candidates = _wrapped_kuka_candidates(model, q_kuka_base)
                if not candidates:
                    continue
                q_kuka = min(candidates, key=lambda item: _distance_deg(item, seed_rad))
                if "Target near singularity." in errors:
                    q_kuka = _continuity_fix_singular(model, q_kuka, seed_rad)

                final_pose = model.forward(q_kuka).flange_matrix
                position_error = float(
                    np.linalg.norm(target_tool0[:3, 3] - final_pose[:3, 3])
                )
                orientation_error_deg = float(
                    np.degrees(
                        np.linalg.norm(
                            rotation_vector_from_matrix(
                                target_tool0[:3, :3] @ final_pose[:3, :3].T
                            )
                        )
                    )
                )
                # The upstream solver deliberately sets A4 to zero near a
                # wrist singularity. A short exact-chain DLS correction is
                # applied only as post-processing when the returned finite
                # branch does not yet meet the configured tolerance.
                if (
                    "Target near singularity." in errors
                    and (
                        position_error > position_tolerance
                        or orientation_error_deg > orientation_tolerance_deg
                    )
                ):
                    refined_q, refined_position, refined_orientation = model.refine(
                        q_kuka,
                        target_tool0,
                        max_iterations=40,
                        damping=0.005,
                    )
                    refined_pose = model.forward(refined_q).flange_matrix
                    refined_position = float(
                        np.linalg.norm(target_tool0[:3, 3] - refined_pose[:3, 3])
                    )
                    refined_orientation = float(
                        np.degrees(
                            np.linalg.norm(
                                rotation_vector_from_matrix(
                                    target_tool0[:3, :3] @ refined_pose[:3, :3].T
                                )
                            )
                        )
                    )
                    if (
                        refined_position <= position_error
                        and refined_orientation <= orientation_error_deg
                    ):
                        q_kuka = refined_q
                        position_error = refined_position
                        orientation_error_deg = refined_orientation
                if (
                    position_error <= position_tolerance
                    and orientation_error_deg <= orientation_tolerance_deg
                ):
                    configuration = "{}{}{}".format(
                        "S" if shoulder else "s",
                        "E" if elbow else "e",
                        "W" if wrist else "w",
                    )
                    raw.append(
                        IKSolution(
                            q_rad=q_kuka,
                            position_error_m=position_error,
                            orientation_error_deg=orientation_error_deg,
                            distance_to_seed_deg=_distance_deg(q_kuka, seed_rad),
                            configuration=configuration,
                            warnings=errors,
                        )
                    )

    solutions = _dedupe(model, raw)
    solutions.sort(key=lambda item: _selection_score_deg(item.q_rad, seed_rad))
    return solutions
