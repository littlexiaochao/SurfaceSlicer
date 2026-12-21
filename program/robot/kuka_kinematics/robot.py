"""Serial-chain forward kinematics and exact-model refinement."""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np

from .geometry import (
    rotation_about_axis,
    rotation_vector_from_matrix,
    rpy_rad_to_matrix,
    translation,
)


Array = np.ndarray


@dataclass(frozen=True)
class JointSpec:
    name: str
    origin_xyz_m: Array
    origin_rpy_rad: Array
    axis: Array
    lower_deg: float
    upper_deg: float
    max_velocity_deg_s: float

    @property
    def lower_rad(self) -> float:
        return math.radians(self.lower_deg)

    @property
    def upper_rad(self) -> float:
        return math.radians(self.upper_deg)


@dataclass
class KinematicsResult:
    flange_matrix: Array
    joint_positions_m: List[Array]
    joint_axes: List[Array]
    transforms: List[Array]


class RobotModel:
    def __init__(
        self,
        name: str,
        joints: Sequence[JointSpec],
        demo_pose_deg: Sequence[float],
        provenance: Optional[Dict[str, Any]] = None,
        solver_config: Optional[Dict[str, Any]] = None,
        coordinate_system: Optional[Dict[str, Any]] = None,
        tool_transform_xyz_m: Optional[Sequence[float]] = None,
        tool_transform_rpy_rad: Optional[Sequence[float]] = None,
        visuals: Optional[List[Dict[str, Any]]] = None,
        dh_config: Optional[Dict[str, Any]] = None,
        kuka_conversion: Optional[Dict[str, Any]] = None,
    ) -> None:
        self.name = name
        self.joints = list(joints)
        self.demo_pose_deg = np.asarray(demo_pose_deg, dtype=float)
        self.provenance = provenance or {}
        self.solver_config = solver_config or {}
        self.coordinate_system = coordinate_system or {}
        self.tool_transform_xyz_m = np.asarray(
            tool_transform_xyz_m or [0.0, 0.0, 0.0], dtype=float
        )
        self.tool_transform_rpy_rad = np.asarray(
            tool_transform_rpy_rad or [0.0, 0.0, 0.0], dtype=float
        )
        self.visuals = list(visuals or [])
        self.dh_config = dh_config or {}
        self.kuka_conversion = kuka_conversion or {}
        if len(self.joints) != 6:
            raise ValueError("KR10 simulator expects exactly six revolute joints")

        self.lower_rad = np.asarray([joint.lower_rad for joint in self.joints], dtype=float)
        self.upper_rad = np.asarray([joint.upper_rad for joint in self.joints], dtype=float)
        self.lower_deg = np.asarray([joint.lower_deg for joint in self.joints], dtype=float)
        self.upper_deg = np.asarray([joint.upper_deg for joint in self.joints], dtype=float)
        self.max_velocity_deg_s = np.asarray(
            [joint.max_velocity_deg_s for joint in self.joints], dtype=float
        )

    @classmethod
    def from_json(cls, path: Path) -> "RobotModel":
        data = json.loads(Path(path).read_text(encoding="utf-8"))
        joints = [
            JointSpec(
                name=item["name"],
                origin_xyz_m=np.asarray(item["origin_xyz_m"], dtype=float),
                origin_rpy_rad=np.asarray(item["origin_rpy_rad"], dtype=float),
                axis=np.asarray(item["axis"], dtype=float),
                lower_deg=float(item["lower_deg"]),
                upper_deg=float(item["upper_deg"]),
                max_velocity_deg_s=float(item["max_velocity_deg_s"]),
            )
            for item in (data.get("kinematic_chain") or data["joints"])
        ]
        tool = data.get("tool_transform") or {}
        return cls(
            name=data["name"],
            joints=joints,
            demo_pose_deg=data["demo_pose_deg"],
            provenance=data.get("provenance"),
            solver_config=data.get("solver"),
            coordinate_system=data.get("coordinate_system"),
            tool_transform_xyz_m=tool.get("origin_xyz_m"),
            tool_transform_rpy_rad=tool.get("origin_rpy_rad"),
            visuals=data.get("visuals"),
            dh_config=data.get("dh"),
            kuka_conversion=data.get("kuka_conversion"),
        )

    def _validate_q(self, q_rad: Sequence[float]) -> Array:
        q = np.asarray(q_rad, dtype=float)
        if q.shape != (6,):
            raise ValueError("Expected six joint angles")
        if not np.all(np.isfinite(q)):
            raise ValueError("Joint angles must be finite")
        return q

    def forward(self, q_rad: Sequence[float]) -> KinematicsResult:
        q = self._validate_q(q_rad)
        transform = np.eye(4, dtype=float)
        joint_positions: List[Array] = []
        joint_axes: List[Array] = []
        transforms: List[Array] = [transform.copy()]

        for joint, angle in zip(self.joints, q):
            origin = translation(joint.origin_xyz_m) @ rpy_rad_to_matrix(
                *joint.origin_rpy_rad
            )
            frame_without_rotation = transform @ origin
            axis_base = frame_without_rotation[:3, :3] @ joint.axis
            axis_norm = float(np.linalg.norm(axis_base))
            if axis_norm > 0.0:
                axis_base = axis_base / axis_norm
            joint_positions.append(frame_without_rotation[:3, 3].copy())
            joint_axes.append(axis_base.copy())
            transform = frame_without_rotation @ rotation_about_axis(joint.axis, float(angle))
            transforms.append(transform.copy())

        # Apply the fixed link_6 -> tool0 transform. The result is the KUKA
        # reference tool frame used by the API and inverse-kinematics target.
        tool_transform = translation(self.tool_transform_xyz_m) @ rpy_rad_to_matrix(
            *self.tool_transform_rpy_rad
        )
        transform = transform @ tool_transform

        return KinematicsResult(
            flange_matrix=transform,
            joint_positions_m=joint_positions,
            joint_axes=joint_axes,
            transforms=transforms,
        )

    def jacobian(self, q_rad: Sequence[float]) -> Array:
        result = self.forward(q_rad)
        end_effector = result.flange_matrix[:3, 3]
        jacobian = np.zeros((6, 6), dtype=float)
        for index, (position, axis) in enumerate(
            zip(result.joint_positions_m, result.joint_axes)
        ):
            jacobian[:3, index] = np.cross(axis, end_effector - position)
            jacobian[3:, index] = axis
        return jacobian

    def pose_errors(self, target: Array, current: Array) -> Tuple[Array, Array]:
        position_error = np.asarray(target, dtype=float)[:3, 3] - np.asarray(current)[:3, 3]
        orientation_error = rotation_vector_from_matrix(
            np.asarray(target)[:3, :3] @ np.asarray(current)[:3, :3].T
        )
        return position_error, orientation_error

    def refine(
        self,
        seed_rad: Sequence[float],
        target: Array,
        max_iterations: int = 80,
        damping: float = 1e-4,
        max_step_rad: float = 0.25,
    ) -> Tuple[Array, float, float]:
        """Refine an IK seed on the exact URDF-derived chain."""

        target = np.asarray(target, dtype=float)
        q = np.clip(self._validate_q(seed_rad), self.lower_rad, self.upper_rad)

        for _ in range(max_iterations):
            current = self.forward(q).flange_matrix
            position_error, orientation_error = self.pose_errors(target, current)
            error = np.concatenate([position_error, orientation_error])
            if (
                float(np.linalg.norm(position_error)) < 1e-8
                and float(np.linalg.norm(orientation_error)) < 1e-8
            ):
                break

            jacobian = self.jacobian(q)
            matrix = jacobian @ jacobian.T + (damping * damping) * np.eye(6)
            try:
                delta = jacobian.T @ np.linalg.solve(matrix, error)
            except np.linalg.LinAlgError:
                delta = jacobian.T @ np.linalg.pinv(matrix) @ error

            step_norm = float(np.linalg.norm(delta))
            if step_norm > max_step_rad:
                delta *= max_step_rad / step_norm
            q = np.clip(q + delta, self.lower_rad, self.upper_rad)

        final_pose = self.forward(q).flange_matrix
        position_error, orientation_error = self.pose_errors(target, final_pose)
        return (
            q,
            float(np.linalg.norm(position_error)),
            float(np.degrees(np.linalg.norm(orientation_error))),
        )

    def limits_payload(self) -> List[Dict[str, Any]]:
        return [
            {
                "name": joint.name,
                "lower_deg": joint.lower_deg,
                "upper_deg": joint.upper_deg,
                "max_velocity_deg_s": joint.max_velocity_deg_s,
            }
            for joint in self.joints
        ]

    def demo_pose_rad(self) -> Array:
        return np.radians(self.demo_pose_deg)

    def within_limits(self, q_rad: Sequence[float], tolerance_rad: float = 1e-9) -> bool:
        q = np.asarray(q_rad, dtype=float)
        return bool(
            np.all(q >= self.lower_rad - tolerance_rad)
            and np.all(q <= self.upper_rad + tolerance_rad)
        )

    def joint_limit_violations(self, q_deg: Sequence[float], tolerance_deg: float = 1e-6) -> List[Dict[str, float]]:
        q = np.asarray(q_deg, dtype=float)
        if q.shape != (6,):
            raise ValueError("Expected six joint angles")
        violations = []
        for index, angle in enumerate(q):
            lower = float(self.lower_deg[index])
            upper = float(self.upper_deg[index])
            if angle < lower - tolerance_deg:
                excess = lower - float(angle)
            elif angle > upper + tolerance_deg:
                excess = float(angle) - upper
            else:
                continue
            violations.append({
                'joint': f'A{index + 1}',
                'joint_name': self.joints[index].name,
                'angle_deg': round(float(angle), 6),
                'lower_deg': round(lower, 6),
                'upper_deg': round(upper, 6),
                'excess_deg': round(float(excess), 6),
            })
        return violations
