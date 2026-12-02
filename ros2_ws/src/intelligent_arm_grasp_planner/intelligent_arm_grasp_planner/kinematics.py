"""Reference FK and geometric Jacobian for the primitive arm URDF.

The chain is Z-Y-Y-X-Y-X with X-axis link offsets matching the URDF joint origins.
This module is a mathematical reference, not MoveIt's state solver or a safety function.
"""
from __future__ import annotations
from dataclasses import dataclass
import math
import numpy as np

JOINT_LOWER = np.array([-math.pi, -2.7, -2.8, -math.pi, -2.8, -math.pi])
JOINT_UPPER = np.array([ math.pi,  2.7,  2.8,  math.pi,  2.8,  math.pi])
ORIGIN_OFFSETS = ((0, 0, 0.16), (0.30, 0, 0), (0.27, 0, 0), (0.12, 0, 0), (0.10, 0, 0), (0.08, 0, 0))
AXES = ((0, 0, 1), (0, 1, 0), (0, 1, 0), (1, 0, 0), (0, 1, 0), (1, 0, 0))


def _rotation(axis: np.ndarray, angle: float) -> np.ndarray:
    x, y, z = axis / np.linalg.norm(axis)
    c, s, v = math.cos(angle), math.sin(angle), 1.0 - math.cos(angle)
    return np.array([[x*x*v+c, x*y*v-z*s, x*z*v+y*s], [y*x*v+z*s, y*y*v+c, y*z*v-x*s], [z*x*v-y*s, z*y*v+x*s, z*z*v+c]])


@dataclass(frozen=True)
class WorkspaceEstimate:
    max_reach_m: float
    min_reach_m: float


class SixDofKinematics:
    """Forward kinematics, geometric Jacobian and diagnostic utilities."""
    def __init__(self) -> None:
        self.lower, self.upper = JOINT_LOWER.copy(), JOINT_UPPER.copy()

    def transforms(self, q: np.ndarray) -> list[np.ndarray]:
        q = np.asarray(q, dtype=float).reshape(6)
        t = np.eye(4)
        output = [t.copy()]
        for i, (origin, axis) in enumerate(zip(ORIGIN_OFFSETS, AXES, strict=True)):
            t[:3, 3] += t[:3, :3] @ np.asarray(origin, dtype=float)
            t[:3, :3] = t[:3, :3] @ _rotation(np.asarray(axis, dtype=float), float(q[i]))
            output.append(t.copy())
        return output

    def fk(self, q: np.ndarray) -> np.ndarray:
        return self.transforms(q)[-1]

    def jacobian(self, q: np.ndarray) -> np.ndarray:
        q = np.asarray(q, dtype=float).reshape(6)
        t = np.eye(4)
        origins, axes = [], []
        for i, (origin, axis) in enumerate(zip(ORIGIN_OFFSETS, AXES, strict=True)):
            t[:3, 3] += t[:3, :3] @ np.asarray(origin, dtype=float)
            origins.append(t[:3, 3].copy())
            axes.append(t[:3, :3] @ np.asarray(axis, dtype=float))
            t[:3, :3] = t[:3, :3] @ _rotation(np.asarray(axis, dtype=float), float(q[i]))
        end = t[:3, 3]
        j = np.zeros((6, 6))
        for i, (origin, axis) in enumerate(zip(origins, axes, strict=True)):
            j[:3, i] = np.cross(axis, end - origin)
            j[3:, i] = axis
        return j

    def numerical_position_jacobian(self, q: np.ndarray, epsilon: float = 1e-7) -> np.ndarray:
        q = np.asarray(q, dtype=float).reshape(6)
        j, p = np.zeros((3, 6)), self.fk(q)[:3, 3]
        for i in range(6):
            delta = np.zeros(6); delta[i] = epsilon
            j[:, i] = (self.fk(q + delta)[:3, 3] - p) / epsilon
        return j

    def singularity_condition(self, q: np.ndarray) -> float:
        singular_values = np.linalg.svd(self.jacobian(q), compute_uv=False)
        return math.inf if singular_values[-1] <= 1e-12 else float(singular_values[0] / singular_values[-1])

    def is_singular(self, q: np.ndarray, condition_limit: float = 1e4) -> bool:
        return self.singularity_condition(q) >= condition_limit

    def workspace_estimate(self) -> WorkspaceEstimate:
        reach = sum(float(np.linalg.norm(offset)) for offset in ORIGIN_OFFSETS)
        return WorkspaceEstimate(max_reach_m=reach, min_reach_m=0.0)


def rotation_matrix_to_quaternion(rotation: np.ndarray) -> np.ndarray:
    """Return normalized quaternion as [x, y, z, w]."""
    r = np.asarray(rotation, dtype=float).reshape(3, 3)
    trace = float(np.trace(r))
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        q = np.array([(r[2,1]-r[1,2])/s, (r[0,2]-r[2,0])/s, (r[1,0]-r[0,1])/s, 0.25*s])
    else:
        i = int(np.argmax(np.diag(r)))
        if i == 0:
            s = math.sqrt(1+r[0,0]-r[1,1]-r[2,2])*2
            q = np.array([0.25*s,(r[0,1]+r[1,0])/s,(r[0,2]+r[2,0])/s,(r[2,1]-r[1,2])/s])
        elif i == 1:
            s = math.sqrt(1+r[1,1]-r[0,0]-r[2,2])*2
            q = np.array([(r[0,1]+r[1,0])/s,0.25*s,(r[1,2]+r[2,1])/s,(r[0,2]-r[2,0])/s])
        else:
            s = math.sqrt(1+r[2,2]-r[0,0]-r[1,1])*2
            q = np.array([(r[0,2]+r[2,0])/s,(r[1,2]+r[2,1])/s,0.25*s,(r[1,0]-r[0,1])/s])
    return q / np.linalg.norm(q)
