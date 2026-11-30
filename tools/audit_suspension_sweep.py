"""Sweep independent rigid suspension closure and Jacobian conditioning offline."""

import csv
from dataclasses import dataclass
import hashlib
import json
import math
from pathlib import Path

import numpy as np
from scipy.optimize import root
from scipy.spatial.transform import Rotation


ROOT = Path(__file__).resolve().parents[1]
HARDPOINTS = ROOT / "config/hardpoints.csv"
REFERENCE = ROOT / "tests/fixtures/synthetic/knc.csv"
TOLERANCES = np.array([5e-5, 5e-5, 8e-6])


@dataclass
class Joint:
    base: int | None
    follower: int
    point: np.ndarray
    kind: str
    nominal_frame: np.ndarray
    rack: bool = False


def with_z(axis):
    axis = axis / np.linalg.norm(axis)
    normal = np.cross([0, 0, 1], axis)
    scale = np.linalg.norm(normal)
    angle = math.atan2(scale, axis[2])
    if scale < 1e-13:
        normal = np.array([1.0, 0.0, 0.0])
        scale = 1.0
    return Rotation.from_rotvec(angle * normal / scale).as_matrix()


class Corner:
    def __init__(self, points):
        self.points = points
        self.origins = np.array([points[name] for name in (
            "lower_front", "upper_front", "hub", "rocker_pivot", "tierod_inner", "pushrod_lower",
        )])
        self.joints = []
        for name, body in (("lower", 0), ("upper", 1)):
            front, rear = points[name + "_front"], points[name + "_rear"]
            self.joints.append(Joint(None, body, front, "hinge", with_z(front - rear)))
            self.joints.append(Joint(body, 2, points[name + "_ball"], "ball", np.eye(3)))
        self.joints.append(Joint(None, 3, points["rocker_pivot"], "hinge", with_z(np.array([1, 0, 0]))))
        for base, link, follower, a, b in (
            (None, 4, 2, "tierod_inner", "tierod_outer"),
            (0, 5, 3, "pushrod_lower", "rocker_push"),
        ):
            start, end = points[a], points[b]
            self.joints.append(Joint(base, link, start, "universal", with_z(end - start), rack=link == 4))
            self.joints.append(Joint(link, follower, end, "ball", np.eye(3)))

    def pose(self, x):
        coordinates = x.reshape(6, 6)
        return self.origins + coordinates[:, :3], Rotation.from_rotvec(coordinates[:, 3:]).as_matrix()

    def residual(self, x, bump, rack):
        origins, axes = self.pose(x)
        residual = []
        for joint in self.joints:
            if joint.base is None:
                point_a = joint.point + [0, rack if joint.rack else 0, 0]
                frame_a = joint.nominal_frame
            else:
                point_a = origins[joint.base] + axes[joint.base] @ (joint.point - self.origins[joint.base])
                frame_a = axes[joint.base] @ joint.nominal_frame
            b = joint.follower
            point_b = origins[b] + axes[b] @ (joint.point - self.origins[b])
            residual.extend(point_b - point_a)
            if joint.kind == "hinge":
                frame_b = axes[b] @ joint.nominal_frame
                residual.extend(frame_a[:, :2].T @ frame_b[:, 2])
            elif joint.kind == "universal":
                frame_b = axes[b] @ joint.nominal_frame
                residual.append(frame_a[:, 0] @ frame_b[:, 1])
        residual.append(origins[2, 2] - (self.points["hub"][2] + bump))
        return np.array(residual)

    def kinematics(self, x):
        origins, axes = self.pose(x)
        rotation = axes[2]
        anchor = self.points["shock_fixed"]
        shock = self.points["rocker_shock"]
        moved = origins[3] + axes[3] @ (shock - self.origins[3])
        stroke = np.linalg.norm(shock - anchor) - np.linalg.norm(moved - anchor)
        return np.array([-np.arcsin(rotation[2, 1]), np.arctan2(rotation[1, 0], rotation[0, 0]), stroke])


def jacobian(residual, x):
    step = 1e-6
    return np.column_stack([
        (residual(x + direction) - residual(x - direction)) / (2 * step)
        for direction in np.eye(len(x)) * step
    ])


def solve_pose(residual, prior):
    initial_error = residual(prior)
    if np.max(np.abs(initial_error)) <= 1e-13:
        return prior
    first_guess = prior - np.linalg.solve(jacobian(residual, prior), initial_error)
    return root(residual, first_guess, jac=lambda x: jacobian(residual, x), tol=1e-10).x


def sweep(points, rack_values, archived, side):
    corner = Corner(points)
    smallest = math.inf
    largest_condition = 0.0
    max_residual = 0.0
    comparison = []
    sample_count = 0
    rack_cursor = np.zeros(36)
    for rack in rack_values:
        def zero_bump(x):
            return corner.residual(x, 0, rack)

        rack_cursor = solve_pose(zero_bump, rack_cursor)
        for sign in (1, -1):
            cursor = rack_cursor
            for k in range(14):
                bump = sign * k * 0.005
                if sign == -1 and k == 0:
                    continue
                def residual(x):
                    return corner.residual(x, bump, rack)
                cursor = solve_pose(residual, cursor)
                error = float(np.max(np.abs(residual(cursor))))
                if error >= 1e-8:
                    raise ValueError(f"Suspension did not close at bump {bump:.4f}, rack {rack:.4f}: {error}")
                singular = np.linalg.svd(jacobian(residual, cursor), compute_uv=False)
                smallest = min(smallest, float(singular[-1]))
                largest_condition = max(largest_condition, float(singular[0] / singular[-1]))
                max_residual = max(max_residual, error)
                sample_count += 1
                if rack == 0:
                    expected = archived[round(bump, 6)] * [side, side, 1]
                    comparison.append(np.abs(corner.kinematics(cursor) - expected))
    worst = np.max(comparison, axis=0)
    if smallest <= 1e-6 or np.any(worst >= TOLERANCES):
        raise ValueError(f"Corner conditioning or K&C reference discrepancy: {smallest}, {worst}")
    return {"samples": sample_count, "min_singular_value": smallest, "max_jacobian_condition": largest_condition,
            "max_closure_residual": max_residual, "max_knc_error_camber_toe_travel": worst.tolist()}


def main():
    with HARDPOINTS.open(newline="", encoding="utf-8") as stream:
        points = [(row["axle"], row["point"], np.array([float(row[k]) for k in ("x_m", "y_m", "z_m")]))
                  for row in csv.DictReader(stream)]
    with REFERENCE.open(newline="", encoding="utf-8") as stream:
        samples = list(csv.DictReader(stream))
    results = {}
    for corner, axle, side in (("FL", "Front", 1), ("FR", "Front", -1), ("RL", "Rear", 1), ("RR", "Rear", -1)):
        point = {key: xyz * [1, side, 1] for label, key, xyz in points if label == axle}
        reference = {
            round(float(row["Bump_m"]), 6): np.array([float(row[key]) for key in ("Camber_rad", "Toe_rad", "DamperTravel_m")])
            for row in samples if row["Axle"] == axle
        }
        results[corner] = sweep(point, (0.0, -0.025, 0.025) if axle == "Front" else (0.0,), reference, side)
    report = {
        "method": "each corner has six rigid-body twists; position/axis constraints plus specified bump",
        "scale": "translation in m and rotation in rad with 1 m reference length; numerical diagnostic only",
        "limits": {"bump_m": [-0.065, 0.065], "bump_step_m": 0.005, "front_rack_m": [-0.025, 0.0, 0.025]},
        "reference": "archived native Gate A left-corner K&C data",
        "sha256": {str(path.relative_to(ROOT)).replace("\\", "/"): hashlib.sha256(path.read_bytes()).hexdigest()
                   for path in (HARDPOINTS, REFERENCE)},
        "corners": results,
    }
    print(json.dumps(report, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
