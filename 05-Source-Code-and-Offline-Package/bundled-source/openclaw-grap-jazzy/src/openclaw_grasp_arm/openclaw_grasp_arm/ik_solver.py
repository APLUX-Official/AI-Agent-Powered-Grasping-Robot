"""Pinocchio + SciPy 逆运动学，并用同一 URDF 做正运动学复核。"""

import numpy as np
import pinocchio as pin
from scipy.optimize import minimize


class IKSolver:
    """将视觉给出的 tool_link 位姿转换为 6 个关节角。"""

    def __init__(self, urdf_path, lower_limits, upper_limits):
        self.model = pin.buildModelFromUrdf(urdf_path)
        self.data = self.model.createData()
        # 同时遵守 SDK 配置与 URDF，取两者更严格的交集。
        self.lower = np.maximum(
            np.asarray(lower_limits, dtype=float), self.model.lowerPositionLimit
        )
        self.upper = np.minimum(
            np.asarray(upper_limits, dtype=float), self.model.upperPositionLimit
        )
        if np.any(self.lower > self.upper):
            raise ValueError("SDK 与 URDF 的关节限位没有有效交集")
        self.ee_frame_id = self.model.getFrameId("tool_link")
        if self.ee_frame_id >= len(self.model.frames):
            raise RuntimeError("URDF 中未找到 tool_link frame")
        self.q_init = np.clip(np.array([0.0, 0.5, 0.5, 0.0, 0.0, 0.0]), self.lower, self.upper)

    def _frame(self, q):
        pin.forwardKinematics(self.model, self.data, q)
        pin.updateFramePlacements(self.model, self.data)
        return self.data.oMf[self.ee_frame_id]

    def gravity_torque(self, joints):
        return pin.computeGeneralizedGravity(self.model, self.data, joints)

    def tool_pose(self, joints):
        """Return the current tool_link transform from the same URDF as MoveIt."""
        return self._frame(joints).homogeneous.copy()

    def _cost(self, q, target):
        actual = self._frame(q)
        position_error = actual.translation - target[:3, 3]
        rotation_error = pin.log3(actual.rotation.T @ target[:3, :3])
        return float(
            position_error @ position_error
            + 0.5 * (rotation_error @ rotation_error)
            + 0.0001 * (q @ q)
        )

    def solve(self, target, initial_guess=None):
        target = np.asarray(target, dtype=float)
        if target.shape != (4, 4):
            raise ValueError("抓取位姿必须是 4x4 矩阵")
        seed = self.q_init if initial_guess is None else np.clip(
            np.asarray(initial_guess, dtype=float), self.lower, self.upper
        )
        result = minimize(
            lambda q: self._cost(q, target),
            seed,
            method="SLSQP",
            bounds=list(zip(self.lower, self.upper)),
            options={"maxiter": 200, "ftol": 1e-9, "disp": False},
        )
        if not result.success and result.fun >= 1e-2:
            return None
        candidate = np.asarray(result.x)
        if np.any(candidate < self.lower) or np.any(candidate > self.upper):
            return None
        self.q_init = candidate
        return candidate

    def verify(self, joints, target, position_limit_m=0.010, angle_limit_deg=5.0):
        """发送真机前复核 IK 结果，避免近似解悄悄偏离目标。"""
        actual = self._frame(np.asarray(joints, dtype=float))
        position_error = float(np.linalg.norm(actual.translation - target[:3, 3]))
        angle_error = float(np.linalg.norm(pin.log3(actual.rotation.T @ target[:3, :3])))
        return (
            position_error <= position_limit_m
            and np.degrees(angle_error) <= angle_limit_deg,
            position_error,
            np.degrees(angle_error),
        )
