#!/usr/bin/env python3
"""Panthera 真机节点：项目中唯一直接访问机械臂 SDK 的运行模块。"""

import os
import time
from threading import Event, Lock

import numpy as np
import rclpy
from geometry_msgs.msg import Pose, PoseStamped
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from openclaw_grasp_interfaces.msg import GraspTarget
from openclaw_grasp_interfaces.srv import (
    CaptureTcp,
    FinishCalibration,
    PlanArmPath,
    SetGripper,
    SetTeachMode,
)

from .ik_solver import IKSolver
from .Panthera_lib.Panthera import Panthera
from .trajectory_execution import (
    FEEDBACK_DEADLINE,
    FEEDBACK_LIMIT_MARGIN_RAD,
    FEEDBACK_REFRESH,
    HOME_TOLERANCE_RAD,
    JOINT_NAMES,
    STOPPED_VELOCITY,
    TrajectoryExecutionError,
    bounded_feedback_position,
    execute_trajectory,
    query_feedback,
)

# 夹爪行程预算的安全系数：在「行程 ÷ 配置速度」的理想时间之外，再留出加/减速、
# 传动间隙与短时抖动的余量，确保全开位（可配置、最高约 2.0）以慢速闭合也不超时。
GRIPPER_TRAVEL_MARGIN = 2.0

# 夹持用力阈值：堵转后 |力矩| 达到 gripper_max_torque 的该比例即视为「正在用力」。
GRIPPING_TORQUE_FRACTION = 0.5


def pose_to_matrix(pose: Pose):
    matrix = np.eye(4)
    matrix[:3, 3] = [pose.position.x, pose.position.y, pose.position.z]
    quaternion = [
        pose.orientation.x,
        pose.orientation.y,
        pose.orientation.z,
        pose.orientation.w,
    ]
    matrix[:3, :3] = Rotation.from_quat(quaternion).as_matrix()
    return matrix


class ArmNode(Node):
    """订阅抓取目标并严格按教学流程执行一次完整抓取。"""

    def __init__(self):
        super().__init__("arm_node")
        defaults = {
            "calibration_mode": False,
            "sdk_config_path": "config/Leader.yaml",
            "urdf_path": "src/openclaw_grasp_description/urdf/Panthera-HT_description.urdf",
            "home_position": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            "motion_max_velocity_rad_s": 0.40,
            "motion_acceleration_rad_s2": 0.30,
            # 六个关节的电机规格不同；第 2、3 关节承担主要重力负载。
            "motion_max_torque": [21.0, 36.0, 36.0, 21.0, 10.0, 10.0],
            # 教学机械臂存在传动间隙，适度放宽可避免已到位后继续等待。
            "motion_tolerance_rad": 0.08,
            # 抓住物品后承重关节会有更大的静态偏差，只用于抬升和归位。
            "loaded_motion_tolerance_rad": 0.10,
            "motion_timeout_sec": 15.0,
            "calibration_return_lift_m": 0.08,
            "calibration_return_limit_margin_rad": 0.15,
            "gripper_open_position": 0.8,
            "gripper_prepare_position": 0.65,
            "gripper_closed_position": 0.0,
            "gripper_velocity": 0.30,
            "gripper_max_torque": 0.50,
            "gripper_settle_sec": 0.50,
            "gripper_close_wait_sec": 2.00,
            "gripper_tolerance": 0.05,
            "gripper_timeout_sec": 5.0,
            # 夹爪开合范围可配置的上限（Panthera SDK 最高约 2.0），用于推导行程预算。
            "gripper_open_range_max": 2.0,
            "state_publish_hz": 5.0,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)

        self._arm = None
        self._ik = None
        self._hardware_lock = Lock()
        self._busy = False
        self._calibration_mode = self.get_parameter("calibration_mode").value
        self._trajectory_fault = False
        # 启动归位尚未完成且机械臂没有运动过：下一个抓取目标先补做归位。
        self._homing_pending = False
        self._last_joint_command = None
        self._state = "STARTING"
        self._status_pub = self.create_publisher(String, "/arm/status", 10)
        self._joint_pub = self.create_publisher(JointState, "/arm/joint_states", 10)
        self._tcp_pub = self.create_publisher(PoseStamped, "/arm/tcp_pose", 10)

        grasp_group = MutuallyExclusiveCallbackGroup()
        service_group = MutuallyExclusiveCallbackGroup()
        self._planner = self.create_client(
            PlanArmPath, "/arm/plan_path", callback_group=ReentrantCallbackGroup()
        )
        self.create_subscription(
            GraspTarget,
            "/vision/grasp_target",
            self._on_grasp_target,
            10,
            callback_group=grasp_group,
        )
        self.create_service(
            SetTeachMode,
            "/arm/set_teach_mode",
            self._set_teach_mode,
            callback_group=service_group,
        )
        self.create_service(
            SetGripper,
            "/arm/set_gripper",
            self._set_gripper,
            callback_group=service_group,
        )
        self.create_service(
            CaptureTcp,
            "/arm/capture_tcp",
            self._capture_tcp,
            callback_group=service_group,
        )
        self.create_service(
            FinishCalibration,
            "/arm/finish_calibration",
            self._finish_calibration,
            callback_group=service_group,
        )
        self.create_service(
            Trigger, "/arm/return_home", self._return_home, callback_group=service_group
        )
        self._feedback_period = 1.0 / float(self.get_parameter("state_publish_hz").value)
        self._next_feedback_publish = 0.0
        self.create_timer(self._feedback_period, self._publish_feedback, callback_group=service_group)
        self._startup = self.create_timer(0.01, self._start_hardware, callback_group=grasp_group)

    def _set_state(self, state):
        self._state = state
        msg = String()
        msg.data = state
        self._status_pub.publish(msg)
        self.get_logger().info(state)

    def _start_hardware(self):
        self._startup.cancel()
        with self._hardware_lock:
            self._initialize_hardware()

    def _initialize_hardware(self):
        try:
            config = str(self.get_parameter("sdk_config_path").value)
            urdf = str(self.get_parameter("urdf_path").value)
            if not os.path.isfile(config):
                raise FileNotFoundError(f"机械臂 SDK 配置不存在：{config}")
            if not os.path.isfile(urdf):
                raise FileNotFoundError(f"URDF 不存在：{urdf}")
            if not self._calibration_mode and not self._planner.wait_for_service(timeout_sec=10.0):
                raise TimeoutError("MoveIt 轨迹规划服务未就绪")
            self._arm = Panthera(config)
            limits = self._arm.joint_limits
            self._ik = IKSolver(urdf, limits["lower"], limits["upper"])
            home = self.get_parameter("home_position").value
            # 上次流程可能中途停止；启动后主动归位，避免学生带使能手动摆回。
            if self._calibration_mode:
                self._command_gripper_and_wait(
                    float(self.get_parameter("gripper_open_position").value),
                    "启动时完全打开夹爪",
                    wait_while_opening=False,
                )
                self._move_and_wait(home, "启动归位")
            else:
                self._startup_home()
            self._set_state("IDLE: 已归位，夹爪已完全打开")
        except Exception as exc:
            if self._calibration_mode:
                self._arm = None
            elif self._arm is None or self._ik is None:
                self._trajectory_fault = True
            elif not self._trajectory_fault:
                # 归位开始运动前失败（规划、夹爪等）：机械臂没有动过，不属于轨迹执行中止。
                # 留待下一个抓取目标重试归位，不必重启机械臂。
                self._homing_pending = True
            self._set_state(f"ERROR: {exc}")

    def _startup_home(self, *, open_gripper=True):
        """从实测位姿回到初始位姿；规划失败时机械臂保持不动。"""
        home = self.get_parameter("home_position").value
        start = query_feedback(self._arm).position
        try:
            startup = self._plan_path(start, "启动归位", joints=home)
        except RuntimeError as exc:
            if "规划失败" not in str(exc):
                raise
            # 规划器只放行恢复窗口内的自接触；更远的停姿需要现场把机械臂扶回初始位姿。
            raise RuntimeError(f"{exc}；机械臂尚未运动，请把机械臂扶回初始位姿后重试") from exc
        if open_gripper:
            self._command_gripper_and_wait(
                float(self.get_parameter("gripper_open_position").value),
                "启动时完全打开夹爪",
                wait_while_opening=True,
            )
        self._set_state("STARTUP_HOMING: 回到初始位姿")
        self._run_path(startup, "启动归位", home=True)
        self._homing_pending = False

    def _require_hardware(self):
        if self._arm is None:
            raise RuntimeError("机械臂未就绪，请检查串口、配置和急停")
        if self._trajectory_fault:
            raise RuntimeError("上一次轨迹执行中止，请先现场检查机械臂")

    def _control_values(self):
        torques = np.asarray(
            self.get_parameter("motion_max_torque").value, dtype=float
        )
        if torques.shape != (6,):
            raise ValueError("motion_max_torque 必须依次配置 6 个关节的最大力矩")
        return (
            float(self.get_parameter("motion_max_velocity_rad_s").value),
            float(self.get_parameter("motion_acceleration_rad_s2").value),
            torques,
            float(self.get_parameter("motion_tolerance_rad").value),
            float(self.get_parameter("motion_timeout_sec").value),
        )

    def _move_and_wait(self, target, label, tolerance=None):
        """按配置的加速度逐步提高速度，并等待真实关节反馈到位。"""
        max_velocity, acceleration, torques, configured_tolerance, timeout = (
            self._control_values()
        )
        tolerance = configured_tolerance if tolerance is None else float(tolerance)
        if min(max_velocity, acceleration, tolerance, timeout) <= 0 or np.any(
            torques <= 0
        ):
            raise ValueError("运动速度、加速度、力矩、容差和超时必须大于 0")
        target = np.asarray(target, dtype=float)
        started = time.monotonic()
        while True:
            elapsed = time.monotonic() - started
            if elapsed > timeout:
                actual = self._arm.get_current_pos()
                raise TimeoutError(
                    f"{label} 超时；目标={target.round(3).tolist()}，"
                    f"实际={np.asarray(actual).round(3).tolist()}"
                )
            velocity = max(0.05, min(max_velocity, acceleration * max(elapsed, 0.05)))
            self._arm.pos_vel_MAXtqe(target, np.full(6, velocity), torques)
            reached, _ = self._arm.check_position_reached(target, tolerance)
            if reached:
                return
            time.sleep(0.05)

    def _plan_path(self, start, label, *, joints=None, pose=None, line=None, rejoin=False):
        request = PlanArmPath.Request()
        request.start = bounded_feedback_position(start, self._ik.lower, self._ik.upper).tolist()
        if joints is not None:
            request.mode = request.JOINT
            request.joint_goal = list(joints)
        else:
            request.mode = request.POSE if line is None else request.VERTICAL
            if rejoin and line is not None:
                request.mode = request.REJOIN_VERTICAL
            request.pose_goal = pose
            if line is not None:
                request.line_start = line
        result = self._call_path_planner(request, label)
        trajectory = result.trajectory
        self.get_logger().info(
            f"{label}规划通过：{len(trajectory.points)} 点，"
            f"规划 TCP 直线偏差 {result.max_line_error_m*1000:.2f} mm"
            if line is not None else f"{label}规划通过：{len(trajectory.points)} 点"
        )
        return trajectory

    def _call_path_planner(self, request, label):
        ready = Event()
        future = self._planner.call_async(request)
        future.add_done_callback(lambda _: ready.set())
        if not ready.wait(5.0):
            self._planner.remove_pending_request(future)
            raise TimeoutError(f"{label}规划服务超时")
        result = future.result()
        if not result.success:
            raise RuntimeError(
            f"{label}规划失败（实测起点 {np.round(request.start, 4).tolist()} rad）：{result.message}"
        )
        return result

    def _run_path(self, trajectory, label, *, loaded=False, goal=None, line=None, home=False):
        tolerance_name = "loaded_motion_tolerance_rad" if loaded else "motion_tolerance_rad"
        tolerance = float(self.get_parameter(tolerance_name).value)
        target = pose_to_matrix(goal) if goal is not None else None
        line_xyz = (line.x, line.y, line.z) if line is not None else None
        controls = self._control_values()

        def check_corridor(reference, base, edge):
            for first, second in ((reference, base), (base, edge)):
                if np.array_equal(first, second):
                    continue
                request = PlanArmPath.Request()
                request.mode = request.CHECK_COMMAND
                request.nominal_path, request.command_path = [
                    JointTrajectory(joint_names=JOINT_NAMES, points=[
                        JointTrajectoryPoint(positions=q.tolist()) for q in path
                    ]) for path in (first, second)
                ]
                self._call_path_planner(request, f"{label}起动前路径检查")
            self.get_logger().info(f"{label}整段路径检查完成，开始按实测反馈执行")

        def remember_command(command):
            self._last_joint_command = command

        try:
            actual, joint_error, line_error = execute_trajectory(
                self._arm, self._ik, trajectory, label, controls, tolerance,
                line=line_xyz, goal=target, on_feedback=self._publish_trajectory_feedback,
                keep_running=lambda: rclpy.ok(context=self.context),
                previous_command=self._last_joint_command, check_corridor=check_corridor, on_command=remember_command,
                home=home,
            )
        except TrajectoryExecutionError as error:
            self._trajectory_fault = True
            self._last_joint_command = None
            feedback = error.feedback
            if feedback is None or not np.all(
                np.abs(time.time() - feedback.stamps) <= FEEDBACK_DEADLINE
            ):
                self.get_logger().error("轨迹故障且缺少新鲜反馈，已停止推进，请现场固定机械臂")
                raise
            try:
                hold = bounded_feedback_position(feedback.position, self._ik.lower, self._ik.upper)
                self._hold_current_pose(hold)
                self._last_joint_command = hold
                self.get_logger().warning("轨迹故障，已发送实测位置保持命令，请现场固定机械臂")
            except Exception as hold_error:
                self.get_logger().error(f"无法发送实测位置保持命令，请现场固定机械臂：{hold_error}")
            raise
        detail = f"最大关节跟踪误差 {joint_error:.3f} rad"
        if line is not None:
            detail += f"，实测 TCP 最大直线偏差 {line_error*1000:.2f} mm"
        self.get_logger().info(f"{label}实测稳定到位，{detail}")
        return actual.position

    def _return_home(self, request, response):
        """Explicit recovery from a stopped, measured state, including after a fault."""
        if not self._hardware_lock.acquire(blocking=False):
            response.message = "机械臂仍在执行当前任务"
            return response
        motion_started = False
        try:
            if self._arm is None or self._calibration_mode:
                raise RuntimeError("抓取模式的机械臂未就绪")
            home = np.asarray(self.get_parameter("home_position").value)
            start = query_feedback(self._arm).position
            path = self._plan_path(start, "退场归位", joints=home)
            self._set_state("RETURNING: 退场归位")
            motion_started = True
            self._run_path(path, "退场归位", home=True)
            stable_samples = 0
            for _ in range(10):
                feedback = query_feedback(self._arm)
                if (np.max(np.abs(feedback.position - home)) <= HOME_TOLERANCE_RAD
                        and np.max(np.abs(feedback.velocity)) <= STOPPED_VELOCITY):
                    stable_samples += 1
                    if stable_samples == 3:
                        break
                else:
                    stable_samples = 0
                time.sleep(0.05)
            else:
                raise RuntimeError("HOME 尚未停稳，保持节点运行")
            self._trajectory_fault = False
            self._homing_pending = False
            self._set_state("HOME_STABLE: 归位并停稳")
            response.success = True
            response.message = "HOME 已由三组新鲜六轴反馈确认，机械臂停稳"
        except Exception as error:
            # 归位运动开始后失败才按轨迹故障处理；规划被拒绝时保持原状态。
            if motion_started:
                self._trajectory_fault = True
            response.message = str(error)
            self._set_state(f"ERROR: 退场归位: {error}")
        finally:
            self._hardware_lock.release()
        return response

    def _publish_trajectory_feedback(self, feedback):
        now = time.monotonic()
        if now >= self._next_feedback_publish:
            self._next_feedback_publish = now + self._feedback_period
            self._publish_joint_and_tcp(feedback.position, feedback.velocity)

    def _command_gripper(self, position, velocity=None, torque=None):
        self._require_hardware()
        velocity = (
            float(self.get_parameter("gripper_velocity").value)
            if velocity is None else float(velocity)
        )
        torque = (
            float(self.get_parameter("gripper_max_torque").value)
            if torque is None else float(torque)
        )
        self._arm.gripper_control(float(position), velocity, torque)

    def _command_gripper_and_wait(self, position, label, velocity=None, torque=None, *, wait_while_opening=False, accept_stall=False):
        """持续下发夹爪位置命令，并用新反馈确认到位。

        夹爪开合范围可配置、最高可达 2.0。这里按「最坏行程 ÷ 配置速度」推导本次
        总预算，确保从全开位以最慢速度闭合也不会被固定超时误杀；同时保留一个较短
        的「无进展」窗口，真正卡死时才快速报错。
        """
        minimum_wait = float(self.get_parameter("gripper_settle_sec").value)
        tolerance = float(self.get_parameter("gripper_tolerance").value)
        stall_window = float(self.get_parameter("gripper_timeout_sec").value)
        eff_velocity = float(
            self.get_parameter("gripper_velocity").value if velocity is None else velocity
        )
        if min(minimum_wait, tolerance, stall_window, eff_velocity) <= 0:
            raise ValueError("夹爪等待、容差、超时和速度必须大于 0")
        self._require_hardware()
        position = float(position)

        initial = self._arm.get_current_state_gripper()
        last_feedback_time = initial.time
        initial_position = float(getattr(initial, "position", position))
        fault = getattr(initial, "fault", 0)

        # 最坏行程：目标到「可配置全开上限」和「夹紧位」中的较远者，并兼顾当前实测开度。
        open_limit = float(self.get_parameter("gripper_open_range_max").value)
        closed_position = float(self.get_parameter("gripper_closed_position").value)
        worst_travel = max(
            abs(position - open_limit),
            abs(position - closed_position),
            abs(position - initial_position),
        )
        travel_budget = worst_travel / eff_velocity * GRIPPER_TRAVEL_MARGIN + minimum_wait

        started = time.monotonic()
        overall_deadline = started + travel_budget
        stall_deadline = started + stall_window
        best_error = abs(initial_position - position)
        actual = None
        velocity_now = 0.0
        feedback = None
        while True:
            now = time.monotonic()
            if now > overall_deadline or now > stall_deadline:
                break
            # 位置控制帧自带反馈，单独查询会覆盖 SDK 的发送帧。
            self._command_gripper(position, velocity, torque)
            time.sleep(0.05)
            feedback = self._arm.get_current_state_gripper()
            feedback_time = feedback.time
            if feedback_time <= last_feedback_time:
                continue
            last_feedback_time = feedback_time
            actual = float(feedback.position)
            velocity_now = abs(float(feedback.velocity))
            fault = getattr(feedback, "fault", 0)
            now = time.monotonic()
            if fault or not np.isfinite(actual):
                raise RuntimeError(f"{label}反馈异常，禁止继续运动")
            error = abs(actual - position)
            if now - started >= minimum_wait and error <= tolerance:
                self.get_logger().info(
                    f"{label}稳定：position={actual:.3f}, velocity={velocity_now:.3f}"
                )
                return actual
            # 只要开度仍在朝目标推进就顺延停滞窗口；真正停住才判定失败。
            if error < best_error:
                best_error = error
                stall_deadline = now + stall_window

        if actual is None:
            detail = "未收到新的夹爪反馈"
            stalled = True
        else:
            detail = f"目标={position:.3f}，实际={actual:.3f}，速度={velocity_now:.3f}"
            torque_now = getattr(feedback, "torque", None)
            if torque_now is not None:
                detail += f"，力矩={float(torque_now):.3f}"
            if fault:
                detail += f"，故障=0x{int(fault):X}"
            stalled = time.monotonic() > stall_deadline
        if accept_stall and actual is not None:
            torque_now = getattr(feedback, "torque", float("nan"))
            self.get_logger().info(
                f"{label}受阻停住于 {actual:.3f}，视为到位（力矩={float(torque_now):.3f}）"
            )
            return actual
        if stalled:
            action = "无开爪进展" if wait_while_opening else "无进展"
            raise TimeoutError(f"{label}连续 {stall_window:.1f} s {action}，禁止继续运动（{detail}）")
        raise TimeoutError(f"{label}在 {travel_budget:.0f} s 行程预算内未到位，禁止继续运动（{detail}）")

    def _close_gripper_for_grasp(self, initial_position):
        """闭合夹爪直到堵转/到位/超时，再用「位置+力矩」诊断夹持；不阻断回 HOME。

        停止判据（任一）：到位（开度进入 closed±tolerance）；堵转（开度无进展，与力矩
        收敛等价，用更干净的位置信号检测）；兜底超时（本次闭合时长上限）。
        诊断：停得宽 + 用力 = 硬物夹住；近闭 + 用力 = 软质压实；近闭 + 不用力 = 空夹。
        """
        wait_sec = float(self.get_parameter("gripper_close_wait_sec").value)
        velocity = float(self.get_parameter("gripper_velocity").value)
        settle = float(self.get_parameter("gripper_settle_sec").value)
        if wait_sec < 0.5 or min(velocity, settle) <= 0.0:
            raise ValueError("闭爪等待、速度或停稳时间配置无效")
        closed = float(self.get_parameter("gripper_closed_position").value)
        tolerance = float(self.get_parameter("gripper_tolerance").value)
        stall_window = max(1.0, settle * 2.0)
        max_torque = abs(float(self.get_parameter("gripper_max_torque").value))
        grip_torque = max_torque * GRIPPING_TORQUE_FRACTION

        travel = abs(initial_position - closed) / velocity
        duration = max(wait_sec, travel + settle)
        finish = time.monotonic() + duration

        # 闭合直到到位 / 堵转 / 兜底超时
        self._command_gripper(closed)
        best_error = abs(initial_position - closed)
        stall_deadline = time.monotonic() + stall_window
        while True:
            now = time.monotonic()
            if now >= finish or now >= stall_deadline:
                break
            self._command_gripper(closed)
            time.sleep(0.05)
            feedback = self._arm.get_current_state_gripper()
            position = float(feedback.position)
            if not np.isfinite(position):
                break
            error = abs(position - closed)
            if error <= tolerance:
                break
            if error < best_error:
                best_error = error
                stall_deadline = now + stall_window

        # 停稳后受控采样「位置 + 力矩」（3 次新鲜反馈）
        samples = []
        torques = []
        for _ in range(3):
            previous = self._arm.get_current_state_gripper().time
            self._arm.send_get_motor_state_cmd()
            self._arm.motor_send_cmd()
            started = time.monotonic()
            deadline = started + FEEDBACK_DEADLINE
            refresh = started + FEEDBACK_REFRESH
            while time.monotonic() < deadline:
                feedback = self._arm.get_current_state_gripper()
                stamp = feedback.time
                position, fault = float(feedback.position), feedback.fault
                torque_now = float(getattr(feedback, "torque", 0.0))
                if stamp == feedback.time and stamp > previous and abs(time.time() - stamp) <= FEEDBACK_DEADLINE:
                    if fault or not np.isfinite(position):
                        raise RuntimeError("夹爪反馈异常，停止抬升")
                    samples.append(position)
                    torques.append(torque_now)
                    break
                now = time.monotonic()
                if refresh <= now < deadline:
                    self._arm.motor_send_cmd()
                    refresh = now + FEEDBACK_REFRESH
                time.sleep(0.002)
            else:
                raise TimeoutError(f"闭爪后新鲜反馈不足（{len(samples)}/3），停止抬升")
            time.sleep(0.05)

        threshold = closed + FEEDBACK_LIMIT_MARGIN_RAD
        near_closed = min(samples) <= threshold
        mean_torque = float(np.mean(np.abs(torques)))
        pressing = mean_torque >= grip_torque
        changing = bool(np.ptp(samples) > FEEDBACK_LIMIT_MARGIN_RAD)
        detail = (
            f"positions={np.around(samples, 4).tolist()} rad，|torque|均值={mean_torque:.3f} Nm，"
            f"近闭上限={threshold:.4f} rad，用力阈值={grip_torque:.3f} Nm"
        )
        if changing:
            detail += "（开度仍在变化）"

        if near_closed and not pressing:
            self.get_logger().warning(f"夹持未确认：空夹（{detail}）")
            return False
        if near_closed and pressing:
            self.get_logger().info(f"夹持确认：软质压实（{detail}）")
            return True
        if not near_closed and pressing:
            self.get_logger().info(f"夹持确认：硬物夹住（{detail}）")
            return True
        self.get_logger().warning(f"夹持未确认：开度未闭拢且未用力（{detail}）")
        return False
    def _on_grasp_target(self, msg):
        if self._busy:
            self.get_logger().warning("机械臂正忙，本次抓取目标已拒绝")
            return
        if not self._hardware_lock.acquire(blocking=False):
            self.get_logger().warning("机械臂正在执行标定操作，本次抓取目标已拒绝")
            return
        self._busy = True
        motion_started = False
        try:
            self._require_hardware()
            if self._calibration_mode:
                raise RuntimeError("标定模式下不执行抓取")
            if msg.header.frame_id != "base_link":
                raise ValueError("抓取目标必须位于 base_link")
            pre_pose = msg.pre_grasp_pose
            grasp_pose = msg.grasp_pose
            if grasp_pose.position.z >= pre_pose.position.z:
                raise ValueError("抓取点须低于预抓取点")
            home = self.get_parameter("home_position").value
            if self._homing_pending:
                # 启动归位当时未能规划：机械臂仍在原地，先归位再执行本次抓取。
                self._startup_home(open_gripper=False)
            start = query_feedback(self._arm).position
            pre = self._plan_path(start, "预抓取", pose=pre_pose)
            descent = self._plan_path(
                np.asarray(pre.points[-1].positions), "下降预检", pose=grasp_pose, line=pre_pose.position
            )
            lift = self._plan_path(
                np.asarray(descent.points[-1].positions), "抬升预检", pose=pre_pose, line=grasp_pose.position
            )
            self._plan_path(np.asarray(lift.points[-1].positions), "归位预检", joints=home)

            self._command_gripper_and_wait(
                float(self.get_parameter("gripper_open_position").value), "夹爪完全打开",
                wait_while_opening=True,
            )
            self._set_state("MOVING: 前往预抓取点")
            motion_started = True
            start = self._run_path(pre, "预抓取", goal=pre_pose)

            descent = self._plan_path(start, "下降", pose=grasp_pose, line=pre_pose.position, rejoin=True)
            self._set_state("DESCENDING: 垂直下降到目标")
            start = self._run_path(descent, "下降", goal=grasp_pose, line=pre_pose.position)

            # Confirm an exit from the measured grasp position before closing the fingers.
            lift = self._plan_path(start, "抬升", pose=pre_pose, line=grasp_pose.position, rejoin=True)
            self._plan_path(np.asarray(lift.points[-1].positions), "夹持前归位检查", joints=home)

            # 到达后按配置角度准备夹持；没有到位绝不会进入此步骤。
            prepare = float(self.get_parameter("gripper_prepare_position").value)
            if np.isfinite(msg.suggested_gripper_position) and msg.suggested_gripper_position > 0:
                prepare = min(prepare, float(msg.suggested_gripper_position))
            self._set_state("GRASPING: 夹爪到准备角度")
            initial_opening = self._command_gripper_and_wait(prepare, "夹爪准备位置", accept_stall=True)
            self._set_state("GRASPING: 合拢夹爪")
            grip_confirmed = self._close_gripper_for_grasp(initial_opening)

            feedback = query_feedback(self._arm)
            if np.max(np.abs(feedback.velocity)) > STOPPED_VELOCITY:
                raise RuntimeError("闭爪后机械臂尚未停稳，停止抬升")
            lift = self._plan_path(feedback.position, "抬升", pose=pre_pose, line=grasp_pose.position, rejoin=True)
            self._set_state("LIFTING: 抬升到下降前高度")
            start = self._run_path(lift, "抬升", goal=pre_pose, line=grasp_pose.position, loaded=True)
            returning = self._plan_path(start, "归位", joints=home)
            self._set_state("RETURNING: 回到初始位姿")
            self._run_path(returning, "归位", loaded=True)
            self._set_state("RELEASING: 打开夹爪")
            self._command_gripper_and_wait(
                float(self.get_parameter("gripper_open_position").value), "释放后完全打开",
                wait_while_opening=True,
            )
            if grip_confirmed:
                self._set_state(f"DONE: 已完成 {msg.target_name} 抓取并释放")
            else:
                self._set_state(f"DONE: 已完成 {msg.target_name} 抓取流程，夹持未确认")
            self._set_state("IDLE: 已归位，夹爪已完全打开")
        except Exception as exc:
            # 轨迹执行错误只在机械臂已经收到运动指令后才会出现，补做归位时同样如此。
            if motion_started or isinstance(exc, TrajectoryExecutionError):
                self._trajectory_fault = True
            self.get_logger().error(str(exc))
            self._set_state(f"ERROR: {exc}")
        finally:
            self._busy = False
            self._hardware_lock.release()

    def _hold_current_pose(self, joints=None):
        """锁定当前姿态，供标定收尾检查和人工接管前使用。"""
        current = np.asarray(
            self._arm.get_current_pos() if joints is None else joints,
            dtype=float,
        )
        _, _, torques, _, _ = self._control_values()
        self._arm.pos_vel_MAXtqe(current, np.zeros(6), torques, False)
        time.sleep(0.20)
        return current

    def _enable_teach_mode(self):
        zero = np.zeros(6)
        self._arm.pos_vel_tqe_kp_kd(zero, zero, zero, zero, zero)

    def _plan_calibration_return(self, current):
        """检查软限位，并从当前姿态规划一次世界坐标 Z 方向抬升。"""
        margin = float(
            self.get_parameter("calibration_return_limit_margin_rad").value
        )
        lift_m = float(self.get_parameter("calibration_return_lift_m").value)
        if min(margin, lift_m) <= 0:
            return None, "标定收尾的抬升高度和关节极限余量必须大于 0"

        lower = np.asarray(self._ik.lower, dtype=float)
        upper = np.asarray(self._ik.upper, dtype=float)
        outside = np.where((current < lower) | (current > upper))[0]
        if outside.size:
            joints = ", ".join(f"J{index + 1}" for index in outside)
            return None, f"当前 {joints} 已超过关节限位"
        near_limit = np.where(
            np.minimum(current - lower, upper - current) < margin
        )[0]
        if near_limit.size:
            joints = ", ".join(f"J{index + 1}" for index in near_limit)
            return None, f"当前 {joints} 距离关节极限不足 {margin:.2f} rad"

        home = np.asarray(self.get_parameter("home_position").value, dtype=float)
        if home.shape != (6,) or np.any(home < lower) or np.any(home > upper):
            return None, "home_position 不在机械臂关节限位内"
        fk = self._arm.forward_kinematics(current)
        if fk is None:
            return None, "无法计算当前末端位姿"
        lift_pose = np.eye(4)
        lift_pose[:3, :3] = np.asarray(fk["rotation"], dtype=float)
        lift_pose[:3, 3] = np.asarray(fk["position"], dtype=float)
        lift_pose[2, 3] += lift_m
        q_lift = self._ik.solve(lift_pose, initial_guess=current)
        if q_lift is None:
            return None, f"当前姿态无法自然竖直抬升 {lift_m:.2f} m"
        passed, position_error, angle_error = self._ik.verify(q_lift, lift_pose)
        if not passed:
            return None, (
                f"抬升路径复核未通过：位置误差 {position_error*1000:.1f} mm，"
                f"姿态误差 {angle_error:.1f}°"
            )
        return q_lift, ""

    def _finish_calibration(self, request, response):
        """标定结束后安全抬升归位，或在学生确认托住后转为人工归位。"""
        try:
            with self._hardware_lock:
                self._require_hardware()
                if request.release_for_manual_return:
                    self._command_gripper_and_wait(
                        float(self.get_parameter("gripper_open_position").value),
                        "人工归位前打开夹爪",
                    )
                    self._enable_teach_mode()
                    self._set_state("CALIBRATION_MANUAL_RETURN: 已解除使能")
                    response.success = True
                    response.manual_required = False
                    response.message = "夹爪已打开，机械臂已解除使能，请手动归位"
                    return response

                self._arm.send_get_motor_state_cmd()
                self._arm.motor_send_cmd()
                time.sleep(0.10)
                current = self._hold_current_pose(self._arm.get_current_pos())
                q_lift, reason = self._plan_calibration_return(current)
                if reason:
                    self._set_state(f"CALIBRATION_MANUAL_RETURN_REQUIRED: {reason}")
                    response.success = True
                    response.manual_required = True
                    response.message = reason
                    return response

                try:
                    self._command_gripper_and_wait(
                        float(self.get_parameter("gripper_open_position").value),
                        "标定结束打开夹爪",
                    )
                    self._set_state("CALIBRATION_LIFTING: 标定结束安全抬升")
                    self._move_and_wait(q_lift, "标定结束抬升")
                    self._set_state("CALIBRATION_RETURNING: 回到初始位姿")
                    self._move_and_wait(
                        self.get_parameter("home_position").value,
                        "标定结束归位",
                    )
                    self._set_state("IDLE: 已归位，夹爪已完全打开")
                    response.success = True
                    response.manual_required = False
                    response.message = "标定结束，机械臂已安全抬升并归位"
                except Exception as exc:
                    self._hold_current_pose()
                    reason = f"自动归位中止：{exc}"
                    self._set_state(f"CALIBRATION_MANUAL_RETURN_REQUIRED: {reason}")
                    response.success = True
                    response.manual_required = True
                    response.message = reason
        except Exception as exc:
            response.success = False
            response.manual_required = True
            response.message = str(exc)
        return response

    def _set_teach_mode(self, request, response):
        try:
            with self._hardware_lock:
                self._require_hardware()
                if request.enabled:
                    self._enable_teach_mode()
                    response.message = "机械臂已释放，可人工拖动"
                    self._set_state("TEACH_MODE")
                else:
                    # 锁定目标就是当前姿态，无需调用 SDK 最长 15 秒的到位等待。
                    # 下发保持命令后短暂等待即可；标定节点还会复核选点前后位姿。
                    self._hold_current_pose()
                    response.message = "机械臂已锁定当前姿态"
                    self._set_state("CALIBRATION_LOCKED")
                response.success = True
        except Exception as exc:
            response.success = False
            response.message = str(exc)
        return response

    def _set_gripper(self, request, response):
        try:
            with self._hardware_lock:
                # 标定杆会阻止夹爪到达完全闭合位置，这是正常接触，不是故障。
                # 标定服务只需下发夹持命令并等待固定时间。
                self._command_gripper(
                    request.position,
                    request.velocity,
                    request.max_torque,
                )
                time.sleep(float(self.get_parameter("gripper_settle_sec").value))
                response.actual_position = float(
                    self._arm.get_current_pos_gripper()
                )
            response.success = True
            response.message = "标定杆夹持命令已执行"
        except Exception as exc:
            response.success = False
            response.message = str(exc)
        return response

    def _capture_tcp(self, request, response):
        try:
            with self._hardware_lock:
                self._require_hardware()
                self._arm.send_get_motor_state_cmd()
                self._arm.motor_send_cmd()
                time.sleep(0.10)
                joints = np.asarray(self._arm.get_current_pos(), dtype=float)
                fk = self._arm.forward_kinematics(joints)
                if fk is None:
                    raise RuntimeError("正运动学计算失败")
                nominal = np.asarray(fk["position"], dtype=float)
                rotation = np.asarray(fk["rotation"], dtype=float)
                extended = nominal + rotation @ np.array([request.tool_length_m, 0.0, 0.0])
                joint_id = self._arm.model.getJointId(self._arm.joint_names[-1])
                joint6 = np.eye(4)
                joint6[:3, :3] = self._arm.data.oMi[joint_id].rotation
                joint6[:3, 3] = self._arm.data.oMi[joint_id].translation
                response.joints = joints.tolist()
                response.joint6_transform = joint6.reshape(-1).tolist()
                response.nominal_tcp = nominal.tolist()
                response.extended_tip = extended.tolist()
                response.captured_at = time.time()
                response.success = True
                response.message = "已捕获新鲜 TCP 样本"
        except Exception as exc:
            response.success = False
            response.message = str(exc)
        return response

    def _publish_joint_and_tcp(self, joints, velocities):
        fk = self._arm.forward_kinematics(joints)
        now = self.get_clock().now().to_msg()
        joint_msg = JointState()
        joint_msg.header.stamp = now
        joint_msg.name = JOINT_NAMES
        joint_msg.position = joints.tolist()
        joint_msg.velocity = velocities.tolist()
        self._joint_pub.publish(joint_msg)
        if fk is not None:
            pose = PoseStamped()
            pose.header.stamp = now
            pose.header.frame_id = "base_link"
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = map(float, fk["position"])
            quaternion = Rotation.from_matrix(fk["rotation"]).as_quat()
            pose.pose.orientation.x, pose.pose.orientation.y, pose.pose.orientation.z, pose.pose.orientation.w = map(float, quaternion)
            self._tcp_pub.publish(pose)

    def _publish_feedback(self):
        if self._arm is None or not self._hardware_lock.acquire(blocking=False):
            return
        try:
            joints = np.asarray(self._arm.get_current_pos(), dtype=float)
            velocities = np.asarray(self._arm.get_current_vel(), dtype=float)
            self._publish_joint_and_tcp(joints, velocities)
        except Exception as exc:
            self.get_logger().warning(f"读取机械臂反馈失败：{exc}")
        finally:
            self._hardware_lock.release()


def main(args=None):
    rclpy.init(args=args)
    node = ArmNode()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
