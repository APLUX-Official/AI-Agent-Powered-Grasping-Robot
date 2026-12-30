#!/usr/bin/env python3
"""Exercise the native MoveIt service and the real Python executor without motor I/O."""

import math
from pathlib import Path
from types import SimpleNamespace
import time
from unittest.mock import patch

import numpy as np
import rclpy
from geometry_msgs.msg import Pose
from openclaw_grasp_arm.ik_solver import IKSolver
from openclaw_grasp_arm import arm_node as arm_module
from openclaw_grasp_arm.arm_node import ArmNode, pose_to_matrix
from openclaw_grasp_arm import trajectory_execution as execution
from openclaw_grasp_interfaces.srv import PlanArmPath
from openclaw_grasp_interfaces.msg import GraspTarget
from openclaw_grasp_vision.grasp_planner import GraspPlanner
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
import yaml


def tool_pose(x, y, z):
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = x, y, z
    pose.orientation.y = math.sin(math.radians(75 / 2))
    pose.orientation.w = math.cos(math.radians(75 / 2))
    return pose


class Clock:
    def __init__(self):
        self.now = 0.0

    def monotonic(self):
        return self.now

    def time(self):
        return 100.0 + self.now

    def sleep(self, seconds):
        self.now += seconds


class TestSdk:
    def __init__(self, start, fault=None, load_model=None):
        self.arm_fault = fault
        self.states = [SimpleNamespace(time=0.0, position=value, velocity=0.0, fault=0)
                       for value in start]
        self.moves = 0
        self.queries = 0
        self.refreshes = 0
        self.command = None
        self.commands = []
        self.same_targets = 0
        self.load_model = load_model

    def get_current_state(self):
        return self.states

    def send_get_motor_state_cmd(self):
        self.queries += 1
        for state in self.states:
            state.time = execution.time.time()

    def motor_send_cmd(self):
        self.refreshes += 1
        self._reply(is_refresh=True)

    def pos_vel_MAXtqe(self, position, speeds, torques, iswait=False):
        self.moves += 1
        assert np.max(speeds) <= 0.4 + 1e-8
        assert list(torques) == [21, 36, 36, 21, 10, 10]
        self.same_targets = self.same_targets + 1 if np.array_equal(self.command, position) else 0
        self.command = position
        self.commands.append(position)
        self._reply(is_refresh=False)

    def _reply(self, is_refresh):
        positions = self.command
        if self.load_model is not None:
            ik, stiffness = self.load_model
            positions = np.clip(self.command - ik.gravity_torque(self.command) / stiffness,
                                ik.lower, ik.upper)
        for i, state in enumerate(self.states):
            if self.arm_fault == "stale" or (self.arm_fault == "one stale motor" and i == 5):
                continue
            if self.arm_fault == "partial then refresh" and not is_refresh and i == 5:
                continue
            state.time = execution.time.time() + 0.0001
            state.position = positions[i] + (0.15 if self.arm_fault == "off path" and i == 0 else 0)
            if self.arm_fault == "terminal drift" and i == 0:
                state.position += 0.002 * min(self.same_targets, 5)


class LaggedSdk(TestSdk):
    """Synthetic motor lag with the same gravity load and SDK speed caps."""

    def pos_vel_MAXtqe(self, position, speeds, torques, iswait=False):
        previous = np.array([s.position for s in self.states])
        super().pos_vel_MAXtqe(position, speeds, torques, iswait)
        residual = np.array([s.position for s in self.states]) - previous
        step = speeds * execution.PERIOD
        delta = np.clip(0.2 * residual, -step, step)
        for state, start, change in zip(self.states, previous, delta):
            state.position = start + change
            state.velocity = change / execution.PERIOD


def main():
    vision = GraspPlanner(table_height_robot=0.0056)
    for y, height in ((0.12, 0.026), (0.25, 0.091)):
        xy = np.array([(x, lateral) for x in np.linspace(0.28, 0.32, 25)
                       for lateral in np.linspace(y - 0.055, y + 0.055, 25)])
        surface = np.column_stack((xy, np.full(len(xy), height)))
        table = np.column_stack((xy, np.full(len(xy), 0.0056)))
        cloud = np.vstack((surface, table, [*xy[30], height + 0.05]))
        result = vision.plan_grasp_pose(cloud, None, np.eye(4), "top")
        assert not result.get("error"), result
        assert np.isclose(result["grasp_pose"][2, 3], height)
        assert result["pre_grasp_pose"][2, 3] > height
    assert "error" in vision.plan_grasp_pose(table, None, np.eye(4), "top")
    print("PASS contact follows observed geometry and rejects tabletop-only depth")

    cfg = yaml.safe_load(Path("config/Leader.yaml").read_text())["robot"]["joint_limits"]
    ik = IKSolver("src/openclaw_grasp_description/urdf/Panthera-HT_description.urdf",
                  cfg["lower"], cfg["upper"])
    controls = (0.4, 0.3, np.array([21, 36, 36, 21, 10, 10]), 0.08, 15.0)
    home = [0.0] * 6
    pre, grasp = tool_pose(0.22, 0.0, 0.13), tool_pose(0.22, 0.0, 0.05)

    rclpy.init()
    # Construct the ROS interfaces without spinning the timer that opens the SDK.
    arm_node = ArmNode()
    arm_node.destroy_node()
    print("PASS construct arm ROS node without starting hardware")
    for fresh in (True, False):
        arm_node = ArmNode()
        try:
            sdk = TestSdk(home)
            arm_node._arm = sdk
            arm_node._ik = ik
            position = np.array([0.10, 0.20, 0.30, 0.0, 0.0, 0.0])
            sample = execution.JointFeedback(np.full(6, time.time()), position, np.zeros(6), [0] * 6)
            error = execution.TrajectoryExecutionError("injected trajectory fault", sample if fresh else None)
            with patch.object(arm_module, "execute_trajectory", side_effect=error):
                try:
                    arm_node._run_path(JointTrajectory(), "fault test")
                except execution.TrajectoryExecutionError:
                    pass
                else:
                    raise AssertionError("Trajectory fault was not reported")
            assert arm_node._arm is sdk and arm_node._trajectory_fault
            assert sdk.moves == int(fresh) and sdk.queries == 0
            if fresh:
                np.testing.assert_array_equal(sdk.command, position)
        finally:
            arm_node.destroy_node()
    print("PASS fault retains SDK; valid sample holds measured pose, missing sample issues no new position")
    arm_node = ArmNode()
    try:
        arm_node._arm = TestSdk(home)
        arm_node._trajectory_fault = True
        stopped = execution.JointFeedback(np.full(6, time.time()), np.zeros(6), np.zeros(6), [0] * 6)
        moving = execution.JointFeedback(stopped.stamps, stopped.position, np.full(6, 0.2), [0] * 6)
        confirmations = [stopped, stopped, moving, stopped, stopped, stopped]
        with (patch.object(arm_node, "_plan_path", return_value=None) as plan_home,
              patch.object(arm_node, "_run_path") as run_home,
              patch.object(arm_module, "time", Clock()),
              patch.object(arm_module, "query_feedback", side_effect=[stopped, *confirmations]) as query):
            response = arm_node._return_home(Trigger.Request(), Trigger.Response())
            assert response.success and not arm_node._trajectory_fault
            assert plan_home.call_count == run_home.call_count == 1
            assert query.call_count == 1 + len(confirmations)
        with (patch.object(arm_node, "_plan_path", return_value=None),
              patch.object(arm_node, "_run_path"),
              patch.object(arm_module, "time", Clock()),
              patch.object(arm_module, "query_feedback", side_effect=[stopped] + [moving] * 10)):
            response = arm_node._return_home(Trigger.Request(), Trigger.Response())
            assert not response.success and arm_node._trajectory_fault and "HOME 尚未停稳" in response.message
        print("PASS explicit recovery requires three stationary HOME samples before reporting success")
    finally:
        arm_node.destroy_node()

    # 启动归位：规划被拒或夹爪失败时机械臂还没有运动，不记为轨迹故障，留待下一个抓取目标重试。
    stopped = execution.JointFeedback(np.full(6, time.time()), np.zeros(6), np.zeros(6), [0] * 6)
    sdk = TestSdk(home)
    sdk.joint_limits = {"lower": ik.lower, "upper": ik.upper}
    arm_node = ArmNode()
    try:
        arm_node._planner = SimpleNamespace(wait_for_service=lambda timeout_sec: True)

        def initialize(plan, gripper_error=None):
            with (patch.object(arm_module, "Panthera", return_value=sdk),
                  patch.object(arm_module, "IKSolver", return_value=ik),
                  patch.object(arm_module, "query_feedback", return_value=stopped),
                  patch.object(arm_node, "_plan_path", **plan) as plan_startup,
                  patch.object(arm_node, "_command_gripper_and_wait", side_effect=gripper_error) as gripper_startup,
                  patch.object(arm_node, "_run_path") as run_startup):
                arm_node._initialize_hardware()
            return plan_startup, gripper_startup, run_startup

        rejected = RuntimeError(
            "启动归位规划失败（实测起点 [0.0, 0.0, -0.0059, 0.0, 0.0, 0.0] rad）："
            "Start collision: link2 / link5"
        )
        plan_startup, gripper_startup, run_startup = initialize({"side_effect": rejected})
        assert arm_node._arm is sdk and arm_node._ik is ik
        assert arm_node._state == f"ERROR: {rejected}；机械臂尚未运动，请把机械臂扶回初始位姿后重试"
        assert not arm_node._trajectory_fault and arm_node._homing_pending
        assert plan_startup.call_args.args[1] == "启动归位"
        assert plan_startup.call_args.kwargs == {"joints": home}
        assert gripper_startup.call_count == run_startup.call_count == 0 and sdk.moves == 0
        print("PASS rejected startup plan leaves the arm untouched and does not lock it")

        plan_startup, gripper_startup, run_startup = initialize(
            {"return_value": JointTrajectory()}, RuntimeError("夹爪未到位"))
        assert arm_node._state == "ERROR: 夹爪未到位"
        assert not arm_node._trajectory_fault and arm_node._homing_pending
        assert run_startup.call_count == 0 and sdk.moves == 0
        print("PASS gripper failure before startup motion is retried later")

        # 下一个抓取目标先补做启动归位（不重复开爪），再按正常流程抓取。
        target = GraspTarget(target_name="bread", pre_grasp_pose=pre, grasp_pose=grasp)
        target.header.frame_id = "base_link"
        planned = []
        states = []

        def plan_flow(start, label, **request):
            planned.append(label)
            return JointTrajectory(points=[JointTrajectoryPoint(positions=list(home))])

        with (patch.object(arm_module, "query_feedback", return_value=stopped),
              patch.object(arm_node, "_plan_path", side_effect=plan_flow),
              patch.object(arm_node, "_run_path", return_value=stopped.position) as run_path,
              patch.object(arm_node, "_command_gripper_and_wait", return_value=0.67) as gripper_wait,
              patch.object(arm_node, "_close_gripper_for_grasp", return_value=True) as close_gripper,
              patch.object(arm_node, "_set_state", side_effect=states.append)):
            arm_node._on_grasp_target(target)
        assert planned == ["启动归位", "预抓取", "下降预检", "抬升预检", "归位预检", "下降", "抬升",
                          "夹持前归位检查", "抬升", "归位"]
        assert [call.args[1] for call in run_path.call_args_list] == ["启动归位", "预抓取", "下降", "抬升", "归位"]
        assert run_path.call_args_list[0].kwargs == {"home": True}
        assert [call.args[1] for call in gripper_wait.call_args_list] == ["夹爪完全打开", "夹爪准备位置", "释放后完全打开"]
        assert close_gripper.call_count == 1
        assert states[0] == "STARTUP_HOMING: 回到初始位姿" and states[-1] == "IDLE: 已归位，夹爪已完全打开"
        assert not arm_node._homing_pending and not arm_node._trajectory_fault
        print("PASS the next grasp target retries the deferred startup homing before grasping")

        # 补做归位时机械臂已经开始运动后失败：这才是需要现场检查的轨迹中止。
        arm_node._homing_pending = True
        with (patch.object(arm_module, "query_feedback", return_value=stopped),
              patch.object(arm_node, "_plan_path", return_value=JointTrajectory()),
              patch.object(arm_node, "_run_path",
                           side_effect=execution.TrajectoryExecutionError("injected", stopped)) as run_path,
              patch.object(arm_node, "_command_gripper_and_wait") as gripper_wait):
            arm_node._on_grasp_target(target)
        assert run_path.call_count == 1 and run_path.call_args.args[1] == "启动归位"
        assert gripper_wait.call_count == 0 and arm_node._trajectory_fault
        assert arm_node._state.startswith("ERROR: injected")
        print("PASS a failure after startup motion starts still locks the arm")

        arm_node._trajectory_fault = False
        arm_node._homing_pending = False
        plan_startup, gripper_startup, run_startup = initialize({"return_value": JointTrajectory()})
        assert plan_startup.call_count == 1 and gripper_startup.call_count == 1
        assert gripper_startup.call_args.kwargs["wait_while_opening"] is True
        assert run_startup.call_count == 1 and run_startup.call_args.kwargs["home"] is True
        assert plan_startup.call_args.args[1] == run_startup.call_args.args[1] == "启动归位"
        assert arm_node._state == "IDLE: 已归位，夹爪已完全打开" and not arm_node._homing_pending
        print("PASS successful startup still opens the gripper and homes")
    finally:
        arm_node.destroy_node()
    # 三段式夹持诊断：闭合阶段夹爪在初始开度上堵转（不移动），采样阶段由 mock 逐次返出
    # (position, torque)。判据——近闭(位置≤closed+FEEDBACK_LIMIT_MARGIN_RAD) × 用力(|力矩|均值≥0.25 Nm)：
    #   近闭 + 用力   → 软质压实(True)；   宽开 + 用力   → 硬物夹住(True)；
    #   近闭 + 不用力 → 空夹(False)；      宽开 + 不用力 → 未闭拢未用力(False)。
    initial = 0.67
    for readings, accepted, label in (
        ([(0.001, 0.00), (0.001, 0.03), (0.001, 0.01)], False, "空夹"),
        ([(0.001, 0.50), (0.001, 0.50), (0.000, 0.50)], True, "软质压实"),
        ([(0.500, 0.50), (0.500, 0.50), (0.500, 0.50)], True, "硬物夹住"),
        ([(0.500, 0.00), (0.500, 0.03), (0.500, 0.01)], False, "未闭拢未用力"),
    ):
        clock = Clock()
        readings_iter = iter(readings)
        feedback = SimpleNamespace(time=0.0, position=initial, velocity=0.0, fault=0, torque=0.0)
        sends = 0
        commands = []

        def stage_query():
            nonlocal sends
            sends = 0

        def send_query():
            nonlocal sends
            sends += 1
            if sends == 2:
                sample = next(readings_iter, None)
                if sample is not None:
                    clock.sleep(0.001)
                    feedback.position, feedback.torque = sample
                    feedback.time = clock.time()

        arm_node = ArmNode()
        try:
            arm_node._arm = SimpleNamespace(
                get_current_state_gripper=lambda: feedback,
                send_get_motor_state_cmd=stage_query, motor_send_cmd=send_query,
                gripper_control=lambda *command: commands.append(command),
            )
            with patch.object(arm_module, "time", clock):
                try:
                    # 未确认夹持时正常返回 False；只有反馈异常或不足才抛错。
                    confirmed = arm_node._close_gripper_for_grasp(initial)
                except (RuntimeError, TimeoutError):
                    confirmed = False
            assert confirmed == accepted, (label, confirmed, accepted)
            assert len(commands) > 1 and len(set(commands)) == 1
        finally:
            arm_node.destroy_node()
    print("PASS gripper diagnosis separates empty, soft grip, hard object and no-force stop")
    node = rclpy.create_node("test_arm_trajectory")
    client = node.create_client(PlanArmPath, "/arm/plan_path")

    def plan(label, start, *, pose=None, line=None, joints=None, failure=None, rejoin=False):
        req = PlanArmPath.Request()
        req.start = list(start)
        if joints is not None:
            req.mode = req.JOINT
            req.joint_goal = joints
        else:
            req.mode = req.POSE if line is None else req.VERTICAL
            if rejoin:
                req.mode = req.REJOIN_VERTICAL
            req.pose_goal = pose
            if line is not None:
                req.line_start = line
        future = client.call_async(req)
        rclpy.spin_until_future_complete(node, future, timeout_sec=8.0)
        assert future.done(), f"{label}: no response"
        response = future.result()
        if failure:
            assert not response.success and failure in response.message, (label, response.message)
            assert not response.trajectory.points
            print(f"PASS {label} | {response.message}")
            return
        assert response.success, (label, response.message)
        path = response.trajectory
        end = path.points[-1]
        duration = end.time_from_start.sec + 1e-9 * end.time_from_start.nanosec
        velocity = max((max(map(abs, point.velocities), default=0.0) for point in path.points))
        acceleration = max((max(map(abs, point.accelerations), default=0.0) for point in path.points))
        print(f"PASS {label} | max v={velocity:.6f} max a={acceleration:.6f} | points={len(path.points)} duration={duration:.3f} s "
              f"planned TCP error={response.max_line_error_m*1000:.3f} mm")
        return path, list(end.positions)

    try:
        assert client.wait_for_service(timeout_sec=10.0), "Planner service unavailable"
        # Allow both service endpoints to finish DDS discovery before the first call.
        time.sleep(0.5)
        paths = []
        start = home
        for label, goal, line, joints in [
            ("pre-grasp", pre, None, None), ("descend", grasp, pre.position, None),
            ("lift", pre, grasp.position, None), ("return", None, None, home),
        ]:
            path, end = plan(label, start, pose=goal, line=line, joints=joints)
            paths.append((path, label, start, goal, line))
            start = end
        approach = tool_pose(0.351579, 0.191152, 0.144302)
        reference, _ = plan("recorded bread pre-grasp", home, pose=approach)
        def check_strip(reference, base, edge):
            for first, second in ((reference, base), (base, edge)):
                if np.array_equal(first, second):
                    continue
                request = PlanArmPath.Request()
                request.mode = request.CHECK_COMMAND
                request.nominal_path, request.command_path = [
                    JointTrajectory(joint_names=execution.JOINT_NAMES, points=[
                        JointTrajectoryPoint(positions=q.tolist()) for q in path
                    ]) for path in (first, second)
                ]
                future = client.call_async(request)
                rclpy.spin_until_future_complete(node, future, timeout_sec=8.0)
                assert future.done() and future.result().success, future.result()

        # J2 gravity changes sign on the way to this recorded bread target.
        sdk = LaggedSdk(home, load_model=(ik, np.array([10000, 97, 76, 10000, 10000, 10000])))
        with patch.object(execution, "time", Clock()):
            actual, error, _ = execution.execute_trajectory(
                sdk, ik, reference, "lagged pre-grasp", controls, 0.08,
                goal=pose_to_matrix(approach), check_corridor=check_strip,
            )
        assert error <= controls[3] and ik.verify(actual.position, pose_to_matrix(approach))[0]
        print(f"PASS pre-grasp with motor lag and changing gravity | peak error={error:.6f} rad")

        for stiffness in ([10000, 97, 76, 10000, 10000, 10000],
                          [10000, 115, 88, 10000, 10000, 10000]):
            clock = Clock()
            sdk = TestSdk(home, load_model=(ik, np.asarray(stiffness)))
            checks = []

            def inspect_start(reference, base, edge):
                assert sdk.moves == 0
                checks.append((reference, base, edge))
                # A slow response belongs to preflight, outside the SDK timing.
                clock.sleep(0.25)
                check_strip(reference, base, edge)

            with patch.object(execution, "time", clock):
                actual, _, _ = execution.execute_trajectory(
                    sdk, ik, reference, "portable tracking", controls, 0.08,
                    goal=pose_to_matrix(approach),
                    check_corridor=inspect_start,
                )
            assert len(checks) == 1 and len(checks[0][0]) <= sdk.moves + 1
            assert ik.verify(actual.position, pose_to_matrix(approach))[0]
            assert np.max(np.abs(sdk.command - checks[0][0][-1])) > 0.02
            _, base, edge = checks[0]
            commands = np.asarray([base[0], *sdk.commands])
            checked_ticks = np.minimum(np.arange(len(commands)), len(base) - 1)
            low = np.minimum(base, edge)[checked_ticks]
            high = np.maximum(base, edge)[checked_ticks]
            assert np.all(commands >= low - 1e-8) and np.all(commands <= high + 1e-8)
            velocity = np.diff(commands, axis=0) / execution.PERIOD
            acceleration = np.diff(velocity, axis=0) / execution.PERIOD
            assert np.max(np.abs(velocity)) <= controls[0] + 1e-8
            assert np.max(np.abs(acceleration)) <= controls[1] + 1e-8
            contact = tool_pose(0.351579, 0.191152, 0.045)
            for label, pose, line, joints in (
                ("portable descent", contact, approach.position, None),
                ("portable lift", approach, contact.position, None),
                ("portable return", None, None, home),
            ):
                stage, _ = plan(label, actual.position, pose=pose, line=line, joints=joints)
                ref = (line.x, line.y, line.z) if line is not None else None
                tolerance = 0.10 if label in ("portable lift", "portable return") else 0.08
                with patch.object(execution, "time", clock):
                    actual, _, _ = execution.execute_trajectory(
                        sdk, ik, stage, label, controls, tolerance,
                        goal=pose_to_matrix(pose) if pose else None, line=ref,
                        previous_command=sdk.command, check_corridor=check_strip,
                    )
            assert np.max(np.abs(actual.position)) <= 0.08
            np.testing.assert_allclose(sdk.command, home, atol=1e-8)
        print("PASS feedback follows prechecked strips with both load responses and a slow preflight")

        # Replay the measured post-lift start from the bread trial. Small yaw
        # error must not be scaled by numerical noise in its zero gravity torque.
        lifted = [0.7231946, 2.03575206, 1.92453969, -1.24721229, 0.17215928, 0.70874333]
        held = np.asarray(lifted) + [0.00349, -0.04172, 0.04029, -0.00273, 0.00066, 0.00077]
        stage, _ = plan("recorded post-lift return", lifted, joints=home)
        with patch.object(execution, "time", Clock()):
            sdk = TestSdk(lifted)
            execution.execute_trajectory(sdk, ik, stage, "recorded return", controls, 0.10,
                                         previous_command=held, check_corridor=check_strip)
        np.testing.assert_allclose(sdk.command, home, atol=1e-8)
        print("PASS post-lift return ignores numerical gravity on the yaw axis")

        sdk = TestSdk(home)

        def reject_corridor(_reference, _base, _edge):
            raise RuntimeError("simulated collision")

        with patch.object(execution, "time", Clock()):
            try:
                execution.execute_trajectory(sdk, ik, reference, "blocked correction", controls, 0.08,
                                             goal=pose_to_matrix(approach), check_corridor=reject_corridor)
            except RuntimeError as error:
                assert "simulated collision" in str(error) and sdk.moves == 0
            else:
                raise AssertionError("Rejected command reached the SDK")
        print("PASS a rejected preflight sends no SDK position command")


        measured = [0.0565, 1.7455, 1.0675, -0.6038, 0.0138, 0.0553]
        contact = tool_pose(0.337523, 0.017205, 0.034974)
        approach = tool_pose(0.337523, 0.017205, 0.146234)
        plan("strict vertical rejects off-line measured start", measured, pose=contact,
             line=approach.position, failure="line/orientation tolerance")
        plan("rejoin measured descent endpoint", measured, pose=contact,
             line=approach.position, rejoin=True)
        contact.position.x += 0.03
        approach.position.x += 0.03
        plan("rejoin rejects start outside measured corridor", measured, pose=contact,
             line=approach.position, rejoin=True, failure="outside the vertical execution tolerance")

        plan("already home", home, joints=home)
        path, end = plan("parked HOME with deviations on all six axes",
                         [0.004, 0.003, 0.002, 0.001, -0.005, 0.004], joints=home)
        assert len(path.points) == 1 and end == home
        plan("parked HOME contact at measured J4", [-0.000628, 0.0, 0.000628, -0.003142, 0.0, 0.0],
             joints=home)
        # 停在 HOME 附近时模型存在 link2/link5 自接触：恢复窗口内的实测停姿必须能回 HOME。
        # 第一组是 2026-12-03 断电重启后记录的实测停姿（J5 偏 0.33 rad）。
        recovery_start = [0.08608, 0.0, 0.006912, -0.025133, 0.331124, 0.206717]
        recovery, end = plan("HOME recovery from a parked pose with modelled self contact", recovery_start,
                             joints=home)
        assert len(recovery.points) >= 1 and end == home
        np.testing.assert_allclose(recovery.points[0].positions, recovery_start, atol=1e-9)
        path, end = plan("HOME recovery with the wrist parked the other way",
                         [-0.15, 0.0, 0.0, -0.08, -0.35, -0.25], joints=home)
        assert len(path.points) >= 1 and end == home
        path, end = plan("HOME recovery from the small parked self contact",
                         [0.0, 0.0, 0.0, -0.03, 0.03, 0.0], joints=home)
        assert end == home
        path, end = plan("measured near-home sample recovers",
                         [0.081681, 0.0, 0.005655, -0.027018, 0.0, 0.206717], joints=home)
        assert end == home
        plan("self collision outside the HOME recovery window", [0.0, 0.0, 0.0, -0.12, 0.0, 0.0],
             joints=home, failure="link2 / link5")
        measured_home = np.array([0.073513, -0.001257, -0.000628, 0.011938, -0.002513, 0.206717])
        checked_home = execution.bounded_feedback_position(measured_home, ik.lower, ik.upper)
        plan("near-home read-only sample", checked_home, joints=home)
        plan("start outside joint limits", [0, -0.2, 0, 0, 0, 0], joints=home, failure="limits")
        plan("goal outside SDK joint limits", home, joints=[0, 3.3, 0, 0, 0, 0], failure="limits")
        plan("self collision", [1.85, 1.59, 1.56, -1.1, -2.98, -0.77], joints=home,
             failure="link3 / tool_link")
        plan("unreachable pose", home, pose=tool_pose(2.0, 0.0, 0.13), failure="unreachable")
        plan("table penetration", paths[1][2], pose=tool_pose(0.22, 0.0, 0.0),
             line=pre.position, failure="calibrated_table")
        plan("reject nonvertical line", paths[1][2], pose=tool_pose(0.24, 0.0, 0.05),
             line=pre.position, failure="vertical base_link")
    finally:
        node.destroy_node()
        rclpy.shutdown()

    wall_clock = execution.time
    try:
        for path, label, start, goal, line in paths:
            execution.time = Clock()
            sdk = TestSdk(start)
            measured, joint_error, line_error = execution.execute_trajectory(
                sdk, ik, path, label, controls, 0.08,
                line=(line.x, line.y, line.z) if line is not None else None,
                goal=pose_to_matrix(goal) if goal is not None else None,
            )
            assert sdk.queries == 1 and sdk.moves > 2 and joint_error < 1e-7
            np.testing.assert_allclose(measured.position, path.points[-1].positions, atol=1e-7)
            print(f"PASS executor {label} | position frames={sdk.moves} TCP error={line_error*1000:.3f} mm")

        path = paths[0][0]
        for fault, expected in (("stale", "新鲜"), ("one stale motor", "新鲜"),
                                ("off path", "跟踪误差"), ("initial mismatch", "实测起点")):
            execution.time = Clock()
            sdk = TestSdk([0.02, 0, 0, 0, 0, 0] if fault == "initial mismatch" else home, fault)
            try:
                execution.execute_trajectory(sdk, ik, path, fault, controls, 0.08)
            except RuntimeError as error:
                assert expected in str(error), (fault, error)
                assert sdk.queries == 1
                assert sdk.moves == (0 if fault == "initial mismatch" else 1)
                print(f"PASS executor {fault} | {error}")
            else:
                raise AssertionError(f"{fault}: executor continued")
        execution.time = Clock()
        sdk = TestSdk(home, "partial then refresh")
        execution.execute_trajectory(sdk, ik, path, "partial then refresh", controls, 0.08)
        assert sdk.queries == 1 and sdk.refreshes > 0
        print(f"PASS executor completes partial frames | same-position refreshes={sdk.refreshes}")

        execution.time = Clock()
        sdk = TestSdk(home, "terminal drift")
        execution.execute_trajectory(sdk, ik, path, "terminal drift", controls, 0.08)
        assert sdk.same_targets >= 8, sdk.same_targets
        print("PASS executor keeps position control until slow endpoint drift settles")

        execution.time = Clock()
        sdk = TestSdk(recovery_start)
        measured, joint_error, _ = execution.execute_trajectory(
            sdk, ik, recovery, "HOME recovery", controls, 0.08, home=True)
        assert sdk.moves > 1 and joint_error < 1e-7
        np.testing.assert_allclose(measured.position, home, atol=1e-7)
        print("PASS executor returns a parked self-contact pose to HOME")
        execution.time = Clock()
        sdk = TestSdk(home)
        try:
            execution.execute_trajectory(sdk, ik, recovery, "moved recovery start", controls, 0.08, home=True)
        except RuntimeError as error:
            assert "实测起点" in str(error) and sdk.moves == 0
            print(f"PASS executor {error}")
        else:
            raise AssertionError("Executor accepted a start that differs from the planned one")

        measured_home = np.array([0.0, -15 * math.tau / 10000, 0.0, 0.0, 0.0, 0.0])
        np.testing.assert_equal(execution.bounded_feedback_position(measured_home, ik.lower, ik.upper), home)
        measured_home[1] = -16 * math.tau / 10000
        try:
            execution.bounded_feedback_position(measured_home, ik.lower, ik.upper)
        except RuntimeError as error:
            print(f"PASS measured limit margin | {error}")
        else:
            raise AssertionError("Accepted four encoder counts outside the URDF limit")
    finally:
        execution.time = wall_clock


if __name__ == "__main__":
    main()
