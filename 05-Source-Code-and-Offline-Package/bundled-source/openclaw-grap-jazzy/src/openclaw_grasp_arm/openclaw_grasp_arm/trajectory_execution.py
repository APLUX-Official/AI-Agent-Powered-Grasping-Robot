"""Execute a checked MoveIt joint trajectory through Panthera's position frames."""

from dataclasses import dataclass
import time

import numpy as np
from scipy.spatial.transform import Rotation


JOINT_NAMES = [f"joint{i}" for i in range(1, 7)]
PERIOD = 0.05
FEEDBACK_DEADLINE = 0.10
FEEDBACK_REFRESH = 0.020
# Shared by measured joint limits, near-HOME starts, trajectory correction
# and gripper diagnostics. Planned positions retain the URDF limits.
FEEDBACK_LIMIT_MARGIN_RAD = 0.01
START_TOLERANCE = 0.008
HOME_TOLERANCE_RAD = 0.006
HOME_RECOVERY_RAD = 0.03
STOPPED_VELOCITY = 0.05
STATIONARY_SAMPLES = 6
TCP_PATH_TOLERANCE = 0.012
TCP_GOAL_TOLERANCE = 0.010
TCP_ANGLE_TOLERANCE = 5.0


class TrajectoryExecutionError(RuntimeError):
    """The trajectory failed after the executor began issuing position commands."""

    def __init__(self, message, feedback):
        super().__init__(message)
        self.feedback = feedback


@dataclass
class JointFeedback:
    stamps: np.ndarray
    position: np.ndarray
    velocity: np.ndarray
    fault: list


def _snapshot(arm):
    # MotorState is a reference into the SDK receiver's cache. Copy the fields now.
    stamps, position, velocity, fault = [], [], [], []
    for motor in arm.get_current_state():
        stamp = motor.time
        position.append(motor.position)
        velocity.append(motor.velocity)
        fault.append(motor.fault)
        stamps.append(stamp if motor.time == stamp else 0.0)
    return JointFeedback(np.asarray(stamps), np.asarray(position), np.asarray(velocity), fault)


def bounded_feedback_position(position, lower, upper):
    """Represent a sample within the measurement margin of a model stop at that stop."""
    if np.any(position < lower - FEEDBACK_LIMIT_MARGIN_RAD) or np.any(position > upper + FEEDBACK_LIMIT_MARGIN_RAD):
        raise RuntimeError(f"实测关节位置越限：{position.round(6).tolist()}")
    return np.clip(position, lower, upper)


def _wait_for_feedback(arm, previous, deadline):
    refresh = time.monotonic() + FEEDBACK_REFRESH
    while time.monotonic() < deadline:
        feedback = _snapshot(arm)
        if feedback.stamps.shape != (6,):
            raise RuntimeError("Panthera 未返回六轴反馈")
        # SDK time is host wall time in ms. The wait deadline uses monotonic time.
        if (np.all(feedback.stamps > previous) and np.ptp(feedback.stamps) <= 2 * FEEDBACK_REFRESH
                and np.all(np.abs(time.time() - feedback.stamps) <= FEEDBACK_DEADLINE)):
            if any(feedback.fault):
                raise RuntimeError(f"Panthera 六轴故障码 {feedback.fault}")
            if not np.isfinite(feedback.position).all() or not np.isfinite(feedback.velocity).all():
                raise RuntimeError("Panthera 反馈含无效数值")
            return feedback
        now = time.monotonic()
        if refresh <= now < deadline:
            # CAN1 can return duplicate motor IDs and omit an axis. Refresh the same
            # staged frame, and keep waiting for all six axes within the original budget.
            arm.motor_send_cmd()
            refresh = now + FEEDBACK_REFRESH
        time.sleep(0.002)
    raise TimeoutError("Panthera 未在 100 ms 内返回整组新鲜六轴反馈")


def query_feedback(arm):
    """Only for stationary boundaries, where overwriting the TX frame is allowed."""
    before = _snapshot(arm).stamps
    arm.send_get_motor_state_cmd()
    return _wait_for_feedback(arm, before, time.monotonic() + FEEDBACK_DEADLINE)


def _trajectory_arrays(trajectory, lower, upper, limit, acceleration, timeout):
    if trajectory.joint_names != JOINT_NAMES or not trajectory.points:
        raise ValueError("规划轨迹关节顺序错误或轨迹为空")
    times = np.asarray([p.time_from_start.sec + 1e-9 * p.time_from_start.nanosec
                        for p in trajectory.points])
    positions = np.asarray([p.positions for p in trajectory.points])
    speeds = np.asarray([p.velocities for p in trajectory.points])
    accels = np.asarray([p.accelerations for p in trajectory.points])
    if (times[0] != 0 or np.any(np.diff(times) <= 0) or times[-1] >= timeout
            or positions.shape != (len(times), 6) or not np.isfinite(positions).all()
            or np.any(positions < lower) or np.any(positions > upper)):
        raise ValueError("规划轨迹时间或关节位置限位错误")
    if len(times) > 1:
        if (speeds.shape != positions.shape or accels.shape != positions.shape
                or not np.isfinite(speeds).all() or not np.isfinite(accels).all()
                or np.any(np.abs(speeds) > limit + 1e-6)
                or np.any(np.abs(accels) > acceleration + 1e-6)):
            raise ValueError("规划轨迹超出速度或加速度限制")
    return times, positions, speeds


def _approach_offset(ik, reference, base, gravity, tolerance):
    # J2 can reverse its gravity torque between HOME and the pre-grasp pose.
    # One scale for the whole path keeps the offset smooth through zero torque.
    peak = np.max(np.abs(gravity))
    direction = gravity / peak if peak > 1e-8 else np.zeros_like(gravity)
    room = np.where(direction > 0, ik.upper - base, base - ik.lower)
    remaining = tolerance - (base - reference) * np.sign(direction)
    # Smoothly narrow each axis at its own limit, including any held support.
    scale = np.clip(np.minimum(room, remaining) / (2 * tolerance), 0.0, 1.0)
    return tolerance * direction * scale * (2.0 - scale)


def command_corridor(ik, times, positions, controls, tolerance, previous_command, park_at_home, approach):
    """Prepare the checked range of SDK positions at each trajectory sample."""
    velocity, acceleration, _, _, timeout = controls
    # Only vertical motions use the fixed gravity direction of the endpoint.
    torque = np.zeros(6) if park_at_home or approach else ik.gravity_torque(positions[-1])
    peak = np.max(np.abs(torque))
    direction = torque / peak if peak > 1e-8 else np.zeros(6)
    axes = np.abs(direction) > 1e-8
    direction[~axes] = 0.0
    if previous_command is None:
        previous_command = positions[0]
    held_offset = previous_command - positions[0]
    start_torque = ik.gravity_torque(positions[0]).copy()
    measured_support = (
        (np.abs(held_offset) > FEEDBACK_LIMIT_MARGIN_RAD)
        & ~np.isclose(start_torque, 0.0)
        & (held_offset * start_torque > 0.0)
    )
    ramp_time = velocity / acceleration
    gain_rate = velocity / (8 * tolerance)
    gain_acceleration = acceleration / (8 * tolerance)
    # Reserve tracking headroom on the long approach before checking both edges.
    duration = times[-1] * (1.8 if approach else 1.25)
    while True:
        ticks = np.arange(int(np.ceil(duration / PERIOD)) + 1) * PERIOD
        if ticks[-1] + STATIONARY_SAMPLES * PERIOD >= timeout:
            raise RuntimeError("命令轨迹按关节速度和加速度限值调整后，超过配置的运动时长")
        reference = np.column_stack([
            np.interp(ticks, times * (ticks[-1] / times[-1]), joint) for joint in positions.T
        ])
        blend = np.minimum(ticks / min(ramp_time, ticks[-1]), 1.0)
        blend = blend**2 * (3.0 - 2.0 * blend)
        support = np.zeros_like(reference)
        if approach or np.any(measured_support):
            gravity = np.asarray([ik.gravity_torque(q).copy() for q in reference])
        if np.any(measured_support):
            measured = np.clip(held_offset, -tolerance, tolerance)
            relative = np.clip(np.divide(gravity, start_torque, out=np.zeros_like(gravity),
                                         where=measured_support), 0.0, 1.0)
            support = measured * relative**2 * (3.0 - 2.0 * relative)
        if park_at_home:
            fade = np.minimum((ticks[-1] - ticks) / ramp_time, 1.0)
            fade = fade**2 * (3.0 - 2.0 * fade)
            support *= fade[:, None]
        # The first command is the command already held by the SDK.
        support += (1.0 - blend[:, None]) * (held_offset - support[0])
        base = np.clip(reference + support, ik.lower, ik.upper)
        if approach:
            offset = _approach_offset(ik, reference, base, gravity, tolerance)
        elif np.any(axes):
            sign = np.sign(direction[axes])
            limit = np.where(sign > 0.0, ik.upper[axes], ik.lower[axes])
            room = (limit - base[:, axes]) / direction[axes]
            remaining_correction = tolerance - (base[:, axes] - reference[:, axes]) * sign
            # Leave the joint limit smoothly. Hard clipping the strip at the
            # limit produces a corner even when the nominal path is smooth.
            factors = np.clip(np.column_stack((room, remaining_correction / np.abs(direction[axes])))
                              / (2 * tolerance), 0.0, 1.0)
            width = tolerance * np.prod(factors * (2.0 - factors), axis=1)
            offset = width[:, None] * direction
        else:
            offset = np.zeros_like(base)
        edge = base + offset

        # Bound velocity and acceleration for any allowed changes in the fraction
        # selected from the strip, including the first and last SDK commands.
        base_speed = np.diff(base, axis=0, prepend=base[:1], append=base[-1:]) / PERIOD
        edge_speed = np.diff(edge, axis=0, prepend=edge[:1], append=edge[-1:]) / PERIOD
        padded_offset = np.vstack((offset[:1], offset, offset[-1:]))
        command_speed = np.max(np.maximum(np.abs(base_speed), np.abs(edge_speed))
                               + gain_rate * np.abs(padded_offset[1:]))
        base_acceleration = np.diff(base_speed, axis=0) / PERIOD
        edge_acceleration = np.diff(edge_speed, axis=0) / PERIOD
        command_acceleration = np.max(
            np.maximum(np.abs(base_acceleration), np.abs(edge_acceleration))
            + gain_rate * np.abs(padded_offset[2:] - padded_offset[:-2]) / PERIOD
            + gain_acceleration * np.abs(padded_offset[:-2])
        )
        if command_speed <= velocity and command_acceleration <= acceleration:
            return ticks, reference, base, offset, gain_rate, gain_acceleration
        duration = ticks[-1] * max(1.1, command_speed / velocity, np.sqrt(command_acceleration / acceleration))


def execute_trajectory(
    arm, ik, trajectory, label, controls, tolerance, *,
    line=None, goal=None, on_feedback=None, keep_running=None,
    previous_command=None, check_corridor=None, on_command=None, home=False,
):
    """Stream validated points, confirming motion against fresh six-motor samples."""
    max_velocity, acceleration, torques, _, timeout = controls
    end_tolerance = HOME_TOLERANCE_RAD if home else tolerance
    times, positions, speeds = _trajectory_arrays(
        trajectory, ik.lower, ik.upper, max_velocity, acceleration, timeout
    )
    local_home_motion = home and len(times) > 1 and np.max(np.abs(positions - positions[-1])) <= HOME_RECOVERY_RAD
    if local_home_motion:
        # The planner checked the exact contact-release path. Do not offset or smooth it again.
        check_corridor = None
        previous_command = None
    approach = goal is not None and line is None
    if check_corridor is not None and len(times) > 1:
        times, positions, base, offsets, gain_rate, gain_acceleration = command_corridor(
            ik, times, positions, controls, tolerance, previous_command, park_at_home=goal is None,
            approach=approach,
        )
        check_corridor(positions, base, base + offsets)
        segment_speed = np.abs(np.diff(positions, axis=0)) / PERIOD
    else:
        segment_speed = np.maximum(np.abs(speeds[:-1]), np.abs(speeds[1:])) if len(times) > 1 else None
    if len(times) > 1 and times[-1] + STATIONARY_SAMPLES * PERIOD >= timeout:
        raise TimeoutError(f"{label}轨迹超出剩余运动时间")
    actual = query_feedback(arm)
    measured_start = (bounded_feedback_position(actual.position, ik.lower, ik.upper)
                      if local_home_motion else actual.position)
    start_error = np.max(np.abs(measured_start - positions[0]))
    start_speed = np.max(np.abs(actual.velocity))
    start_tolerance = FEEDBACK_LIMIT_MARGIN_RAD if local_home_motion else START_TOLERANCE
    if start_error > start_tolerance or start_speed > STOPPED_VELOCITY:
        raise RuntimeError(f"{label}实测起点偏离规划起点或仍在运动："
                           f"偏差 {start_error:.4f} rad，速度 {start_speed:.4f} rad/s")

    max_joint_error = 0.0
    max_line_error = 0.0

    def check_feedback(target, feedback, command, t):
        nonlocal max_joint_error, max_line_error
        bounded_feedback_position(feedback.position, ik.lower, ik.upper)
        joint_error = float(np.max(np.abs(target - feedback.position)))
        max_joint_error = max(max_joint_error, joint_error)
        if joint_error > tolerance:
            axis = int(np.argmax(np.abs(target - feedback.position)))
            raise RuntimeError(
                f"{label} J{axis + 1} 跟踪误差 {joint_error:.6f} rad，超过 {tolerance:.6f} rad，"
                f"参考={target[axis]:.6f}，实测={feedback.position[axis]:.6f}，"
                f"指令={command[axis]:.6f} rad，实测速度={feedback.velocity[axis]:.6f} rad/s，"
                f"轨迹时间={t:.3f}/{times[-1]:.3f} s"
            )
        if line is not None:
            tcp = ik.tool_pose(feedback.position)
            low, high = sorted((line[2], goal[2, 3]))
            nearest = [line[0], line[1], np.clip(tcp[2, 3], low, high)]
            error = float(np.linalg.norm(tcp[:3, 3] - nearest))
            max_line_error = max(max_line_error, error)
            angle = np.degrees(Rotation.from_matrix(goal[:3, :3].T @ tcp[:3, :3]).magnitude())
            if error > TCP_PATH_TOLERANCE or angle > TCP_ANGLE_TOLERANCE:
                raise RuntimeError(f"{label}实测 TCP 偏离直线 {error*1000:.1f} mm，姿态误差 {angle:.1f}°")

    def at_goal(feedback):
        return (np.max(np.abs(feedback.position - positions[-1])) <= end_tolerance
                and (goal is None or ik.verify(feedback.position, goal, TCP_GOAL_TOLERANCE, TCP_ANGLE_TOLERANCE)[0]))

    check_feedback(positions[0], actual, positions[0], 0.0)
    if len(times) == 1:
        if not at_goal(actual):
            raise RuntimeError(f"{label}实测未到位")
        return actual, max_joint_error, max_line_error

    sent = False
    started = time.monotonic()
    tick = started
    reference_time = 0.0
    stationary = []
    speed_cap = np.zeros(6)
    index = 0
    previous_reference = positions[0]
    command = previous_reference if previous_command is None else previous_command
    gain = gain_velocity = 0.0
    ramp = acceleration * PERIOD
    try:
        while True:
            elapsed = time.monotonic() - started
            if keep_running is not None and not keep_running():
                raise RuntimeError(f"{label}收到 ROS 停止信号")
            if elapsed >= timeout:
                raise TimeoutError(
                    f"{label}没有在 {timeout:.1f} s 内稳定到位；"
                    f"目标={positions[-1].round(4).tolist()}, 实测={actual.position.round(4).tolist()}"
                )
            if check_corridor is None:
                t = min(reference_time + PERIOD, times[-1])
                i = min(int(np.searchsorted(times, t, side="right")), len(times) - 1)
                fraction = (t - times[i - 1]) / (times[i] - times[i - 1])
                expected = positions[i - 1] + fraction * (positions[i] - positions[i - 1])
                requested_speed = segment_speed[i - 1]
                command = expected
            else:
                index = min(index + 1, len(times) - 1)
                t = times[index]
                expected = positions[index]
                requested_speed = segment_speed[index - 1]
                offset = offsets[index]
                error = previous_reference - actual.position
                # One gain drives all axes. Dropping a moving J2 from the projection
                # can let J3 drive the correction against J2's measured error.
                if not approach:
                    moving = np.maximum(requested_speed, np.abs(actual.velocity)) > max_velocity / 2
                    error = np.where(moving, 0.0, error)
                error = np.where(np.abs(error) <= FEEDBACK_LIMIT_MARGIN_RAD, 0.0, error)
                target_gain = gain
                if not stationary and np.max(np.abs(offset)) > FEEDBACK_LIMIT_MARGIN_RAD:
                    target_gain = np.clip(gain + 0.1 * np.dot(offset, error) / np.dot(offset, offset), 0.0, 1.0)
                # Brake before either boundary of the checked strip.
                distance = np.array([gain, 1.0 - gain])
                gain_ramp = gain_acceleration * PERIOD
                edge_speed = np.sqrt((gain_ramp / 2)**2 + 2 * gain_acceleration * distance) - gain_ramp / 2
                edge_speed = np.minimum(edge_speed, gain_rate)
                desired_rate = np.clip((target_gain - gain) / PERIOD, -edge_speed[0], edge_speed[1])
                gain_velocity += np.clip(desired_rate - gain_velocity, -gain_ramp, gain_ramp)
                gain = float(np.clip(gain + PERIOD * gain_velocity, 0.0, 1.0))
                next_command = base[index] + gain * offset
                requested_speed = np.maximum(requested_speed, np.abs(next_command - command) / PERIOD)
                command = next_command
            if t == times[-1]:
                # Continue towards the same checked endpoint. Base the settling cap
                # on the remaining measured distance and the configured deceleration.
                settling_speed = np.sqrt(2 * acceleration * np.abs(command - actual.position))
                requested_speed = np.maximum(requested_speed, settling_speed)
            speed_cap += np.clip(requested_speed - speed_cap, -ramp, ramp)
            speed_cap = np.minimum(speed_cap, max_velocity)

            delay = tick - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            sent_at = time.monotonic()
            if sent_at - started >= timeout or not np.all(
                np.abs(time.time() - actual.stamps) <= FEEDBACK_DEADLINE
            ):
                raise TimeoutError(f"{label}下发前已超时或反馈已过期")
            before = np.maximum(actual.stamps, _snapshot(arm).stamps)
            sent = True
            actual = None
            arm.pos_vel_MAXtqe(command, speed_cap, torques)
            if on_command is not None:
                on_command(command)
            # Position commands themselves return motor state. A query here overwrites the
            # SDK TX buffer, including the staged gripper command.
            actual = _wait_for_feedback(arm, before, sent_at + FEEDBACK_DEADLINE)
            check_feedback(expected, actual, command, t)
            previous_reference = expected
            if on_feedback is not None:
                on_feedback(actual)

            if t == times[-1]:
                if at_goal(actual) and np.max(np.abs(actual.velocity)) <= STOPPED_VELOCITY:
                    # A slow drift can slip below the individual speed samples.
                    # Hold the same command until the measured position also stays put.
                    if stationary and np.max(np.abs(actual.position - stationary[0])) > START_TOLERANCE / 2:
                        stationary.clear()
                    stationary.append(actual.position)
                    if len(stationary) == STATIONARY_SAMPLES:
                        return actual, max_joint_error, max_line_error
                else:
                    stationary.clear()
            reference_time = t
            tick = sent_at + PERIOD
    except Exception as error:
        if not sent:
            raise
        raise TrajectoryExecutionError(str(error), actual) from error
