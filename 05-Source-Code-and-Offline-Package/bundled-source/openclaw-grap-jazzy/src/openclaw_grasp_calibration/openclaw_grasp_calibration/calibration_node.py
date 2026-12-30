#!/usr/bin/env python3
"""Run 15-point eye-to-hand calibration through the existing ROS services."""

import json
import os
import shutil
import subprocess
import tempfile
import time
from dataclasses import asdict, dataclass
from datetime import datetime
from pathlib import Path
from threading import Event, Thread
from uuid import uuid4

import cv2
import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import Image
from std_msgs.msg import String

from openclaw_grasp_interfaces.srv import (
    CaptureRgbd,
    CaptureTcp,
    FinishCalibration,
    SetGripper,
    SetTeachMode,
)

from .calibration_core import (
    Intrinsics,
    enforce_fit_coverage,
    fit_rigid_transform,
    select_tip_point,
    table_height,
    validate_transform,
)
from .calibration_web import CalibrationWeb, valid_probe_length_mm


ROLES = (
    ["table"] * 8
    + ["elevated"] * 4
    + ["validation-table"] * 2
    + ["validation-elevated"]
)

CALIBRATION_DATA_ROOT = (
    "src/openclaw_grasp_calibration/calibration_data"
)
ROLE_PROMPTS = {
    "table": ("Table fitting point", "Touch the probe tip to the table. Spread points across the workspace."),
    "elevated": ("Elevated fitting point", "Hold the tip 80–120 mm above the table. Spread points across the workspace."),
    "validation-table": ("Table validation point", "Touch the tip to the table at a new location for independent validation."),
    "validation-elevated": ("Elevated validation point", "Hold the tip 80–120 mm above the table at a new location for independent validation."),
}


@dataclass
class Sample:
    role: str
    click_pixel: list
    depth_pixel: list
    depth_m: float
    camera_point_m: list
    robot_point_m: list
    joints_rad: list
    captured_at: float


def _write_progress(session_dir, tool_length, samples, status, reason=""):
    """每接受一个点就刷新进度；中断时仍保留已采集诊断。"""
    progress = {
        "schema_version": 2,
        "status": status,
        "reason": reason,
        "tool_length_m": float(tool_length),
        "accepted_count": len(samples),
        "samples": [asdict(sample) for sample in samples],
    }
    path = session_dir / "progress.json"
    temporary = path.with_suffix(".json.tmp")
    with open(temporary, "w", encoding="utf-8") as output:
        json.dump(progress, output, ensure_ascii=False, indent=2)
        output.flush()
        os.fsync(output.fileno())
    os.replace(temporary, path)


def wait_for_rgbd(
    capture,
    timeout_sec,
    retry_interval_sec=0.2,
    *,
    monotonic=time.monotonic,
    sleep=time.sleep,
    on_retry=None,
):
    """等待相机产生第一组 RGB-D；启动阶段短暂未就绪不应结束标定。"""
    deadline = monotonic() + float(timeout_sec)
    retry_reported = False
    while True:
        try:
            return capture()
        except (RuntimeError, TimeoutError) as exc:
            if monotonic() >= deadline:
                raise RuntimeError(
                    f"Timed out waiting for synchronized RGB-D ({float(timeout_sec):.1f} s). {exc}"
                ) from exc
            if on_retry is not None and not retry_reported:
                on_retry(str(exc))
                retry_reported = True
            sleep(float(retry_interval_sec))


class CalibrationNode(Node):
    """保留原 15 点流程，同时把相机与机械臂替换为 ROS 2 客户端。"""

    def __init__(self):
        super().__init__("calibration_node")
        defaults = {
            "camera_only": False,
            "probe_gripper_position": 0.0,
            "gripper_velocity": 0.20,
            "gripper_max_torque": 0.50,
            "service_timeout_sec": 20.0,
            "finish_service_timeout_sec": 45.0,
            "camera_ready_timeout_sec": 30.0,
            "output_root": CALIBRATION_DATA_ROOT,
            "active_config": f"{CALIBRATION_DATA_ROOT}/active.yaml",
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self._bridge = CvBridge()
        self._status_pub = self.create_publisher(String, "/calibration/status", 10)
        self._camera = self.create_client(CaptureRgbd, "/camera/capture_rgbd")
        self.camera_only = self.get_parameter("camera_only").value
        if not self.camera_only:
            self._tcp = self.create_client(CaptureTcp, "/arm/capture_tcp")
            self._teach = self.create_client(SetTeachMode, "/arm/set_teach_mode")
            self._gripper = self.create_client(SetGripper, "/arm/set_gripper")
            self._finish = self.create_client(FinishCalibration, "/arm/finish_calibration")

    def start_preview(self, web):
        last_frame = 0.0

        def update_preview(message):
            nonlocal last_frame
            now = time.monotonic()
            if now - last_frame < 0.16:
                return
            last_frame = now
            try:
                image = self._bridge.imgmsg_to_cv2(message, "bgr8")
                web.set_preview(_jpeg(image))
            except (cv2.error, RuntimeError) as exc:
                self.get_logger().warning(f"Preview frame unavailable: {exc}", throttle_duration_sec=5.0)

        self.create_subscription(Image, "/camera/color/image_raw", update_preview, qos_profile_sensor_data)

    def status(self, text):
        msg = String()
        msg.data = text
        self._status_pub.publish(msg)
        self.get_logger().info(text)

    def _call_service(self, client, request, timeout=None):
        timeout = (
            float(self.get_parameter("service_timeout_sec").value)
            if timeout is None else float(timeout)
        )
        if not client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(f"ROS service unavailable: {client.srv_name}.")
        future = client.call_async(request)
        finished = Event()
        future.add_done_callback(lambda _future: finished.set())
        if not finished.wait(timeout):
            client.remove_pending_request(future)
            raise TimeoutError(f"ROS service timed out: {client.srv_name}.")
        response = future.result()
        if response is None or not response.success:
            reason = "No response" if response is None else response.message
            self.get_logger().warning(f"{client.srv_name}: {reason}", throttle_duration_sec=5.0)
            raise RuntimeError(f"ROS service failed: {client.srv_name}. See the IQ8 terminal.")
        return response

    def set_teach_mode(self, enabled):
        request = SetTeachMode.Request()
        request.enabled = bool(enabled)
        return self._call_service(self._teach, request)

    def set_probe_gripper(self):
        request = SetGripper.Request()
        request.position = float(self.get_parameter("probe_gripper_position").value)
        request.velocity = float(self.get_parameter("gripper_velocity").value)
        request.max_torque = float(self.get_parameter("gripper_max_torque").value)
        return self._call_service(self._gripper, request)

    def finish_calibration(self, release_for_manual_return=False):
        request = FinishCalibration.Request()
        request.release_for_manual_return = bool(release_for_manual_return)
        timeout = float(self.get_parameter("finish_service_timeout_sec").value)
        return self._call_service(self._finish, request, timeout=timeout)

    def capture_tcp(self, tool_length_m):
        request = CaptureTcp.Request()
        request.tool_length_m = tool_length_m
        return self._call_service(self._tcp, request)

    def capture_rgbd(self):
        response = self._call_service(self._camera, CaptureRgbd.Request())
        color = self._bridge.imgmsg_to_cv2(response.color, "bgr8")
        depth = self._bridge.imgmsg_to_cv2(response.depth, "passthrough")
        if depth.dtype != np.uint16 or depth.shape != color.shape[:2]:
            raise RuntimeError("Expected an aligned 16-bit depth image in millimetres.")
        k = response.camera_info.k
        intrinsics = Intrinsics(float(k[0]), float(k[4]), float(k[2]), float(k[5]))
        return color, depth, intrinsics

    def capture_rgbd_when_ready(self):
        """允许相机驱动在节点启动后有一小段首帧准备时间。"""
        timeout = float(self.get_parameter("camera_ready_timeout_sec").value)
        # RGB 与深度流偶发几十毫秒不同步时会在下一帧自行恢复；只在最终
        # 超时时报告错误，避免实时预览期间重复输出无操作价值的日志。
        return wait_for_rgbd(self.capture_rgbd, timeout)


def _jpeg(image):
    ok, encoded = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 90])
    if not ok:
        raise RuntimeError("Could not encode the camera image.")
    return encoded.tobytes()


def _action(name, label):
    return {"id": name, "label": label}


CANCEL = _action("cancel", "Cancel calibration")
REPOSITION = _action("reposition", "Reposition and recapture")


def _prompt(web, title, guidance, *actions, **details):
    web.publish(title=title, guidance=guidance, actions=actions, **details)
    command = web.wait_action(rclpy.ok)
    if command["action"] == "cancel":
        raise KeyboardInterrupt("Calibration cancelled by the operator.")
    return command


def _select_tip(web, color, depth, intrinsics, point, *, camera_only=False):
    height, width = color.shape[:2]
    frame = {"id": uuid4().hex, "width": width, "height": height}
    jpeg = _jpeg(color)
    depth_m = depth.astype(np.float64) / 1000.0
    click, tip, error = None, None, ""
    guidance = "Click the probe tip. Clear selection to click again on this frozen image."
    if not camera_only:
        guidance += " Support the arm before confirming, repositioning or cancelling. The joints will be released."
    while True:
        actions = [_action("select", "Click the probe tip"), REPOSITION, CANCEL]
        if click is not None:
            actions.append(_action("clear", "Clear selection"))
        if tip is not None:
            actions.append(_action("confirm", "Confirm tip"))
        web.publish(
            title="Select the tip on the frozen image", guidance=guidance, point=point,
            frame=frame, jpeg=jpeg, actions=actions, click=click,
            used_pixel=tip.pixel if tip else None,
            depth_mm=tip.depth_median_m * 1000.0 if tip else None, error=error,
        )
        command = web.wait_action(rclpy.ok)
        match command["action"]:
            case "select":
                click = (command["x"], command["y"])
                try:
                    tip = select_tip_point(depth_m, *click, intrinsics)
                    error = ""
                except ValueError as exc:
                    tip = None
                    error = f"{exc}. Choose another pixel on this frozen image."
            case "clear":
                click, tip, error = None, None, ""
            case action:
                return action, click, tip


def _write_yaml(path, content):
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = None
    try:
        with tempfile.NamedTemporaryFile("w", encoding="utf-8", dir=path.parent, delete=False) as output:
            temporary = Path(output.name)
            yaml.safe_dump(content, output, allow_unicode=True, sort_keys=False)
            output.flush()
            os.fsync(output.fileno())
        os.replace(temporary, path)
    finally:
        if temporary and temporary.exists():
            temporary.unlink()


def _load_probe_length_mm(path):
    if not path.exists():
        return None
    with path.open(encoding="utf-8") as source:
        config = yaml.safe_load(source)
    if config is None:
        return None
    if not isinstance(config, dict):
        raise ValueError(f"Expected a YAML mapping in {path}.")
    length = config.get("probe_length_mm")
    if length is not None and not valid_probe_length_mm(length):
        raise ValueError(f"probe_length_mm in {path} must be empty or greater than 0 and at most 1000.")
    return length


def _save_active(path, fit, report, table_z):
    """验证通过后备份旧配置并原子激活新外参。"""
    path = Path(os.path.expanduser(path))
    backups = path.parent / "backups"
    backups.mkdir(parents=True, exist_ok=True)
    if path.exists():
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        shutil.copy2(path, backups / f"active_{stamp}.yaml")
    transform = np.asarray(fit.transform)
    euler = Rotation.from_matrix(transform[:3, :3].copy()).as_euler("xyz")
    _write_yaml(path, {
        "vision_node": {
            "ros__parameters": {
                "camera_to_robot": [*map(float, transform[:3, 3]), *map(float, euler)],
                "grasp_offset": [0.0, 0.0, 0.0],
                "table_height_robot": float(table_z),
            }
        }
    })


def _finish_arm_after_calibration(node, web, result):
    _prompt(
        web, "Prepare for automatic return",
        "Be ready to catch the probe. Clear the motion path and make sure the emergency stop is within reach.",
        _action("finish", "Release probe and return home"), result=result,
    )
    node.status("FINISHING: Checking the arm posture for automatic return.")
    response = node.finish_calibration()
    if not response.manual_required:
        node.status("RETURNED_HOME: Gripper open. Arm returned home.")
        return "The gripper is open and the arm has returned home."

    node.get_logger().warning(f"Manual return required: {response.message}")
    _prompt(
        web, "Manual return required",
        "Support the arm and hold the probe securely. Confirm only when ready to open the gripper and release the joints.",
        _action("manual_release", "I am supporting the arm and probe"), result=result,
    )
    node.finish_calibration(release_for_manual_return=True)
    _prompt(
        web, "Return the arm by hand",
        "The gripper is open and the joints are released. Keep supporting the arm while moving it back to its home position.",
        _action("manual_done", "Confirm manual return complete"), result=result,
    )
    node.status("MANUAL_RETURN_DONE: Operator confirmed manual return.")
    return "Manual return confirmed."


def _collect_point(node, web, index, role, tool_length_m):
    label, placement = ROLE_PROMPTS[role]
    point = {"number": index + 1, "total": len(ROLES), "type": label, "placement": placement}
    error = ""
    while True:
        node.status(f"POINT {index + 1}/{len(ROLES)}: {label}")
        _prompt(
            web, "Position the probe", "Select Freeze when the probe is in position.",
            _action("freeze", "Freeze"), CANCEL, point=point, error=error,
        )
        node.set_teach_mode(False)
        try:
            before = node.capture_tcp(tool_length_m)
            color, depth, intrinsics = node.capture_rgbd_when_ready()
        except (RuntimeError, TimeoutError) as exc:
            # Lock succeeded, so ask the operator to support the arm before releasing it.
            web.publish(title="Capture failed", point=point, error=str(exc),
                        guidance="Support the arm before releasing the joints.", actions=(REPOSITION, CANCEL))
            action = web.wait_action(rclpy.ok)["action"]
            error = ""
        else:
            action, click, tip = _select_tip(web, color, depth, intrinsics, point)
            if action == "confirm":
                try:
                    after = node.capture_tcp(tool_length_m)
                    movement = np.linalg.norm(np.asarray(after.extended_tip) - np.asarray(before.extended_tip))
                    if movement <= 0.002:
                        return color, depth, Sample(
                            role=role,
                            click_pixel=list(click),
                            depth_pixel=list(tip.pixel),
                            depth_m=float(tip.depth_median_m),
                            camera_point_m=tip.point_camera.tolist(),
                            robot_point_m=list(after.extended_tip),
                            joints_rad=list(after.joints),
                            captured_at=float(after.captured_at),
                        )
                    error = f"TCP moved {movement * 1000:.1f} mm during selection (limit 2 mm). Recapture this point."
                except (RuntimeError, TimeoutError) as exc:
                    error = f"TCP check failed. Recapture this point. {exc}"
                node.get_logger().warning(f"[REJECT] {error}")
            else:
                error = ""
        node.set_teach_mode(True)
        if action == "cancel":
            raise KeyboardInterrupt("Calibration cancelled by the operator.")


def run_workflow(node, web):
    output_root = Path(os.path.expanduser(str(node.get_parameter("output_root").value)))
    probe_config = output_root / "probe.yaml"
    saved_length_mm = _load_probe_length_mm(probe_config)
    _prompt(
        web, "Mount the calibration probe",
        "Wait for startup homing to finish and the arm to stop. "
        "Centre the rigid probe in the gripper and keep the emergency stop within reach. "
        "Confirm to close the gripper.",
        _action("mount", "Close gripper"), CANCEL,
    )
    node.capture_rgbd_when_ready()
    node.set_probe_gripper()
    try:
        measurement = _prompt(
            web, "Measure the clamped probe",
            "Check that the probe is secure. Measure from the nominal TCP to the tip along the tool axis. "
            "Support the arm before confirming. The joints will be released.",
            _action("confirm_length", "Confirm length and release joints"), CANCEL,
            probe_length_mm=saved_length_mm,
        )
    except KeyboardInterrupt as exc:
        if rclpy.ok():
            raise KeyboardInterrupt("Calibration cancelled. The gripper still holds the probe.") from exc
        raise
    length_mm = measurement["tool_length_mm"]
    if length_mm != saved_length_mm:
        _write_yaml(probe_config, {"probe_length_mm": length_mm})
    tool_length = length_mm / 1000.0
    node.set_teach_mode(True)

    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    session_dir = output_root / "sessions" / stamp
    session_dir.mkdir(parents=True, exist_ok=True)
    samples = []
    try:
        for index, role in enumerate(ROLES):
            color, depth, sample = _collect_point(node, web, index, role, tool_length)
            try:
                cv2.imwrite(str(session_dir / f"point_{index + 1:02d}_rgb.png"), color)
                cv2.imwrite(str(session_dir / f"point_{index + 1:02d}_depth.png"), depth)
                samples.append(sample)
                _write_progress(session_dir, tool_length, samples, "collecting")
            finally:
                node.set_teach_mode(True)
            node.get_logger().info(
                f"[ACCEPT] camera={np.round(sample.camera_point_m, 5)} "
                f"robot={np.round(sample.robot_point_m, 5)}"
            )

        fit_samples = samples[:12]
        validation_samples = samples[12:]
        camera_fit = np.asarray([sample.camera_point_m for sample in fit_samples])
        robot_fit = np.asarray([sample.robot_point_m for sample in fit_samples])
        fit = fit_rigid_transform(camera_fit, robot_fit)
        enforce_fit_coverage(robot_fit, [sample.role for sample in fit_samples], fit.inlier_mask)
        report = validate_transform(
            fit.transform,
            np.asarray([sample.camera_point_m for sample in validation_samples]),
            np.asarray([sample.robot_point_m for sample in validation_samples]),
        )
        table_z = table_height(
            np.asarray([sample.robot_point_m for sample in fit_samples if sample.role == "table"])
        )
        diagnostic = {
            "schema_version": 2,
            "tool_length_m": tool_length,
            "samples": [asdict(sample) for sample in samples],
            "transform": fit.transform.tolist(),
            "fit_residuals_m": fit.residuals_m.tolist(),
            "fit_inlier_mask": fit.inlier_mask.tolist(),
            "validation": {
                "passed": report.passed,
                "errors_m": report.errors_m.tolist(),
                "mean_error_m": report.mean_error_m,
                "max_error_m": report.max_error_m,
                "max_abs_z_error_m": report.max_abs_z_error_m,
            },
            "table_height_robot_m": table_z,
        }
        with open(session_dir / "session.json", "w", encoding="utf-8") as output:
            json.dump(diagnostic, output, ensure_ascii=False, indent=2)
        result = {
            "passed": report.passed,
            "errors_mm": (report.errors_m * 1000).tolist(),
            "mean_mm": report.mean_error_m * 1000,
            "max_mm": report.max_error_m * 1000,
            "max_z_mm": report.max_abs_z_error_m * 1000,
        }
        if not report.passed:
            _write_progress(session_dir, tool_length, samples, "validation_failed")
            node.status("FAILED: Independent validation failed.")
            result["activation"] = "Activation unavailable"
        else:
            decision = _prompt(
                web, "Review the validation results", "Choose whether to apply the new calibration.",
                _action("activate", "Activate calibration"), _action("decline", "Finish without activating"),
                result=result,
            )
            if decision["action"] == "activate":
                _save_active(str(node.get_parameter("active_config").value), fit, report, table_z)
                _write_progress(session_dir, tool_length, samples, "complete")
                node.status("DONE: Calibration passed and is active.")
                result["activation"] = "Calibration activated"
            else:
                _write_progress(session_dir, tool_length, samples, "complete_not_activated")
                node.status("NOT_ACTIVATED: Calibration completed without activation.")
                result["activation"] = "Finished without activating"
        return _finish_arm_after_calibration(node, web, result), result
    except (Exception, KeyboardInterrupt) as exc:
        status = "cancelled" if isinstance(exc, KeyboardInterrupt) else "failed"
        _write_progress(
            session_dir,
            tool_length,
            samples,
            status,
            str(exc) or type(exc).__name__,
        )
        if isinstance(exc, KeyboardInterrupt) and rclpy.ok():
            raise KeyboardInterrupt("Calibration cancelled. The gripper still holds the probe.") from exc
        raise


def run_camera_check(node, web):
    message, error = "", ""
    while True:
        _prompt(
            web, "Camera-only check", "Freeze a synchronized color and depth frame to test tip selection.",
            _action("freeze", "Freeze"), CANCEL, note=message, error=error,
        )
        try:
            color, depth, intrinsics = node.capture_rgbd_when_ready()
        except (RuntimeError, TimeoutError) as exc:
            message, error = "", str(exc)
            continue
        action, click, tip = _select_tip(web, color, depth, intrinsics, None, camera_only=True)
        if action == "cancel":
            raise KeyboardInterrupt("Camera check cancelled by the operator.")
        error = ""
        if action == "confirm":
            message = f"Confirmed pixel {click}; depth pixel {tip.pixel} at {tip.depth_median_m * 1000:.1f} mm."
        else:
            message = "Frozen frame discarded. Reposition the probe, then select Freeze for a new frame."


def main(args=None):
    rclpy.init(args=args)
    node = CalibrationNode()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    ros_thread = Thread(target=executor.spin, daemon=True)
    ros_thread.start()
    try:
        share = Path(get_package_share_directory("openclaw_grasp_calibration"))
        with CalibrationWeb((share / "calibration.html").read_bytes()) as web:
            node.start_preview(web)
            interfaces = subprocess.check_output(
                ["ip", "-br", "-4", "addr", "show", "up", "scope", "global"], text=True,
            ).splitlines()
            addresses = []
            for line in interfaces:
                _, state, *networks = line.split()
                if state in {"UP", "UNKNOWN"}:
                    addresses.extend(network.split("/")[0] for network in networks)
            for address in addresses:
                print(f"Calibration: http://{address}:{web.server_port}/#{web.operator_key}", flush=True)
            if not addresses:
                node.get_logger().warning("Connect the IQ8 to the LAN, then restart to print its operator link.")
            web_thread = Thread(target=web.serve_forever, daemon=True)
            web_thread.start()
            try:
                try:
                    if node.camera_only:
                        run_camera_check(node, web)
                    else:
                        guidance, result = run_workflow(node, web)
                    title, error = "Calibration finished", ""
                except KeyboardInterrupt as exc:
                    if not rclpy.ok():
                        return
                    title, error = "Session cancelled", ""
                    guidance, result = str(exc), None
                    node.status(f"CANCELLED: {guidance}")
                except Exception as exc:
                    title, error = "Calibration stopped", str(exc)
                    guidance = "Check the IQ8 terminal and the equipment before restarting."
                    result = web.state().get("result")
                    node.get_logger().error(f"Calibration stopped: {type(exc).__name__}: {exc}")
                    node.status("ERROR: Calibration stopped. See the IQ8 terminal.")
                _prompt(web, title, guidance, _action("close", "Close session"), result=result, error=error)
            except KeyboardInterrupt:
                pass
            finally:
                web.shutdown()
                web_thread.join()
    finally:
        executor.shutdown()
        ros_thread.join(timeout=2.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
