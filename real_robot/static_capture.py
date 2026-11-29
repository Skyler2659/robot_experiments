"""Read a stationary single PiPER and calibrated fixed cameras without homing.

This records host read intervals and SDK message timestamps. It deliberately
does not claim exposure-time synchronization and is not an action backend.
"""

import time
from copy import deepcopy

import numpy as np
from scipy.spatial.transform import Rotation

from codeworld.observations import calibration, load, register_views
from codeworld.world import rigid

from .image_calibration import ImageRectifier
from .lab import make_lab_robot


def _check_realsense_profile(camera, settings, calibration_spec):
    """Reject a changed device/profile instead of using mismatched extrinsics."""
    if settings.get("type") != "intelrealsense":
        return None
    import pyrealsense2 as rs

    profile = camera.rs_profile
    serial = profile.get_device().get_info(rs.camera_info.serial_number)
    if serial != settings["serial_number_or_name"]:
        raise ValueError("RealSense serial differs from calibrated camera")
    stream = profile.get_stream(rs.stream.color).as_video_stream_profile()
    intr = stream.get_intrinsics()
    k = [[intr.fx, 0, intr.ppx], [0, intr.fy, intr.ppy], [0, 0, 1]]
    if ([intr.width, intr.height] != calibration_spec["image_size"]
            or not np.allclose(k, calibration_spec["K"], rtol=1e-5, atol=1e-3)
            or stream.fps() != settings["fps"]):
        raise ValueError("Live RealSense profile/intrinsics differ from calibration")
    if not np.allclose(intr.coeffs, 0, atol=1e-9):
        raise ValueError("Nonzero RealSense distortion requires model-specific rectification")
    return {"serial": serial, "image_size": [intr.width, intr.height],
            "fps": stream.fps(), "format": str(stream.format()), "K": k,
            "distortion_model": str(intr.model), "dist_coeffs": list(intr.coeffs)}


def _feedback(robot, *, previous=None, timeout_s=3):
    deadline = time.monotonic() + timeout_s
    while True:
        started = time.monotonic_ns()
        joints = deepcopy(robot.bus.robot.get_joint_angles())
        flange = deepcopy(robot.bus.robot.get_flange_pose())
        gripper = deepcopy(robot.bus.gripper.get_gripper_status())
        finished = time.monotonic_ns()
        messages = {"joints": joints, "flange": flange, "gripper": gripper}
        stamps = {
            name: float(msg.timestamp) for name, msg in messages.items() if msg is not None
        }
        ready = len(stamps) == 3 and all(np.isfinite(v) and v > 0 for v in stamps.values())
        if ready and (previous is None or all(stamps[k] > previous[k] for k in stamps)):
            q = np.asarray(joints.msg, dtype=float)
            pose = np.asarray(flange.msg, dtype=float)
            width = float(gripper.msg.value)
            if (q.shape != (6,) or pose.shape != (6,) or not np.isfinite(q).all()
                    or not np.isfinite(pose).all() or not np.isfinite(width) or width < -.0002):
                raise ValueError("Invalid measured PiPER joint/flange/gripper feedback")
            width = max(width, 0.)
            transform = np.eye(4)
            transform[:3, :3] = Rotation.from_euler("xyz", pose[3:]).as_matrix()
            transform[:3, 3] = pose[:3]
            return {
                "joints": q.tolist(), "gripper_width_m": width,
                "T_base_flange": transform.tolist(), "sdk_timestamps_s": stamps,
                "read_started_ns": started, "read_finished_ns": finished,
            }
        if time.monotonic() >= deadline:
            raise TimeoutError("No fresh PiPER feedback; check CAN interface, power and feedback stream")
        time.sleep(0.01)


def capture_static(config, output, *, robot_factory=None):
    settings = config["driver"]
    arms = config.get("arms", {})
    if config.get("backend") != "lab" or settings.get("robot_type") != "piper_follower":
        raise ValueError("Static capture requires backend=lab and the single-arm piper_follower driver")
    if len(arms) != 1:
        raise ValueError("Static capture needs exactly one arm in the experiment configuration")
    arm = next(iter(arms))
    if arm not in ("left", "right"):
        raise ValueError("Select left or right arm")
    base = rigid(arms[arm]["T_W_base"])
    camera_map = settings.get("camera_map") or {k: k for k in settings["cameras"]}
    if (not camera_map or len(set(camera_map.values())) != len(camera_map)
            or set(camera_map.values()) != set(config["cameras"])):
        raise ValueError("Static capture camera_map must cover each calibrated camera once")
    rectifiers = {}
    for source, view in camera_map.items():
        spec = config["cameras"][view]
        if spec.get("mount") != "fixed":
            raise ValueError("Static capture currently supports fixed cameras only")
        calibration(spec["K"], spec["T_W_camera"], spec["image_size"])
        rectification = settings.get("image_calibration", {}).get(source)
        if rectification:
            if (not np.allclose(rectification["rectified_K"], spec["K"])
                    or rectification["image_size"] != spec["image_size"]):
                raise ValueError("Rectification output must match camera K and image_size")
            rectifiers[source] = ImageRectifier(rectification)

    # The installed PiPER constructor starts a CAN receive thread. Do not call
    # follower.connect()/disconnect(): those enable, home and soft-disable motors.
    robot = (robot_factory or make_lab_robot)(settings)
    connected_cameras = []
    live_profiles = {}
    try:
        for source in camera_map:
            camera = robot.cameras[source]
            camera.connect()
            connected_cameras.append(camera)
            profile = _check_realsense_profile(
                camera, settings["cameras"][source], config["cameras"][camera_map[source]]
            )
            if profile is not None:
                live_profiles[source] = profile
        before = _feedback(robot)
        views = []
        for source, view in camera_map.items():
            camera = robot.cameras[source]
            started = time.monotonic_ns()
            rgb = np.asarray(camera.read()).copy()
            finished = time.monotonic_ns()
            if getattr(camera, "color_mode", None) == "bgr":
                rgb = rgb[..., ::-1].copy()
            if source in rectifiers:
                rgb = rectifiers[source](rgb)
            spec = config["cameras"][view]
            w, h = spec["image_size"]
            if rgb.dtype != np.uint8 or rgb.shape != (h, w, 3):
                raise ValueError(f"Image shape differs from calibration: {source}")
            views.append({
                "view_id": view, "image": rgb, "K": spec["K"],
                "T_W_C": spec["T_W_camera"],
                "timing": {"read_started_ns": started, "read_finished_ns": finished,
                           "exposure_ns": None, "clock": "host_monotonic_ns"},
            })
        after = _feedback(robot, previous=before["sdk_timestamps_s"])
        q_delta = float(np.max(np.abs(np.array(after["joints"]) - before["joints"])))
        width_delta = abs(after["gripper_width_m"] - before["gripper_width_m"])
        pose_before = np.asarray(before["T_base_flange"])
        pose_after = np.asarray(after["T_base_flange"])
        position_delta = float(np.linalg.norm(pose_after[:3, 3] - pose_before[:3, 3]))
        angle_delta = float(Rotation.from_matrix(
            pose_after[:3, :3] @ pose_before[:3, :3].T
        ).magnitude())
        if q_delta > 0.002 or width_delta > 0.0005 or position_delta > 0.002 or angle_delta > 0.01:
            raise RuntimeError("Robot moved during static capture; keep the arm and gripper stationary")
        state = {**after, "T_W_flange": (base @ pose_after).tolist()}
        record = register_views(
            output, views, frame=config["frame"], robot_state={arm: state},
            metadata={
                "source": "stationary_lab_snapshot", "synchronized": False,
                "timing_basis": "host camera read intervals; SDK timestamps retained without conversion",
                "robot_motion_sent": False, "feedback_before": before,
                "max_joint_change_rad": q_delta, "gripper_change_m": width_delta,
                "flange_position_change_m": position_delta, "flange_rotation_change_rad": angle_delta,
                "calibration_status": config.get("calibration_status", "unspecified"),
                "verified_camera_profiles": live_profiles,
            },
        )
        path, _, _ = load(output, record["capture"])
        return path
    finally:
        try:
            for camera in reversed(connected_cameras):
                camera.disconnect()
        finally:
            robot.bus.disconnect()
