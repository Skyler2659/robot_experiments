"""Single-arm PiPER acquisition with a fixed RealSense and an optional wrist view."""

import time
from collections import deque
from functools import lru_cache
from pathlib import Path
from threading import Condition, Event, Thread

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation, Slerp

from codeworld.collision import RobotGeometry
from codeworld.world import read

from .lab import ArmState
from .scene import resolve_asset
from .wrist_recording import WristRecording


_MAX_TOP_AGE_NS = 250_000_000


def _milliseconds(ns):
    return None if ns is None else round(ns / 1e6, 1)


class SinglePiper:
    holds_position_on_disconnect = True

    def __init__(self, robot, settings):
        arms = tuple(settings["motor_keys"])
        if set(robot.cameras) != {"top"} or arms not in (("left",), ("right",)):
            raise ValueError("This site requires one PiPER follower and one fixed top camera")
        self.side = arms[0]
        self.bus = robot.bus
        self.wrist = WristRecording(settings["site_wrist"]) if settings.get("site_wrist") else None
        self.cameras = {**robot.cameras, **({"r_wrist": self.wrist} if self.wrist else {})}
        self.action_features = robot.action_features
        self.sample_tolerance = int(settings.get("site_sample_tolerance_ns", 15_000_000))
        self.grip_contact_min_width_m = float(settings.get("site_grip_contact_min_width_m", .010))
        if not 0 < self.grip_contact_min_width_m <= .08:
            raise ValueError("Invalid minimum PiPER contact width")
        self.connected = False
        self.shutdown = Event()
        self.interrupted = Event()
        self.condition = Condition()
        self.worker = None
        self.latest = None
        self.failure = None
        self.contact_sample = None
        self.samples = deque(maxlen=512)
        self.top_diagnostics = {
            "frames": 0, "matched": 0, "wrong_clock": 0, "unmatched": 0,
            "last_frame_ns": None, "last_domain": None, "last_match_gap_ns": None,
        }

    @property
    def is_connected(self):
        return self.connected

    def connect(self):
        # CAN receive was opened by the LeRobot constructor. Opening an
        # observation does not enable motors, close the jaw, or home.
        camera = self.cameras["top"]
        try:
            camera.connect()
            if self.wrist is not None:
                self.wrist.start()
            from pyrealsense2 import camera_info, option

            for sensor in camera.rs_profile.get_device().query_sensors():
                if sensor.get_info(camera_info.name) == "RGB Camera":
                    sensor.set_option(option.global_time_enabled, 1)
                    break
            self.worker = Thread(target=self._acquire, name="piper-top-observation", daemon=True)
            self.worker.start()
            self.connected = True
            self.get_observation()
        except BaseException:
            self.disconnect()
            raise

    def disconnect(self):
        self.shutdown.set()
        if self.worker is not None:
            self.worker.join()
        try:
            camera = self.cameras["top"]
            if camera.is_connected:
                camera.disconnect()
        finally:
            try:
                if self.wrist is not None:
                    self.wrist.close()
            finally:
                self.bus.disconnect()
                self.connected = False

    def _sample(self, clock_offset):
        joints = self.bus.robot.get_joint_angles()
        gripper = self.bus.gripper.get_gripper_status()
        if joints is None or gripper is None:
            return None
        joint_time = int(joints.timestamp * 1e9) + clock_offset
        gripper_time = int(gripper.timestamp * 1e9) + clock_offset
        if abs(joint_time - gripper_time) > self.sample_tolerance:
            return None
        q = np.asarray(joints.msg, dtype=float).copy()
        width = float(gripper.msg.value)
        if q.shape != (6,) or not np.isfinite(q).all() or not np.isfinite(width) or not -.0002 <= width <= .08:
            return None
        # CAN reports signed 0.1 mm counts, including occasional -1 at fully closed.
        width = max(width, 0.)
        values = {f"joint_{i}.pos": x * self.bus.joint_factor for i, x in enumerate(q, 1)}
        values["gripper.pos"] = width * 1e6
        return joint_time, gripper_time, values, q, width

    def _match_sample(self, exposure):
        return min(self.samples, key=lambda row: max(abs(row[0]-exposure), abs(row[1]-exposure)))

    def read_state_at(self, exposure):
        with self.condition:
            matched = self._match_sample(exposure)
        joint_ns, jaw_ns, _, joints, width = matched
        if max(abs(joint_ns-exposure), abs(jaw_ns-exposure)) > self.sample_tolerance:
            raise TimeoutError("No PiPER feedback close enough to this camera frame")
        model, flange, _ = _geometry(self.side)
        transform = model.frames(self.side, joints, 0.)[flange]
        return {self.side: ArmState(joints.tolist(), transform.tolist(), width, joint_ns)}

    def _acquire(self):
        from pyrealsense2 import timestamp_domain

        camera = self.cameras["top"]
        try:
            while not self.shutdown.is_set():
                clock_offset = time.monotonic_ns() - time.time_ns()
                sample = self._sample(clock_offset)
                if sample is not None:
                    with self.condition:
                        if not self.samples or sample[0] > self.samples[-1][0] + 50_000:
                            self.samples.append(sample)
                frames = camera.rs_pipeline.poll_for_frames()
                frame = frames.get_color_frame() if frames else None
                if frame:
                    now = time.monotonic_ns()
                    domain = frame.get_frame_timestamp_domain()
                    self.top_diagnostics["frames"] += 1
                    self.top_diagnostics["last_frame_ns"] = now
                    self.top_diagnostics["last_domain"] = str(domain)
                    if domain != timestamp_domain.global_time:
                        self.top_diagnostics["wrong_clock"] += 1
                    elif self.samples:
                        exposure = int(frame.get_timestamp() * 1e6) + clock_offset
                        matched = self._match_sample(exposure)
                        gap = max(abs(stamp - exposure) for stamp in matched[:2])
                        self.top_diagnostics["last_match_gap_ns"] = gap
                        if 0 <= now - exposure <= _MAX_TOP_AGE_NS and gap <= self.sample_tolerance:
                            rgb = np.array(frame.get_data(), copy=True)
                            obs = {
                                **matched[2], "top": rgb,
                                "_embodied2code": {
                                    "exposure_ns": {"top": exposure},
                                    "arms": {self.side: {"timestamp_ns": matched[0]}},
                                },
                            }
                            with self.condition:
                                self.latest = obs
                                self.top_diagnostics["matched"] += 1
                                self.condition.notify_all()
                        else:
                            self.top_diagnostics["unmatched"] += 1
                    else:
                        self.top_diagnostics["unmatched"] += 1
                self.shutdown.wait(.002)
        except Exception as exc:
            with self.condition:
                self.failure = exc
                self.condition.notify_all()

    def _get_top(self, deadline, after_ns=-1):
        with self.condition:
            while True:
                if self.failure is not None:
                    raise RuntimeError("PiPER–RealSense acquisition failed") from self.failure
                if self.latest is not None:
                    exposure = self.latest["_embodied2code"]["exposure_ns"]["top"]
                    if after_ns < exposure and 0 <= time.monotonic_ns() - exposure <= _MAX_TOP_AGE_NS:
                        return self.latest
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    diag = self.top_diagnostics.copy()
                    now = time.monotonic_ns()
                    frame_age = diag["last_frame_ns"]
                    sample_age = self.samples[-1][0] if self.samples else None
                    raise TimeoutError(
                        "No fresh RealSense exposure matched to PiPER feedback "
                        f"(frames={diag['frames']}, matched={diag['matched']}, "
                        f"wrong_clock={diag['wrong_clock']}, unmatched={diag['unmatched']}, "
                        f"last_domain={diag['last_domain']}, "
                        f"last_frame_age_ms={_milliseconds(None if frame_age is None else now - frame_age)}, "
                        f"last_can_age_ms={_milliseconds(None if sample_age is None else now - sample_age)}, "
                        f"last_match_gap_ms={_milliseconds(diag['last_match_gap_ns'])})"
                    )
                self.condition.wait(remaining)

    def get_motor_observation(self):
        return self._get_top(time.monotonic()+2.5)

    def get_observation(self):
        if self.wrist is None:
            return self.get_motor_observation()
        deadline = time.monotonic()+2.5
        after_ns = -1
        while time.monotonic() < deadline:
            top = self._get_top(deadline, after_ns)
            meta = top["_embodied2code"]
            after_ns = meta["exposure_ns"]["top"]
            try:
                wrist = self.wrist.pair(after_ns)
                with self.condition:
                    sample = self._match_sample(wrist.timestamp_ns)
                if max(abs(sample[i]-wrist.timestamp_ns) for i in (0, 1)) > self.sample_tolerance:
                    continue
            except TimeoutError:
                continue
            return {**top, "r_wrist": wrist.rgb, "_embodied2code": {
                **meta, "exposure_ns": {"top": after_ns, "r_wrist": wrist.timestamp_ns},
            }}
        raise TimeoutError("No top and right wrist pair matched to PiPER feedback")

    def send_action(self, action):
        self.contact_sample = None
        arm = self.bus.robot
        deadline = time.monotonic() + 2
        while not self.interrupted.is_set():
            status = arm.get_arm_status()
            code = getattr(getattr(status, "msg", None), "arm_status", None)
            if code is None or int(code):
                raise RuntimeError(f"{self.side} PiPER is not ready: {code}")
            if all(arm.get_joints_enable_status_list()):
                break
            if time.monotonic() >= deadline:
                raise TimeoutError(f"{self.side} PiPER motors did not enable")
            arm.enable(255)
            self.interrupted.wait(.05)
        if self.interrupted.is_set():
            raise RuntimeError("PiPER motion was stopped")
        self.bus.speed_percent = 5
        self.bus.write([action[f"joint_{i}.pos"] for i in range(1, 7)] + [action["gripper.pos"]])
        return action


def prepare_robot(robot, settings):
    return SinglePiper(robot, settings)


def read_video_frames(robot):
    return read_timed_video_frames(robot)[0]


def read_timed_video_frames(robot):
    obs = robot.get_observation()
    return {name: obs[name] for name in robot.cameras}, obs["_embodied2code"]["exposure_ns"]


def read_state_at(robot, exposure_ns):
    return robot.read_state_at(exposure_ns)


def stop(robot):
    robot.interrupted.set()
    robot.bus.robot.electronic_emergency_stop()


def grip_contact(robot, arm, target_width_m, measured):
    if arm != robot.side:
        return False
    sample = robot.bus.gripper.get_gripper_status()
    width = float(measured[arm][6])
    if sample is None or width < max(robot.grip_contact_min_width_m, target_width_m + .002):
        robot.contact_sample = None
        return False
    status = sample.msg
    valid = (status.mode == "width" and status.status_code & 0x3F == 0
             and abs(status.value - width) <= .002 and abs(status.force) >= .6
             and 0 <= time.time() - sample.timestamp < .1)
    if not valid:
        robot.contact_sample = None
        return False
    previous = robot.contact_sample
    if previous is None or abs(previous[0] - width) > .001:
        robot.contact_sample = width, sample.timestamp
        return False
    return sample.timestamp - previous[1] >= .15


@lru_cache(maxsize=2)
def _geometry(side="right"):
    configs = Path(__file__).parent / "data/configs"
    spec = resolve_asset(read(configs / "piper_collision.json")["collision"]["robot_spec"], configs)
    spec["bases"] = {side: np.eye(4)}
    model = RobotGeometry(spec)
    joints = {joint.attrib["name"]: joint for joint in model.joints}
    limits = [joints[name].find("limit") for name in spec["joint_names"]]
    bounds = tuple(np.array([float(limit.attrib[key]) for limit in limits]) for key in ("lower", "upper"))
    return model, spec["ee_link"], bounds


def plan_move(robot, arm, T_base_flange, measured):
    """Fit a short, continuous joint path to a Cartesian flange motion."""
    if arm not in ("left", "right") or (robot is not None and arm != robot.side):
        return []
    model, flange, bounds = _geometry(arm)
    lower, upper = bounds

    def fk(q):
        return model.frames(arm, q, 0.0)[flange]

    q = np.asarray(measured[arm][:6], dtype=float)
    if np.any(q < lower - .01) or np.any(q > upper + .01):
        return []
    initial = q.copy()
    start = fk(q)
    start_xyz, goal_xyz = start[:3, 3], T_base_flange[:3, 3]
    rotations = Rotation.from_matrix(np.stack((start[:3, :3], T_base_flange[:3, :3])))
    turn = (rotations[0].inv() * rotations[1]).magnitude()
    distance = np.linalg.norm(goal_xyz - start_xyz)
    steps = max(1, int(np.ceil(max(distance / .02, turn / .12))))
    fractions = np.linspace(0, 1, steps + 1)[1:]
    path = []
    for amount, orientation in zip(fractions, Slerp([0, 1], rotations)(fractions), strict=True):
        xyz = start_xyz + amount * (goal_xyz - start_xyz)

        def residual(candidate):
            pose = fk(candidate)
            angle = orientation.inv() * Rotation.from_matrix(pose[:3, :3])
            return np.r_[pose[:3, 3] - xyz, .15 * angle.as_rotvec()]

        solution = least_squares(residual, np.clip(q, lower, upper), bounds=bounds, max_nfev=85)
        if np.linalg.norm(solution.fun) > .0015 or np.max(abs(solution.x - q)) > .22:
            break
        q = solution.x
        path.append(q.tolist())
    if len(path) == steps:
        return path

    # A Cartesian interpolation can pass outside the reachable set near home.
    # The framework submits this joint-space alternative to its scene checker
    # before dispatch, just like the Cartesian path.
    def goal_error(candidate):
        pose = fk(candidate)
        angle = rotations[1].inv() * Rotation.from_matrix(pose[:3, :3])
        return np.r_[pose[:3, 3] - goal_xyz, .15 * angle.as_rotvec()]

    solutions = []
    for seed in (q, initial, [.8, 1.1, -1.5, 0, .8, 0], [.4, 1.6, -1.8, 0, 1, 0]):
        solution = least_squares(goal_error, np.clip(seed, lower, upper), bounds=bounds, max_nfev=150)
        if np.linalg.norm(solution.fun) <= .0015:
            solutions.append(solution.x)
    if not solutions:
        return []
    goal = min(solutions, key=lambda candidate: np.linalg.norm(candidate - initial))
    count = max(1, int(np.ceil(np.max(abs(goal - initial)) / .09)))
    return np.linspace(initial, goal, count + 1)[1:].tolist()
