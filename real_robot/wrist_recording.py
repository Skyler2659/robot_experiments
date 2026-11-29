"""Pair record-only wrist RGB with the calibrated top camera clock."""

import math
import time
from collections import deque
from dataclasses import dataclass
from threading import Condition, Event, Thread

import cv2
import numpy as np


RIGHT_WRIST_RECORDING = {
    "device": "/dev/r_wrist", "image_size": [640, 480], "fps": 30,
    "fourcc": "YUYV", "max_skew_ms": 75,
}


@dataclass(frozen=True)
class WristFrame:
    rgb: np.ndarray
    timestamp_ns: int
    timestamp_source: str = "v4l2_buffer_host_monotonic"

    def metadata(self, top_ns, view_id="r_wrist"):
        return {"rgb_uri": f"{view_id}.png", "timestamp_ns": self.timestamp_ns,
                "timestamp_source": self.timestamp_source,
                "top_exposure_ns": top_ns, "skew_ns": self.timestamp_ns-top_ns}


class WristRecording:
    def __init__(self, config):
        self.serial = config.get("serial_number")
        self.device = self.serial or config["device"]
        self.width, self.height = config["image_size"]
        self.fps = float(config["fps"])
        self.fourcc = config.get("fourcc") if self.serial else config["fourcc"]
        self.k = config.get("K")
        skew_ms = float(config["max_skew_ms"])
        if (not 0 < self.width or not 0 < self.height or not 0 < self.fps <= 120
                or (not self.serial and len(self.fourcc) != 4) or not 0 < skew_ms <= 250):
            raise ValueError("Invalid wrist recording profile")
        self.skew_ns = round(skew_ms*1e6)
        self.frames = deque(maxlen=max(12, math.ceil(self.fps*2)))
        self.changed = Condition()
        self.stop = Event()
        self.error = None
        self.worker = Thread(target=self._read, name="wrist-video", daemon=True)

    def start(self):
        self.worker.start()
        with self.changed:
            if not self.changed.wait_for(lambda: self.frames or self.error, timeout=4):
                raise TimeoutError(f"No RGB frames from wrist camera {self.device}")
            self._check()

    def _check(self):
        if self.error is not None:
            raise RuntimeError(f"Wrist capture failed ({self.device}): {self.error}") from self.error

    def _read(self):
        try:
            if self.serial:
                self._read_realsense()
            else:
                self._read_v4l2()
        except Exception as exc:
            with self.changed:
                self.error = exc
                self.changed.notify_all()

    def _publish(self, frame):
        with self.changed:
            self.frames.append(frame)
            self.changed.notify_all()

    def _read_realsense(self):
        import pyrealsense2 as rs

        pipe = rs.pipeline()
        config = rs.config()
        config.enable_device(self.serial)
        config.enable_stream(rs.stream.color, self.width, self.height, rs.format.rgb8, int(self.fps))
        profile = pipe.start(config)
        try:
            stream = profile.get_stream(rs.stream.color).as_video_stream_profile()
            intr = stream.get_intrinsics()
            k = [[intr.fx, 0, intr.ppx], [0, intr.fy, intr.ppy], [0, 0, 1]]
            if self.k is not None and not np.allclose(k, self.k):
                raise ValueError("Wrist color intrinsics differ from the configured profile")
            color = profile.get_device().first_color_sensor()
            color.set_option(rs.option.global_time_enabled, 1)
            previous = 0
            while not self.stop.is_set():
                frame = pipe.wait_for_frames(1000).get_color_frame()
                if not frame or frame.get_frame_timestamp_domain() != rs.timestamp_domain.global_time:
                    continue
                now = time.monotonic_ns()
                timestamp = round(frame.get_timestamp() * 1e6) + now - time.time_ns()
                if previous < timestamp <= now and now - timestamp < 750_000_000:
                    previous = timestamp
                    self._publish(WristFrame(np.array(frame.get_data(), copy=True), timestamp,
                                             "realsense_global_time_host_monotonic"))
        finally:
            pipe.stop()

    def _read_v4l2(self):
        camera = cv2.VideoCapture()
        try:
            if not camera.open(self.device, cv2.CAP_V4L2):
                raise RuntimeError("could not open V4L2 device")
            camera.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*self.fourcc))
            camera.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
            camera.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
            camera.set(cv2.CAP_PROP_FPS, self.fps)
            camera.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            previous = 0
            while not self.stop.is_set():
                ok, bgr = camera.read()
                if self.stop.is_set():
                    break
                if not ok or bgr.shape != (self.height, self.width, 3):
                    raise RuntimeError("right wrist frame differs from configured RGB profile")
                msec = camera.get(cv2.CAP_PROP_POS_MSEC)
                now = time.monotonic_ns()
                if not math.isfinite(msec) or not previous < msec*1e6 <= now or now-msec*1e6 > 750_000_000:
                    raise RuntimeError("right wrist frame has no fresh V4L2 monotonic timestamp")
                previous = round(msec*1e6)
                self._publish(WristFrame(cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB), previous))
        finally:
            camera.release()

    def pair(self, top_ns):
        with self.changed:
            self.changed.wait_for(
                lambda: self.error is not None or (self.frames and self.frames[-1].timestamp_ns >= top_ns),
                timeout=.22,
            )
            self._check()
            if not self.frames:
                raise TimeoutError("No wrist frames for the top observation")
            nearest = min(self.frames, key=lambda frame: abs(frame.timestamp_ns-top_ns))
            if abs(nearest.timestamp_ns-top_ns) > self.skew_ns:
                raise TimeoutError("Top and wrist frames exceed the configured timestamp skew")
            return nearest

    def close(self):
        self.stop.set()
        if self.worker.ident is not None:
            self.worker.join(timeout=2)
