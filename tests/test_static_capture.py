import json
from types import SimpleNamespace

import numpy as np
import pytest

from real_robot.static_capture import capture_static


def config():
    return {
        "backend": "lab", "frame": "right_piper_base",
        "driver": {"robot_type": "piper_follower", "cameras": {"top": {}},
                   "camera_map": {"top": "top"}},
        # Static capture deliberately needs no TCP or normalized gripper travel.
        "arms": {"right": {"T_W_base": np.eye(4).tolist()}},
        "cameras": {"top": {"mount": "fixed", "image_size": [8, 6],
                            "K": [[5, 0, 4], [0, 5, 3], [0, 0, 1]],
                            "T_W_camera": np.eye(4).tolist()}},
    }


class Receiver:
    def __init__(self, moving=False):
        self.phase = 0
        self.closed = False
        self.moving = moving
        self.cameras = {"top": SimpleNamespace(
            connect=self.open_camera, disconnect=self.close_camera, read=self.read
        )}
        self.bus = SimpleNamespace(robot=self, gripper=self, disconnect=self.close_bus)

    def connect(self):
        raise AssertionError("Follower connect would enable/home the physical arm")

    def disconnect(self):
        raise AssertionError("Follower disconnect would home/disable the physical arm")

    def open_camera(self):
        self.open = True

    def close_camera(self):
        self.open = False

    def read(self):
        self.phase = 1
        return np.full((6, 8, 3), [10, 20, 30], dtype=np.uint8)

    def message(self, value):
        return SimpleNamespace(msg=value, timestamp=100.0 + self.phase)

    def get_joint_angles(self):
        return self.message([0.01 if self.moving and self.phase else 0.0] * 6)

    def get_flange_pose(self):
        return self.message([0.1, 0.2, 0.3, 0, 0, 0])

    def get_gripper_status(self):
        return self.message(SimpleNamespace(value=0.03))

    def close_bus(self):
        self.closed = True


def test_static_snapshot_records_measured_state_without_exposure_claim(tmp_path):
    robot = Receiver()
    path = capture_static(config(), tmp_path, robot_factory=lambda _: robot)
    record = json.loads(path.read_text())
    assert record["metadata"]["synchronized"] is False
    assert record["metadata"]["robot_motion_sent"] is False
    assert record["views"][0]["timing"]["exposure_ns"] is None
    state = record["robot_state"]["right"]
    assert state["gripper_width_m"] == 0.03
    assert state["sdk_timestamps_s"]["joints"] == 101
    assert "T_base_tcp" not in state
    assert robot.closed and not robot.open


def test_static_snapshot_rejects_motion_and_closes_devices(tmp_path):
    robot = Receiver(moving=True)
    with pytest.raises(RuntimeError, match="moved"):
        capture_static(config(), tmp_path, robot_factory=lambda _: robot)
    assert robot.closed and not robot.open
    assert not list(tmp_path.rglob("capture.json"))


def test_static_snapshot_validates_calibration_before_opening_devices(tmp_path):
    cfg = config()
    cfg["cameras"]["top"]["K"] = None

    def forbidden_factory(_):
        raise AssertionError("Must validate before opening CAN")

    with pytest.raises(ValueError, match="pinhole"):
        capture_static(cfg, tmp_path, robot_factory=forbidden_factory)


def test_normal_capture_reports_all_missing_fields_before_driver_init(tmp_path, monkeypatch):
    from real_robot import host

    cfg = config()
    cfg["arms"]["left"] = {"T_W_base": None}
    path = tmp_path / "lab.json"
    path.write_text(json.dumps(cfg))

    def forbidden_driver(_):
        raise AssertionError("Driver must not open CAN with incomplete geometry")

    monkeypatch.setattr(host, "LabAdapter", forbidden_driver)
    with pytest.raises(ValueError) as error:
        host.boot(host.Cell("capture", "test"), tmp_path, config_path=path)
    assert "arms.left.T_W_base" in str(error.value)
    assert "arms.right.T_flange_tcp" in str(error.value)
    assert "capture --static" in str(error.value)
