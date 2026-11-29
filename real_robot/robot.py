"""Agent-facing API. Physical transport is owned by lab.py."""

import numpy as np
from codeworld.world import rigid
from pyrualean._robot import RobotBase
from pyrualean.robots import RobotAdapter


class PhysicalRobot(RobotBase):
    """Calibrated arms. Positions and orientations use the shared world frame."""

    NAME = "physical"
    FINISH_RECOVERY = True
    ABSENT_MEMBERS = frozenset({"world_map", "done"})
    RESULT_TYPES = ()
    SUMMARY_KEYS = ("status", "message", "reached", "blocked", "moved", "collision_check")
    STATEFUL_TOOLS = frozenset({"move_pose", "grip"})

    def __init__(self, backend, **kwargs):
        super().__init__(backend, **kwargs)
        self.CAMERAS = tuple(backend.cameras)
        self.ON_MOTION_IMAGES = tuple(name + ".png" for name in self.CAMERAS)
        self.IMAGE_ARTIFACTS = {(name, "high"): name + ".png" for name in self.CAMERAS}

    def _stateful(self, tool, kwargs, build):
        try:
            return super()._stateful(tool, kwargs, build)
        finally:
            if (self._backend.step >= self._backend.limit
                    or getattr(self._backend.adapter, "exhausted", False)):
                self._truncated = True

    def _image_name(self, camera, resolution):
        return self.IMAGE_ARTIFACTS[camera, resolution]

    def _state_from_envelope(self, envelope):
        return envelope

    def _summary_dict(self):
        return self.state()

    @property
    def task(self):
        return self._backend.instruction

    def camera_calibration(self, camera):
        """Get K, T_W_camera (camera to world), and [width, height] for the current RGB view."""
        views, _ = self._backend.snapshot()
        for view in views:
            if view["view_id"] == camera:
                height, width = view["image"].shape[:2]
                return {"K": np.asarray(view["K"]).tolist(), "T_W_camera": view["T_W_C"].tolist(),
                        "image_size": [width, height]}
        raise ValueError(f"No geometric calibration for {camera}")

    def move_to(self, xyz, rotation=None, *, arm=None, path="auto", placement=False):
        """Move the TCP in world meters. On checked placement tasks, use placement=True to descend before release."""
        arm = self._backend.select_arm(arm)
        if path not in ("auto", "line"):
            raise ValueError("path must be auto or line")
        target = np.array(self.state()[arm]["T_W_tcp"])
        position = np.asarray(xyz, float)
        if position.shape != (3,):
            raise ValueError("xyz must contain three coordinates")
        if placement and position[2] >= target[2, 3]:
            raise ValueError("Final placement must lower the TCP")
        target[:3, 3] = position
        if rotation is not None:
            matrix = np.asarray(rotation, float)
            if matrix.shape != (3, 3):
                raise ValueError("rotation must be a 3x3 matrix")
            target[:3, :3] = matrix
        args = {"arm": arm, "T_W_tcp": rigid(target).tolist(), "path": path}
        if placement:
            args["placement"] = True
        return self._stateful("move_pose", args, dict)

    def retreat(self, delta_xyz, *, arm=None):
        """Withdraw along a selected world-frame displacement using the site line planner."""
        arm = self._backend.select_arm(arm)
        delta = np.asarray(delta_xyz, float)
        if delta.shape != (3,) or not np.isfinite(delta).all():
            raise ValueError("retreat requires a finite three-vector in meters")
        start = np.asarray(self.state()[arm]["T_W_tcp"])
        return self.move_to(start[:3, 3] + delta, start[:3, :3], arm=arm, path="line")

    def home(self, *, arm=None):
        """Plan a checked return to this arm's measured episode-start joints, retaining grip."""
        arm = self._backend.select_arm(arm)
        return self._stateful("move_pose", {"arm": arm, "path": "home"}, dict)

    def set_gripper(self, width_m, *, arm=None, final=False):
        """Set jaw opening in meters. Use final=True to release the cover and lock actions in the cup task."""
        arm = self._backend.select_arm(arm)
        width = float(width_m)
        if not 0 <= width <= self._backend.max_widths[arm]:
            raise ValueError("Requested width outside the calibrated range")
        current = self.state()[arm]["gripper_width_m"]
        direction = 1 if width == 0 or width < current else -1
        if final and width <= current:
            raise ValueError("Final release must increase the jaw opening")
        return self._stateful(
            "grip",
            {
                "arm": arm,
                "gripper": direction,
                "opening": width / self._backend.max_widths[arm],
                **({"final_release": True} if final else {}),
            },
            dict,
        )


ADAPTER = RobotAdapter(
    name="physical",
    robot_cls=PhysicalRobot,
    host="real_robot.host",
    knowledge="physical",
    knowledge_package="real_robot",
    contract_terms=(("host_name", "robot host"), ("backend_name", "robot backend"),
                    ("final_judge", "an observer"), ("step_unit", "robot actions")),
    blurb="the configured physical PiPER arms with calibrated RGB views",
    guides_subdir="",
    show_examples="robo.show(camera_name)",
)
