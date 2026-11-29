"""Hardware lifecycle shared by replay and agent episodes."""

from dataclasses import dataclass
from pathlib import Path

from codeworld.world import World, atomic, read
from pyrualean.prompt import TaskCard

from .backend import Backend
from .lab import LabAdapter
from .replay import ReplayAdapter
from .scene import prepare as prepare_scene, resolve_asset  # noqa: F401

INITIAL_SUCCESS = None
TOOL_ANNOTATIONS = {"readOnlyHint": False, "destructiveHint": True, "openWorldHint": True}


class PhysicalTaskCard(TaskCard):
    step_budget_label = "action budget"


@dataclass(frozen=True)
class Cell:
    task: str
    instruction: str
    suite: str = "tabletop"
    seed: int = 0
    cuda_device: int | None = None
    max_episode_steps: int = 200


def _validate_lab_config(cfg):
    """Report missing geometry before a driver opens CAN or camera devices."""
    missing = []
    arms = cfg.get("arms")
    if arms is None:
        arms = {cfg.get("arm", "right"): cfg}
    for arm, spec in arms.items():
        fields = ("T_W_base", "T_flange_tcp", "max_gripper_width_m")
        if "arms" not in cfg:
            fields = fields[1:]  # Legacy single-arm base defines W.
        missing.extend(f"arms.{arm}.{key}" for key in fields if spec.get(key) is None)
    for camera, spec in cfg.get("cameras", {}).items():
        fields = ["K", "image_size"]
        if spec.get("mount") == "wrist":
            fields.append("T_flange_camera")
        elif "T_W_camera" in spec:
            fields.append("T_W_camera")
        else:
            fields.append("T_base_camera")
        missing.extend(f"cameras.{camera}.{key}" for key in fields if spec.get(key) is None)
    if missing:
        raise ValueError(
            "Fill the measured fields in the lab configuration: " + ", ".join(missing)
            + ". For a stationary read-only snapshot, use capture --static with "
              "a calibrated single-arm experiment configuration."
        )


def fixed_motion_guard(cfg, base):
    """Load the fixed-workcell collision data privately for the RGB baseline."""
    from codeworld.collision import SceneCollision

    world = World(base / cfg["prior_world"])
    world.verify_binding()
    if world.manifest["frame"] != cfg["frame"]:
        raise ValueError("Fixed workcell and robot coordinate frames differ")
    config = cfg["collision"]
    spec = resolve_asset(config["robot_spec"], base)
    spec.setdefault("bases", {arm: row["T_W_base"] for arm, row in cfg["arms"].items()})
    if set(spec["bases"]) != set(cfg["arms"]):
        raise ValueError("Collision model must match configured arms")
    table = cfg.get("table_id", "tabletop")
    if world.object(table).get("movable") is not False or table in config.get("exclude_object_ids", []):
        raise ValueError("Fixed collision guard must include the calibrated table")
    return SceneCollision(
        world, spec, fixed_only=True,
        exclude_object_ids=config.get("exclude_object_ids", ()),
        max_joint_increment=config.get("max_joint_increment_rad", .025),
        max_finger_increment_m=config.get("max_finger_increment_m", .002),
    )


def boot(cell, out_dir, *, config_path, record_video=False, policy="codeworld", **kwargs):
    path = Path(config_path).resolve()
    cfg = read(path)
    if cfg.get("camera_calibration_file"):
        # Exported per-camera entries use the same schema as inline calibration.
        for name, calibration in read(path.parent / cfg["camera_calibration_file"]).items():
            cfg["cameras"][name] = {**cfg["cameras"].get(name, {}), **calibration}
    guard = fixed_motion_guard(cfg, path.parent) if policy == "pyrualean" and cfg["backend"] == "lab" else None
    if cfg["backend"] == "replay":
        settings = dict(cfg["driver"])
        settings["records"] = [path.parent / p for p in settings["records"]]
        device = ReplayAdapter(settings)
    elif cfg["backend"] == "lab":
        _validate_lab_config(cfg)
        device = LabAdapter(cfg.get("driver", {}))
    else:
        raise ValueError("backend must be replay or lab")
    backend = None
    try:
        backend = Backend(device, cfg, out_dir)
        backend.instruction = cell.instruction
        backend.limit = cell.max_episode_steps
        backend.policy = policy
        if guard is not None:
            backend.set_motion_checker(guard.check)
            atomic(out_dir / "integration.json", {
                "mode": "raw_rgb", "policy": policy, "frame": backend.frame,
                "scene_collision_checker": True, "collision_scope": "fixed_workcell_only",
                "collision_excluded_objects": sorted(guard.excluded_objects),
                "single_placement": backend.single_placement,
            })
        if record_video:
            backend.start_video()
        backend.capture_into(out_dir / "initial")
    except BaseException:
        try:
            if backend is not None:
                backend.finish_video()
        finally:
            close = getattr(device, "close", None)
            if close:
                close()
        raise
    return backend, []


def make_backend(toolkit):
    return toolkit


def dump_card(toolkit, cell, out_dir):
    path, packet = toolkit.packets[0]
    facts = {
        "calibrated views": list(toolkit.cameras),
        "arms": list(toolkit.arms),
        "world frame": toolkit.frame,
        "maximum jaw opening (m)": toolkit.max_widths,
    }
    if toolkit.policy == "pyrualean":
        facts.update({
            "table Z in world coordinates (m)": toolkit.config.get("table_height_m"),
            "checked motion modes": toolkit.motion_modes(),
            "collision coverage": "robot and fixed workcell; judge movable items and payload from RGB",
        })
    return PhysicalTaskCard(
        suite=cell.suite,
        task=cell.task,
        seed=cell.seed,
        robot="physical",
        task_language=cell.instruction,
        object_names=[],
        max_env_steps=cell.max_episode_steps,
        facts=facts,
        images={v["view_id"]: str(path / v["rgb_uri"]) for v in packet["views"]},
    )
