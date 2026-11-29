"""Prepare calibrated RGB CodeWorld without the simulator's robot, table or fixtures."""

import json
from pathlib import Path
from tempfile import TemporaryDirectory

from codeworld.alignment import align_table_height, table_object
from codeworld.fixtures import add_fixed_obstacles
from codeworld.pyrualean import AgentWorld, COLLISION_PROMPT
from codeworld.reconstruction import reconstruct
from codeworld.robot_assets import export_robot
from codeworld.storage import import_world
from codeworld.world import atomic, read


class PhysicalWorld(AgentWorld):
    def _filter_action_feedback(self, tool, payload):
        if tool == "grip" and payload.get("holding") is None:
            # No binary payload sensor on PiPER. Contact alone cannot identify the object.
            return {**payload, "holding": None,
                    "holding_evidence": "Review actual jaw width and observed payload motion"}
        return super()._filter_action_feedback(tool, payload)

    def _tool_feedback(self):
        context, images = super()._tool_feedback()
        backend = self._robo._backend
        if backend.last_action is not None:
            state = {} if backend.stopped else backend.snapshot()[1]
            arm_state = state.get(backend.last_action["arm"], {})
            action = {
                **backend.last_action,
                "measured_T_W_tcp": arm_state.get("T_W_tcp"),
                "measured_gripper_width_m": arm_state.get("gripper_width_m"),
                "measurement_step": state.get("step"),
                "pending_update": self._loop.pending is not None,
            }
            context = {"physical_action": action, **context}
        return context, images

    def _before_finish(self):
        if not self._robo._backend.stopped:
            super()._before_finish()


def resolve_asset(spec, base, bases=None):
    resolved = {
        **spec,
        "urdf": str((base / spec["urdf"]).resolve()),
        "packages": {k: str((base / v).resolve()) for k, v in spec.get("packages", {}).items()},
    }
    if bases is not None and "instances" in spec:
        instances = []
        for row in spec["instances"]:
            if "arm" in row:
                row = {**row, "T_W_base": bases[row["arm"]].tolist()}
            instances.append(row)
        resolved["instances"] = instances
    return resolved


def validate_pose_objects(world, object_ids):
    movable = {oid for oid in world.objects()
               if world.object_role(oid) == "rigid_object" and world.object(oid).get("movable") is True}
    if missing := set(object_ids) - movable:
        raise ValueError(f"Scene is missing separate movable models: {', '.join(sorted(missing))}")


def publish_scene_cache(world, destination, frame):
    """Publish a reusable initial scene only after its geometry is verified."""
    destination.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=destination.parent, prefix=f".{destination.name}-") as temporary:
        staged = Path(temporary) / "scene"
        import_world(world.root, staged, frame=frame)
        if destination.exists():
            raise FileExistsError(destination)
        staged.rename(destination)


def prepare(config_path, *, robo, robot, out_dir, scratch, cancelled=None):
    base = Path(config_path).resolve().parent
    cfg = read(config_path)
    backend = robo._backend
    initial = backend.capture_into(out_dir / "input")
    if "prior_world" in cfg:
        world = import_world(base / cfg["prior_world"], out_dir / "world", frame=backend.frame)
        mode = "imported_prior"
    else:
        asset = resolve_asset(cfg["robot_asset"], base, backend.bases)
        robot_glb = export_robot(asset, initial["robot_state"], out_dir / "known_robot.glb")
        recon = dict(cfg["reconstruction"])
        for key in ("runtime", "codex_home", "codex_config"):
            if recon.get(key):
                recon[key] = str((base / Path(recon[key]).expanduser()).resolve())
        recon.setdefault("view_ids", list(backend.cameras))
        world = reconstruct(
            out_dir / "input",
            initial["capture"],
            robot_glb,
            out_dir / "reconstruction",
            recon,
            cancelled=cancelled,
        )
        mode = "fresh_calibrated_rgb"
    table_id = cfg.get("table_id")
    if cfg.get("table_height_m") is not None:
        table_id = table_object(world, table_id)
        align_table_height(
            world,
            table_object_id=table_id,
            target_z_m=cfg["table_height_m"],
            source="lab_measurement",
        )
    add_fixed_obstacles(world, cfg.get("fixed_obstacles", []))
    pose_objects = cfg.get("pose_refresh_object_ids")
    if pose_objects:
        validate_pose_objects(world, pose_objects)
    api = PhysicalWorld(world, robo, scratch,
                     capture_observation=lambda root: backend.capture_into(root, refresh=True))
    api._perception_mode = "codeworld"
    if cfg.get("collision"):
        spec = resolve_asset(cfg["collision"]["robot_spec"], base)
        spec.setdefault("bases", {name: matrix.tolist() for name, matrix in backend.bases.items()})
        if set(spec["bases"]) != set(backend.arms):
            raise ValueError("Collision model must match configured arms")
        excluded = cfg["collision"].get("exclude_object_ids", []) if cfg["backend"] == "lab" else []
        if not isinstance(excluded, list) or any(
            not isinstance(oid, str) or not oid.strip() for oid in excluded
        ):
            raise ValueError("collision.exclude_object_ids must be a list of object IDs")
        if table_id in excluded:
            raise ValueError("The calibrated table must participate in collision checking")
        api._enable_collision({**cfg["collision"], "robot_spec": spec}, exclude_object_ids=excluded)
    state = world.state()
    state["control_policy"] = {"observation_consistency": True, "version": "observation-control-v1"}
    refresh = []
    if mode == "imported_prior" and cfg.get("refresh_prior_movable_poses"):
        from codeworld.tracking import request_refresh

        refresh = (sorted(pose_objects) if pose_objects else
                   sorted(oid for oid in world.objects() if world.object_role(oid) == "rigid_object"
                          and world.object(oid).get("movable") is True))
        for oid in refresh:
            request_refresh(state, oid, "Imported movable object; estimate its current pose from this episode's RGB.")
        state["control_policy"]["refresh_imported_movable"] = refresh
    atomic(world.state_path, state)
    if mode == "fresh_calibrated_rgb" and cfg.get("publish_prior_world"):
        publish_scene_cache(world, base / cfg["publish_prior_world"], backend.frame)
    cap = backend.capture_into(world.root)
    record = {
        "mode": mode,
        "frame": backend.frame,
        "world": str(world.root),
        "initial_capture": cap["capture"],
        "backend": cfg["backend"],
        "scene_collision_checker": bool(api._collision),
        "collision_excluded_objects": sorted(api._collision.excluded_objects) if api._collision else [],
    }
    if refresh:
        record["initial_pose_refresh_objects"] = refresh
    if cache := cfg.get("publish_prior_world") or (cfg.get("prior_world") if pose_objects else None):
        record["scene_cache"] = str((base / cache).resolve())
    atomic(out_dir / "integration.json", record)
    prompt = (Path(__file__).parent / "knowledge/world.md").read_text()
    if api._collision:
        prompt += COLLISION_PROMPT.replace("native move_to, set_gripper and home paths", "configured physical controller paths")
    prompt += "\nAvailable checked motion modes: " + ", ".join(backend.motion_modes())
    prompt += "\nCalibrated RGB views: " + ", ".join(backend.cameras)
    prompt += "\nInitial CodeWorld:\n" + json.dumps(api.read_context(), ensure_ascii=False)
    if refresh:
        prompt += (
            "\nThe initial movable object transforms are prior estimates. Before the first robot action, "
            "read the current calibrated top RGB and estimate the poses of: " + ", ".join(refresh) + ". "
            "Use obs = world.observe(), then world.integrate_rgb(obs['capture'], poses=proposals, "
            "expected_revision=world.snapshot().revision, note=your_visual_evidence). "
            "Compose pose proposals from this episode's image and the imported geometry. "
            "Call world.read_context() after integrating the estimates and before moving. "
            "Use the existing geometry as the scene model."
        )
        if pose_objects:
            prompt += ("\nFor initial alignment, update only those named objects' poses using this episode's images. "
                       "Keep the imported meshes and fixed workcell poses unchanged.")
    return {"world": api}, prompt, record
