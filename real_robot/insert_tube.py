"""Run a placement task on one calibrated PiPER."""

import argparse
from contextlib import contextmanager
from datetime import datetime
import fcntl
from importlib import import_module
import json
from math import isfinite
from os import statvfs
from pathlib import Path
import shlex
import signal
import subprocess
import sys
from tempfile import NamedTemporaryFile
import time
from uuid import uuid4


ZERO = [0.0] * 6
ZERO_TOLERANCE_RAD = 0.010
BOWL_WORLD_CACHE = Path(__file__).resolve().parents[1] / "runtime/right-bowl-stack-prior"
FRUIT_WORLD_CACHE = BOWL_WORLD_CACHE.with_name("right-fruit-in-bowl-prior")
FRUIT_OBJECT_IDS = ("bowl", *(f"fruit_{index}" for index in range(1, 7)))
CUP_HANG_WORLD_CACHE = BOWL_WORLD_CACHE.with_name("right-cup-hang-prior")
CUP_HANG_OBJECT_IDS = ("white_cup", "red_rack")
GREEN_BOX_WORLD_CACHE = BOWL_WORLD_CACHE.with_name("right-pack-green-box-prior")
PLUG_WORLD_CACHE = BOWL_WORLD_CACHE.with_name("right-plug-insertion-prior")
PLUG_OBJECTS = {
    "plug": "the loose plug, with the visible mating end and graspable body modeled separately from the socket",
    "socket": "the matching socket or receptacle, with its visible opening and mating orientation",
}
GREEN_BOX_OBJECTS = {
    "green_box": "the open green box, with its inner floor, walls, and rim",
    **{
        f"item_{index}": f"item {index} to be packed, ordered by center from left to right in the top image"
        for index in range(1, 5)
    },
}
YELLOW_BLOCK_WORLD_CACHE = BOWL_WORLD_CACHE.with_name("right-tube-on-yellow-block-prior")
CUP_TOWER_WORLD_CACHE = BOWL_WORLD_CACHE.with_name("right-cup-over-tower-prior")
RGB_TOWER_WORLD_CACHE = BOWL_WORLD_CACHE.with_name("right-rgb-tower-prior")
RGB_TOWER_OBJECTS = ("red_block_right", "yellow_square_block", "blue_block_front")
BOWL_OBJECTS = {
    "bowl": "the bowl to be placed, modeled separately with its visibly open cavity",
    "inverted_cup": "the cup that is standing upside down on the tabletop",
}
BOWL_CONTACT_MIN_WIDTH_M = .003
CUP_RIM_CONTACT_MIN_WIDTH_M = .002
TUBE_PLACEMENT_TARGETS = {
    "tube-on-bowl": (
        "inverted_blue_bowl", "the blue bowl resting upside down on the table, with its base facing up",
    ),
    "tube-on-yellow-block": (
        "yellow_square_block", "the yellow square block among the scattered blocks, with its flat top face",
    ),
}


def load_config(path):
    from .host import _validate_lab_config

    cfg = json.loads(path.read_text())
    if cfg.get("observation_only"):
        raise ValueError("当前相机标定配置仅用于观测验证，请使用 real_robot capture")
    driver = cfg.get("driver", {})
    arms = tuple(cfg.get("arms", {}))
    if (cfg.get("backend") != "lab" or arms not in (("left",), ("right",))
            or driver.get("robot_type") != "piper_follower"
            or driver.get("robot_options", {}).get("can_name") != f"{arms[0]}_follower"
            or driver.get("site_module") != "real_robot.piper_realsense_site"):
        raise ValueError("需要标定完成的单臂 PiPER 真机配置")
    if not cfg.get("collision", {}).get("robot_spec"):
        raise ValueError("现场配置须启用 CodeWorld 碰撞模型")
    for dependency in ("fcl", "rtree"):
        try:
            import_module(dependency)
        except (ImportError, OSError) as exc:
            raise ValueError(
                f"碰撞检查依赖 {dependency} 无法加载。请在当前环境安装项目的 collision 额外依赖。"
            ) from exc
    _validate_lab_config(cfg)
    return cfg


@contextmanager
def episode_config(path, cfg, reuse_world):
    active = cfg if reuse_world else {key: value for key, value in cfg.items() if key != "prior_world"}
    if active == json.loads(path.read_text()):
        yield path
        return
    # Keep relative runtime, URDF, and mesh paths relative to the source config.
    with NamedTemporaryFile(mode="w", dir=path.parent, prefix=".insert-", suffix=".json") as f:
        json.dump(active, f)
        f.flush()
        yield Path(f.name)


def home_right(driver, *, near_home_only=False, robot=None):
    return home_arm(driver, "right", near_home_only=near_home_only, robot=robot)


def home_arm(driver, arm_name, *, near_home_only=False, robot=None):
    """Command joint zero at 5% speed while leaving the gripper as it is."""
    from .lab import make_lab_robot

    owns_robot = robot is None
    if owns_robot:
        robot = make_lab_robot({**driver, "cameras": {}})
    arm = robot.bus.robot
    label = {"left": "左臂", "right": "右臂"}[arm_name]
    started = time.monotonic()
    deadline = started + 35
    last_stamp = None
    last_feedback = started
    stable_since = None
    moving = False
    try:
        while (now := time.monotonic()) < deadline:
            status = getattr(arm.get_arm_status(), "msg", None)
            code = getattr(status, "arm_status", None)
            if code is None and last_stamp is None and now - started < 3:
                time.sleep(.04)
                continue
            if code is None or int(code) != 0:
                raise RuntimeError(f"{label}控制器未就绪，状态码 {code}")
            sample = arm.get_joint_angles()
            if sample is None or not isfinite(sample.timestamp) or sample.timestamp <= 0:
                if last_stamp is None and now - started < 3:
                    time.sleep(.04)
                    continue
                raise RuntimeError(f"缺少{label}关节反馈")
            if last_stamp is not None and sample.timestamp <= last_stamp:
                if now - last_feedback > .3:
                    raise RuntimeError(f"{label}关节反馈超过 300 ms 未更新")
                time.sleep(.04)
                continue
            last_stamp, last_feedback = sample.timestamp, now
            joints = [float(value) for value in sample.msg]
            if len(joints) != 6 or not all(map(isfinite, joints)):
                raise RuntimeError(f"{label}关节反馈无效")
            if near_home_only and not moving and (
                max(abs(joints[i]) for i in (0, 1, 2, 4)) > .025
                or abs(joints[3] + joints[5]) > .04
            ):
                raise RuntimeError(f"{label}尚未撤回起始位姿，请检查现场后再回零")
            if not all(arm.get_joints_enable_status_list()):
                stable_since = None
                if moving or near_home_only:
                    raise RuntimeError(f"{label}电机未使能")
                arm.enable(255)
            elif max(map(abs, joints)) <= ZERO_TOLERANCE_RAD:
                if stable_since is None:
                    stable_since = now
                if now - stable_since >= .5:
                    return joints
            else:
                stable_since = None
                if not moving:
                    arm.set_speed_percent(5)
                moving = True
                arm.move_j(ZERO)
            time.sleep(.04)
        raise TimeoutError(f"{label}回零超时")
    except BaseException:
        if moving:
            arm.electronic_emergency_stop()
        raise
    finally:
        if owns_robot:
            robot.bus.disconnect()


def run_episode(command):
    # Forward Ctrl-C to the runner and let its hardware shutdown hooks finish.
    with subprocess.Popen(command, start_new_session=True) as process:
        try:
            return process.wait()
        except KeyboardInterrupt:
            process.send_signal(signal.SIGINT)
            process.wait()
            raise


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, required=True, help="单臂真机 JSON 配置")
    parser.add_argument("--task", choices=("insert", "stack-bowl", "fruit-in-bowl", "pack-green-box",
                                          "insert-plug", "hang-cup", "cup-over-tower", "rgb-tower",
                                          *TUBE_PLACEMENT_TARGETS),
                        default="insert")
    parser.add_argument("--output", type=Path, help="新实验目录")
    parser.add_argument("--instruction", help="覆盖 Codex 策略的任务指令")
    parser.add_argument("--model", help="Codex 动作策略模型")
    parser.add_argument("--reasoning", help="Codex 动作策略推理强度")
    parser.add_argument("--policy", choices=("codeworld", "pyrualean"), default="codeworld")
    parser.add_argument("--reuse-world", action="store_true", help="复用 prior_world，固定工位配置默认启用")
    parser.add_argument("--hole", type=int, choices=range(1, 7), default=2, help="默认任务从左数的目标孔位")
    parser.add_argument("--scripted", action="store_true", help="复用场景并使用工位专用任务脚本")
    parser.add_argument("--manual-review", action="store_true", help="工位专用脚本启用逐步人工确认")
    parser.add_argument("--dry-run", action="store_true", help="检查配置并显示命令")
    args = parser.parse_args(argv)
    if args.task == "insert" or args.dry_run:
        return launch(args, parser)
    # Serialize the first reconstruction and prevent the two launchers sharing the arm.
    try:
        with BOWL_WORLD_CACHE.with_suffix(".lock").open("a") as lock:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            return launch(args, parser)
    except BlockingIOError:
        parser.error("已有叠放实验在运行")
    except OSError as exc:
        parser.error(str(exc))


def launch(args, parser):
    from .wrist_recording import RIGHT_WRIST_RECORDING

    path = args.config.resolve()
    bowl = args.task == "stack-bowl"
    fruit = args.task == "fruit-in-bowl"
    green_box = args.task == "pack-green-box"
    plug = args.task == "insert-plug"
    cup_hang = args.task == "hang-cup"
    separate_scene = fruit or green_box or plug or cup_hang
    cup_tower = args.task == "cup-over-tower"
    tower = cup_tower or args.task == "rgb-tower"
    tube_placement = args.task in TUBE_PLACEMENT_TARGETS
    try:
        baseline = args.policy == "pyrualean"
        if bowl and (args.scripted or args.reuse_world):
            raise ValueError("叠碗任务自动选择首次重建或场景复用")
        if (tube_placement or tower or separate_scene) and (args.scripted or args.reuse_world):
            raise ValueError("该任务自动选择场景并使用本轮观测")
        if baseline and (args.scripted or args.reuse_world):
            raise ValueError("Pyrualean 基线策略不接受 --scripted 或 --reuse-world")
        if args.manual_review and not args.scripted:
            raise ValueError("--manual-review 仅用于 --scripted")
        if args.instruction and args.scripted:
            raise ValueError("--scripted 使用 --hole 指定目标")
        if args.scripted and (args.model or args.reasoning):
            raise ValueError("--model 和 --reasoning 适用于 Codex 动作策略")
        cfg = load_config(path)
        side = next(iter(cfg["arms"]))
        label = {"left": "左臂", "right": "右臂"}[side]
        prefix = f"{side}-{args.policy}" if bowl or separate_scene or tower or tube_placement or baseline else side
        run_group = {"stack-bowl": "bowl-stack", "insert": "tube-insert"}.get(args.task, args.task)
        output = (args.output or Path("runs") / run_group /
                  f"{prefix}-{datetime.now():%Y%m%d-%H%M%S}-{uuid4().hex[:6]}").resolve()
        if output.exists():
            raise ValueError(f"输出目录已存在：{output}")
        reuse_world = not baseline and (args.reuse_world or cfg.get("reuse_world_by_default", False))
        if args.task == "insert" and not args.scripted:
            cfg.update(single_placement=False, single_grasp_attempt=False,
                       require_placement_descent=False, lock_after_final_release=False)
        if separate_scene:
            reuse_world = False
            cfg.update(single_placement=False, single_grasp_attempt=False,
                       require_placement_descent=False, lock_after_final_release=False)
            if cup_hang:
                cfg["driver"]["site_grip_contact_min_width_m"] = CUP_RIM_CONTACT_MIN_WIDTH_M
            if not baseline:
                from codeworld.world import World
                from .scene import validate_pose_objects

                if fruit:
                    cache, object_ids = FRUIT_WORLD_CACHE, FRUIT_OBJECT_IDS
                elif cup_hang:
                    cache, object_ids = CUP_HANG_WORLD_CACHE, CUP_HANG_OBJECT_IDS
                else:
                    cache, visible_objects = (PLUG_WORLD_CACHE, PLUG_OBJECTS) if plug else (
                        GREEN_BOX_WORLD_CACHE, GREEN_BOX_OBJECTS
                    )
                    object_ids = tuple(visible_objects)
                cfg.pop("publish_prior_world", None)
                cfg["pose_refresh_object_ids"] = list(object_ids)
                if fruit or cup_hang or cache.exists():
                    candidate = World(cache)
                    candidate.verify_binding()
                    if candidate.manifest["frame"] != cfg["frame"]:
                        raise ValueError("缓存场景的坐标系与当前配置不同")
                    validate_pose_objects(candidate, object_ids)
                    cfg["prior_world"] = str(cache)
                    reuse_world = True
                else:
                    cfg["publish_prior_world"] = str(cache)
                    cfg["reconstruction"] = {
                        **cfg.get("reconstruction", {}),
                        "visible_objects": visible_objects,
                    }
        if tower:
            cfg["lock_after_final_release"] = cup_tower
            if not baseline:
                from codeworld.world import World
                from .scene import validate_pose_objects

                cache = CUP_TOWER_WORLD_CACHE if cup_tower else RGB_TOWER_WORLD_CACHE
                candidate = World(cache)
                candidate.verify_binding()
                if candidate.manifest["frame"] != cfg["frame"]:
                    raise ValueError("叠塔场景的坐标系与当前配置不同")
                required = (*RGB_TOWER_OBJECTS, "tower_cup") if cup_tower else RGB_TOWER_OBJECTS
                validate_pose_objects(candidate, required)
                if not cup_tower:
                    unexpected = {oid for oid in candidate.objects()
                                  if candidate.object(oid).get("movable") is not False} - set(required)
                    if unexpected:
                        raise ValueError(f"叠塔缓存含有本轮清单之外的物体：{', '.join(sorted(unexpected))}")
                    cfg["pose_refresh_object_ids"] = list(required)
                cfg["prior_world"] = str(cache)
                reuse_world = True
        if tube_placement:
            cfg["single_placement"] = True
            cfg["single_grasp_attempt"] = True
            if args.task == "tube-on-yellow-block":
                cfg["require_placement_descent"] = True
            reuse_world = False
            if not baseline:
                target_id, target_description = TUBE_PLACEMENT_TARGETS[args.task]
                cfg["reconstruction"] = {
                    **cfg.get("reconstruction", {}),
                    "visible_objects": {
                        "test_tube": "the loose test tube, modeled separately with its open mouth and closed end",
                        target_id: target_description,
                    },
                }
                if args.task == "tube-on-yellow-block":
                    cfg["reconstruction"]["view_ids"] = ["top"]
                    if side == "right" and YELLOW_BLOCK_WORLD_CACHE.is_dir():
                        from codeworld.world import World
                        from .scene import validate_pose_objects

                        candidate = World(YELLOW_BLOCK_WORLD_CACHE)
                        candidate.verify_binding()
                        if candidate.manifest["frame"] != cfg["frame"]:
                            raise ValueError("黄色方块场景的坐标系与当前配置不同")
                        validate_pose_objects(candidate, ("test_tube", target_id))
                        cfg["prior_world"] = str(YELLOW_BLOCK_WORLD_CACHE)
                        reuse_world = True
        if bowl:
            cfg["single_placement"] = True
            cfg["driver"]["site_grip_contact_min_width_m"] = BOWL_CONTACT_MIN_WIDTH_M
            if not baseline:
                from codeworld.world import World
                from .scene import validate_pose_objects

                cache = BOWL_WORLD_CACHE
                reuse_world = cache.exists()
                cfg["pose_refresh_object_ids"] = list(BOWL_OBJECTS)
                if reuse_world:
                    candidate = World(cache)
                    candidate.verify_binding()
                    if candidate.manifest["frame"] != cfg["frame"]:
                        raise ValueError("叠碗场景的坐标系与当前配置不同")
                    validate_pose_objects(candidate, BOWL_OBJECTS)
                    cfg["prior_world"] = str(cache)
                else:
                    cfg.pop("prior_world", None)
                    cfg["publish_prior_world"] = str(cache)
                    cfg["reconstruction"] = {**cfg.get("reconstruction", {}), "visible_objects": BOWL_OBJECTS}
        if args.scripted and side != "right":
            raise ValueError("--scripted 仅支持右臂工位配置")
        if args.scripted and not reuse_world:
            raise ValueError("--scripted 需要启用场景复用")
        cfg.setdefault("recording_wrist",
                       RIGHT_WRIST_RECORDING if side == "right" and not cfg["driver"].get("site_wrist") else None)
        if baseline:
            from .host import fixed_motion_guard

            if not cfg.get("prior_world"):
                raise ValueError("Pyrualean 真机运行需要固定工位碰撞几何")
            fixed_motion_guard(cfg, path.parent)
        elif reuse_world:
            if not cfg.get("prior_world") or not (path.parent / cfg["prior_world"]).is_dir():
                raise ValueError("场景复用需要配置中有可读取的 prior_world 目录")
            cfg["refresh_prior_movable_poses"] = not args.scripted
        elif not cfg.get("reconstruction", {}).get("runtime"):
            raise ValueError("新建场景需要配置 reconstruction.runtime")
    except (OSError, ValueError) as exc:
        parser.error(str(exc))

    if bowl or separate_scene or tube_placement or tower:
        task_file = Path(__file__).parent / "data/configs/tasks.json"
        target = json.loads(task_file.read_text())[args.task]
        if args.instruction:
            target = f"{target} 补充指令：{args.instruction}" if tube_placement or separate_scene else args.instruction
        if cup_hang:
            target += (
                " 抓取时用当轮顶视核对杯沿抓点，先在杯沿上方对准，再从上方沿已检查的路径下探。"
                " 下探前和闭爪前分别调用 display(robo.artifact('r_wrist.png'))，结合顶视检查两侧夹指实际"
                " 位于杯沿内外两侧。若画面不足以确认，先在安全高度调整观察位姿。"
                " 若夹指未对准或杯子发生位移，先撤回到安全高度，更新杯子位姿并重新对准后再闭爪。"
                " 闭爪后检查是否确认接触，并用短距离试提确认杯子确实随夹爪抬起，再开始搬运。"
            )
        instruction = f"{target} 仅使用{label}。按观测结果报告成功或失败。"
    else:
        target = f"把桌上的试管放进试管架从左数第{args.hole}个孔，管口朝上。用当轮标定顶视定位试管和目标孔。"
        if side == "right":
            target += (
                "抓起后、接近目标孔且下探前、松爪撤离后，分别执行 display(robo.artifact('r_wrist.png'))，"
                "结合腕部实拍和顶视判断是否夹牢、对孔、放好。"
            )
        instruction = (
            f"{args.instruction or target} 仅使用{label}。如未放好，可在安全条件下重新抓取和放置。"
            "确认放置结果，撤离管架并返回初始位姿，按观测结果报告成功或失败。"
        )

    def command(config):
        cmd = [sys.executable, "-m", "real_robot", "run", "--task", args.task,
               "--config", str(config), "--instruction", instruction, "--output", str(output)]
        if baseline:
            cmd += ["--policy", args.policy]
        if args.model:
            cmd += ["--model", args.model]
        if args.reasoning:
            cmd += ["--reasoning", args.reasoning]
        if cfg.get("manual_motion_review"):
            cmd += ["--manual-approval-dir", str(output / "approvals")]
        return cmd

    if args.dry_run:
        profile = cfg["recording_wrist"]
        if profile:
            print(f"腕部录像设备：{profile.get('serial_number') or profile['device']}")
        if bowl:
            print(f"叠碗夹持接触最小开度：{BOWL_CONTACT_MIN_WIDTH_M * 1000:g} mm")
        if cup_hang:
            print(f"杯沿夹持接触最小开度：{CUP_RIM_CONTACT_MIN_WIDTH_M * 1000:g} mm")
        if cup_tower:
            print("扣杯规则：最终松爪后锁定全部机械臂及夹爪动作，只读观察。")
        if tube_placement:
            print("尝试规则：首次闭爪计为唯一抓取，随后最多一次开爪。")
            if cfg.get("require_placement_descent"):
                print("放置规则：松爪前可调整路径；首次放置松爪后锁定再次放置。")
        if baseline:
            print("场景模式：直接读取相机 RGB，固定工位几何仅用于底层碰撞检查")
            if cfg.get("single_placement") and not tube_placement:
                print("放置规则：检测到夹持接触后，首次有效开爪锁定后续闭爪")
        elif reuse_world:
            print(f"场景模式：复用 {path.parent / cfg['prior_world']}")
            if bowl:
                print("每轮更新对象位姿：碗、倒扣杯")
            if fruit:
                print("每轮更新对象位姿：碗和六个水果")
            if green_box:
                print("每轮更新对象位姿：绿色盒子和四个物品")
            if plug:
                print("每轮更新对象位姿：插头和插座")
            if cup_hang:
                print("每轮更新对象位姿：白杯和红架")
        elif bowl:
            print(f"场景模式：首次真实重建，保存到 {BOWL_WORLD_CACHE}")
        elif green_box:
            print(f"场景模式：首次真实重建，保存到 {GREEN_BOX_WORLD_CACHE}")
        elif plug:
            print(f"场景模式：首次真实重建，保存到 {PLUG_WORLD_CACHE}")
        else:
            print("场景模式：重新重建")
        if args.scripted:
            print(f"工位任务脚本，目标孔位：{args.hole}  实验目录：{output}")
            print("观察确认：" + ("人工" if args.manual_review else "自动"))
        else:
            print(f"动作策略：{args.policy}，模型运行器：Codex")
            print(shlex.join(command("<本轮场景配置>")))
        return 0

    def interrupt(signum, _frame):
        raise KeyboardInterrupt(signal.Signals(signum).name)

    signal.signal(signal.SIGTERM, interrupt)
    try:
        if not args.scripted:
            folder = next(folder for folder in output.parents if folder.is_dir())
            space = statvfs(folder)
            if space.f_bavail * space.f_frsize < 1024 * 1024:
                raise OSError(f"实验输出分区可用空间不足：{output.parent}，请先释放空间再启动")
        with episode_config(path, cfg, reuse_world or baseline) as active_path:
            if args.scripted:
                from .tube_insert.reuse import run_reuse

                return run_reuse(active_path, cfg, output, args.hole, manual_review=args.manual_review)
            output.parent.mkdir(parents=True, exist_ok=True)
            print(f"{label}回零", flush=True)
            initial = home_arm(cfg["driver"], side)
            status = run_episode(command(active_path))
        if status:
            return status
        report = json.loads((output / "result.json").read_text())
        if (report.get("finish") or {}).get("status") != "success":
            print("策略未报告放置成功，请检查实验结果和现场状态", file=sys.stderr)
            return 1
        if cup_tower:
            if not any(
                receipt.get("status") == "completed" and receipt.get("final_release_locked") is True
                for action in output.glob("action-*.json")
                for receipt in [json.loads(action.read_text()).get("receipt", {})]
            ):
                print("未找到最终扣杯松爪回执", file=sys.stderr)
                return 1
            print(f"已扣杯并停止动作，实验目录 {output}")
            return 0
        if tower:
            print(f"已完成三色塔，实验目录 {output}")
            return 0
        final = home_arm(cfg["driver"], side, near_home_only=True)
        from codeworld.world import atomic

        atomic(output / "joint-zero.json", {"initial_rad": initial, "final_rad": final,
                                           "tolerance_rad": ZERO_TOLERANCE_RAD})
        print(f"{label}已回零，实验目录 {output}")
        return 0
    except KeyboardInterrupt as exc:
        print(f"实验已中断（{str(exc) or 'SIGINT'}）", file=sys.stderr)
        return 130
    except (RuntimeError, OSError, ValueError) as exc:
        print(str(exc), file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
