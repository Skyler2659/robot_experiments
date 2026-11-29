"""Repeat the right PiPER tube task with reusable CodeWorld geometry."""

from pathlib import Path
import time

import numpy as np
from PIL import Image
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from codeworld.updates import commit_step
from codeworld.world import atomic, read, rigid

from ..host import boot, Cell
from ..insert_tube import home_right
from ..piper_realsense_site import plan_move
from ..robot import PhysicalRobot
from ..scene import prepare
from .confirmation import CARRY_ENDPOINT_SEED_M, TubeConfirmation
from .localization import TopView, find_flat_tube, find_rack, pose_on_y


def tcp_pose(xyz, rotation):
    pose = np.eye(4)
    pose[:3, :3] = rotation
    pose[:3, 3] = xyz
    return pose


def observed(pose, *, upright=False):
    return {"T_W_object": rigid(pose).tolist(),
            "translation_observed_axes": [True, True, True],
            "orientation_observed_axes": [True, not upright, True]}


def fit_held_tube(view, poses, pixels, guess):
    pixels = np.asarray(pixels, dtype=float)
    if pixels.shape != (2, 2, 2) or not np.isfinite(pixels).all():
        raise ValueError("两帧各需标记管口和管底的完整图像像素坐标")

    def fit(i):
        def residual(point):
            return np.concatenate([
                view.project(T[:3, :3]@point+T[:3, 3])-uv[i]
                for T, uv in zip(poses, pixels)
            ])

        solution = least_squares(residual, guess[i])
        if not solution.success or np.linalg.norm(solution.fun) > 8:
            raise ValueError("手持试管的双视角重投影误差过大")
        return solution.x

    mouth, bottom = [fit(i) for i in range(2)]
    if not .073 < np.linalg.norm(bottom-mouth) < .115:
        raise ValueError("手持试管两端还原长度超出可用范围")
    return mouth, bottom


class TubeRun:
    def __init__(self, out, cfg, robo, world, view, *, manual_review=False):
        self.out = out
        self.robo = robo
        self.world = world
        self.view = view
        self.tool_inv = np.linalg.inv(cfg["arms"]["right"]["T_flange_tcp"])
        self.cfg = cfg
        self.confirmation = None if manual_review else TubeConfirmation(view)
        self.report = {"review_mode": "manual" if manual_review else "automatic"}

    def live(self):
        return self.robo.state()["right"]

    def tcp(self):
        return np.asarray(self.live()["T_W_tcp"])

    def snapshot(self, name):
        rgb = self.robo.image("top")
        Image.fromarray(rgb).save(self.out/f"{name}.png")
        if self.cfg.get("recording_wrist"):
            directory = self.out/"r_wrist"
            directory.mkdir(exist_ok=True)
            (directory/f"{name}.png").write_bytes(self.robo.artifact("r_wrist.png"))
        return rgb

    def save(self, status):
        self.report.update(status=status, state=self.live())
        atomic(self.out/"reuse-result.json", self.report)
        print(f"{status}  {self.out}", flush=True)

    def review(self, name):
        path = self.out/f"{name}.json"
        deadline = time.monotonic()+240
        while time.monotonic() < deadline:
            self.check_abort()
            if path.is_file():
                return read(path)
            time.sleep(.2)
        raise TimeoutError(f"等待观察检查点超时：{path}")

    def check_abort(self):
        if (self.out/"abort").exists():
            raise RuntimeError("已按 abort 文件停止")

    def register(self, note, poses, held=None):
        cap = self.world.observe()
        context = self.world.read_context()
        commit_step(self.world._world, cap["capture"], expected_revision=context["revision"],
                    note=note, poses=poses, held=held, unchanged={}, unresolved={}, relations={})

    def update(self, note, payload=None, held=None):
        context = self.world.read_context()
        poses = {} if payload is None else {"loose_tube": observed(payload, upright=True)}
        self.world.commit_step(context["interaction"]["pending_update"]["capture"],
                               expected_revision=context["revision"], note=note, poses=poses,
                               held=held, relations={})

    def clear(self, target):
        q = self.live()
        route = plan_move(None, "right", target@self.tool_inv,
                          {"right": q["joints"]+[q["gripper_width_m"]]})
        if not route:
            return False
        return self.world.check_joint_path([{"right": point} for point in route])["status"] == "CLEAR"

    def move(self, target, note, *, attachment=None):
        self.check_abort()
        self.world.read_context()
        receipt = self.robo.move_to(target[:3, 3], rotation=target[:3, :3], arm="right")
        if receipt["status"] != "completed":
            self.motion_error(note, receipt)
        payload = None if attachment is None else self.tcp()@attachment
        held = None if attachment is None else {"right": "loose_tube"}
        self.update(note, payload, held)

    def grip(self, width):
        self.check_abort()
        self.world.read_context()
        receipt = self.robo.set_gripper(width, arm="right")
        if receipt["status"] != "completed":
            self.motion_error("夹爪动作受阻", receipt)

    def motion_error(self, note, receipt):
        # Planning can fail before a collision check is called.
        if receipt.get("message", "").startswith("Controller path check:"):
            report = self.world._collision.last_report
            raise RuntimeError(f"{note}: {receipt}; {report}")
        raise RuntimeError(f"{note}: {receipt}")

    def carry_stages(self, down):
        straight = np.array([[0., 0., 1.], [0., 1., 0.], [-1., 0., 0.]])
        first_view = tcp_pose([.32, .03, .23], straight)
        second_view = tcp_pose([.32, .14, .25], Rotation.from_euler("z", .4).as_matrix()@straight)
        nominal = tcp_pose([.31, .055, .20], down@Rotation.from_euler("y", -45, degrees=True).as_matrix())
        if self.clear(nominal):
            approach = [(1, nominal)]
        elif self.clear(first_view):
            approach = []
        else:
            withdrawal = tcp_pose([.30, .025, .145], down)
            if not self.clear(withdrawal):
                raise RuntimeError("夹持后没有通过检查的搬运路径，右臂保持当前位置")
            approach = [(1, withdrawal)]
        return [*approach, (2, first_view), (3, second_view)]

    def measure_bottom(self, rgb, local_endpoints):
        tcp = self.tcp()
        ends = [tcp[:3,:3]@end+tcp[:3,3] for end in local_endpoints]
        points, scores = self.confirmation.keypoints(rgb, ends)
        self.report["alignment_template_scores"] = scores
        return self.view.on_plane(points[1], ends[1][2]), points[1]

    def place(self, first_tcp, hole_index):
        rgb = self.snapshot("initial-top")
        tube_z = float(self.cfg["table_height_m"])+.0071
        # Physical rack rim height and CAD datum from the successful workcell run.
        rim_z, local_rim = .116, .139
        holes, residual = find_rack(self.view, rgb, rim_z)
        hole = holes[hole_index-1]
        mouth, bottom, scores = find_flat_tube(self.view, rgb, tube_z)
        axis = bottom-mouth
        axis /= np.linalg.norm(axis)
        center = (mouth+bottom)/2
        rack_pose = pose_on_y(holes.mean(axis=0)-[0, 0, local_rim], holes[-1]-holes[0])
        tube_pose = pose_on_y(center, axis)
        self.register("Current top RGB updates only the rack and loose tube in the imported scene.",
                      {"loose_tube": observed(tube_pose), "tube_rack": observed(rack_pose)}, {"right": None})
        self.report.update(holes_W_m=holes.tolist(), hole=hole_index, rack_fit_rmse_m=residual,
                           tube_mouth_W_m=mouth.tolist(), tube_bottom_W_m=bottom.tolist(),
                           mouth_scores=scores)
        if self.confirmation is None:
            self.save("awaiting_layout")
            if self.review("layout-review").get("target_empty") is not True:
                raise RuntimeError("目标孔为空尚未确认")
        else:
            self.confirmation.check_empty(rgb, hole)
            self.save("layout_confirmed")

        down = np.column_stack([axis, np.cross([0., 0., -1.], axis), [0., 0., -1.]])
        grasp_xy = (mouth+.030*axis)[:2]
        high = next((p for z in (.112, .103, .095) if self.clear(p := tcp_pose([*grasp_xy, z], down))), None)
        if high is None:
            raise RuntimeError("试管上方没有通过检查的接近位姿")
        self.move(high, "Reached the tube from the starting zero pose.")
        self.grip(.037)
        self.update("Opened the gripper clear of the loose tube.")
        self.world.expect_contacts(grasp={"right": "loose_tube"})
        low = tcp_pose([*grasp_xy, .045], down)
        self.move(low, "Descended to the calibrated grip height.")
        self.world.expect_contacts(grasp={"right": "loose_tube"})
        self.grip(.012)
        if not .014 < self.live()["gripper_width_m"] < .024:
            raise RuntimeError("夹爪反馈未确认试管接触")
        self.update("Measured jaw contact while grasping the loose tube.")
        flat_attachment = np.linalg.inv(self.tcp())@tube_pose
        lift = high.copy()
        self.world.expect_contacts(grasp={"right": "loose_tube"})
        self.move(lift, "Lifted the tube for visual verification.", attachment=flat_attachment)
        self.snapshot("lifted")
        if self.confirmation is None:
            self.save("awaiting_grasp")
            if self.review("grasp-review").get("held") is not True:
                raise RuntimeError("照片未确认试管已提起")

        staging = self.carry_stages(down)
        measured, carry_frames = [], []
        self.report["carry_stages"] = [i for i, _ in staging]
        self.report["carry_tcp"] = []
        for i, p in staging:
            self.move(p, f"Moved the held tube to carry view {i}.", attachment=flat_attachment)
            frame = self.snapshot(f"carry-{i}")
            current = self.tcp()
            self.report["carry_tcp"].append(current.tolist())
            if i in (2, 3):
                carry_frames.append(frame)
                measured.append(current)
        if self.confirmation is None:
            self.save("awaiting_endpoints")
            pixels = self.review("tube-endpoints")["pixels"]
            length = np.linalg.norm(bottom-mouth)
            guess = [(flat_attachment@np.array([0., s*length/2, 0., 1.]))[:3] for s in (-1,1)]
        else:
            guess = CARRY_ENDPOINT_SEED_M
            pixels, scores = [], []
            for frame, pose in zip(carry_frames, measured):
                ends = [pose[:3,:3]@end+pose[:3,3] for end in guess]
                points, confidence = self.confirmation.keypoints(frame, ends, carry=True)
                pixels.append(points.tolist())
                scores.append(confidence)
            self.report["carry_template_scores"] = scores
        self.report["tube_endpoints_px"] = pixels
        local_mouth, local_bottom = fit_held_tube(self.view, measured, pixels, guess)
        local_endpoints = (local_mouth, local_bottom)
        grasp_axis = local_bottom-local_mouth
        grasp_axis /= np.linalg.norm(grasp_axis)
        x_axis = flat_attachment[:3,0]-grasp_axis*(grasp_axis@flat_attachment[:3,0])
        x_axis /= np.linalg.norm(x_axis)
        grasp = tcp_pose((local_mouth+local_bottom)/2,
                         np.column_stack([x_axis, grasp_axis, np.cross(x_axis, grasp_axis)]))
        self.register("Current paired views re-establish the held tube axis.",
                      {"loose_tube": observed(self.tcp()@grasp, upright=True)}, {"right": "loose_tube"})

        yaw = (self.tcp()@grasp)[:3,0].copy()
        yaw[2] = 0
        yaw /= np.linalg.norm(yaw)
        axis_down = np.array([0., 0., -1.])
        rotation = np.column_stack([yaw, axis_down, np.cross(yaw, axis_down)]) @ grasp[:3,:3].T
        xy = hole - rotation@local_bottom
        above = tcp_pose(xy+[0, 0, .063], rotation)
        self.move(above, "Moved into clearance above the currently observed hole.", attachment=grasp)
        target = next((p for gap in (.015,.019,.024,.029)
                       if self.clear(p := tcp_pose(xy+[0, 0, gap], rotation))), None)
        if target is None:
            raise RuntimeError("实际孔口上方没有通过碰撞检查的松爪位姿")
        self.move(target, "Aligned the tube over the hole.", attachment=grasp)
        aligned_frame = self.snapshot("aligned")
        self.report["release_target_W_m"] = target[:3,3].tolist()
        self.report["predicted_bottom_px"] = self.view.project((self.tcp()@np.r_[local_bottom,1.])[:3]).tolist()
        self.report["hole_px"] = self.view.project(hole).tolist()
        if self.confirmation is None:
            self.save("awaiting_release")
            decision = self.review("release-review")
        else:
            tip, _ = self.measure_bottom(aligned_frame, local_endpoints)
            delta = np.r_[hole[:2]-tip[:2], 0.]
            decision = {"correction_W_m": delta.tolist()} if np.linalg.norm(delta) > .002 else {"aligned": True}
        if "correction_W_m" in decision:
            delta = np.asarray(decision["correction_W_m"], dtype=float)
            if delta.shape != (3,) or not np.isfinite(delta).all() or np.linalg.norm(delta) > .018 or delta[2] < 0:
                raise ValueError("对准修正须在 18 毫米以内，且不得降低松爪高度")
            self.move(above, "Lifted before the small alignment correction.", attachment=grasp)
            shifted_above = above.copy()
            shifted_above[:3,3] += delta
            self.move(shifted_above, "Adjusted alignment with clearance.", attachment=grasp)
            target[:3,3] += delta
            self.move(target, "Returned to the adjusted release position.", attachment=grasp)
            corrected_frame = self.snapshot("corrected")
            self.report["alignment_correction_W_m"] = delta.tolist()
            if self.confirmation is None:
                self.save("awaiting_corrected_release")
                decision = self.review("corrected-review")
            else:
                tip, _ = self.measure_bottom(corrected_frame, local_endpoints)
                decision = {"aligned": np.linalg.norm(tip[:2]-hole[:2]) <= .006}
        if decision.get("aligned") is not True:
            raise RuntimeError("下探前未确认对准孔口")
        start = self.tcp()
        self.report["pre_descent_tcp_W_m"] = start[:3,3].tolist()
        for millimeters in (11, 9, 7, 5):
            seat = start.copy()
            seat[2,3] -= millimeters/1000
            if self.clear(seat):
                self.move(seat, "Lowered the held tube vertically toward the hole before opening.",
                          attachment=grasp)
                break
        else:
            raise RuntimeError("孔口下探路径未通过碰撞检查")
        self.report["descent_m"] = float(start[2,3]-self.tcp()[2,3])
        seated = self.snapshot("seated")
        if self.confirmation is None:
            self.save("awaiting_seat_review")
            decision = self.review("seat-review")
        else:
            tip, pixel = self.measure_bottom(seated, local_endpoints)
            gap = tip[2]-hole[2]
            miss = np.linalg.norm(tip[:2]-hole[:2])
            self.report.update(seated_gap_m=float(gap), seated_horizontal_error_m=float(miss),
                               seated_bottom_px=pixel.tolist())
            decision = {"seated": (-.003 <= gap <= .014 and miss <= .006
                                    and self.report["descent_m"] >= .004)}
        extra_mm = decision.get("further_mm", 0)
        if extra_mm:
            if not isinstance(extra_mm, (float, int)) or not 0 < extra_mm <= 5:
                raise ValueError("额外下探距离须大于 0 且不超过 5 毫米")
            seat = self.tcp()
            seat[2,3] -= extra_mm/1000
            self.move(seat, "Lowered the held tube by the observed final clearance.",
                      attachment=grasp)
            self.report["descent_m"] = float(start[2,3]-self.tcp()[2,3])
            self.snapshot("seated-final")
            self.save("awaiting_final_seat_review")
            decision = self.review("seat-final-review")
        if decision.get("seated") is not True:
            raise RuntimeError("松爪前未确认管底已到孔口")
        self.world.expect_contacts(grasp={"right": "loose_tube"})
        self.grip(.050)
        released = self.snapshot("released")
        if self.confirmation is None:
            self.save("awaiting_placement")
            if self.review("placed-review").get("placed") is not True:
                raise RuntimeError("观察尚未确认试管放置成功")
        else:
            self.report["placed_color_scores"] = self.confirmation.check_placed(released, rgb, hole)
        placed = self.tcp()@grasp
        placed[:3,3] = [*hole[:2], .115]
        self.update("Top observation verified the released tube in the target hole.", placed, {"right": None})
        for offset in ([-.035,-.028,.025], [-.030,-.022,.032], [0.,0.,.065]):
            retreat = self.tcp()
            retreat[:3,3] += offset
            if self.clear(retreat):
                self.move(retreat, "Withdrew the empty gripper clear of the placed tube.")
                break
        else:
            raise RuntimeError("放置后没有通过碰撞检查的撤离路径")
        retreat[2,3] += .055
        self.move(retreat, "Raised the empty gripper away from the rack.")
        for _, stage in reversed(staging):
            self.move(stage, "Returned along the clear side of the rack.")
        self.move(first_tcp, "Returned to the surveyed initial TCP pose.")


def run_reuse(path: Path, cfg, out: Path, hole_index: int, *, manual_review=False):
    out.mkdir(parents=True, exist_ok=False)
    if manual_review and cfg.get("manual_motion_review"):
        (out/"approvals").mkdir()
    initial = home_right(cfg["driver"])
    backend, _ = boot(Cell("insert", "Reuse the calibrated right-arm tube scene."), out,
                      config_path=path, record_video=True)
    if not manual_review:
        backend.config["manual_motion_review"] = False
    experiment = None
    try:
        robo = PhysicalRobot(backend)
        bindings, _, _ = prepare(path, robo=robo, robot="physical", out_dir=out, scratch=out/"workspace")
        world = bindings["world"]
        robo._action_observer = world
        top = cfg["cameras"]["top"]
        view = TopView(np.array(top["K"]), np.array(top["T_W_camera"]))
        experiment = TubeRun(out, cfg, robo, world, view, manual_review=manual_review)
        experiment.place(experiment.tcp(), hole_index)
        final = home_right(cfg["driver"], near_home_only=True, robot=backend.adapter.robot)
        backend.capture_into(out/"home", refresh=True)
        experiment.snapshot("home-top")
    except BaseException as exc:
        if experiment is not None:
            experiment.report.update(status="stopped", error=str(exc))
            try:
                experiment.report["state"] = experiment.live()
                experiment.report["state_at_stop"] = True
            except Exception as state_error:
                experiment.report.update(state_at_stop=False, state_error=str(state_error))
            atomic(out/"reuse-result.json", experiment.report)
        raise
    finally:
        backend.close()
    atomic(out/"joint-zero.json", {"initial_rad": initial, "final_rad": final})
    experiment.report.update(status="placed_and_home", final_rad=final)
    atomic(out/"reuse-result.json", experiment.report)
    print(f"试管已放置，右臂已回零  {out}", flush=True)
    return 0
