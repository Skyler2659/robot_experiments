"""Check the top-camera observations used during unattended tube insertion."""

from pathlib import Path

import cv2
import numpy as np


DATA = Path(__file__).resolve().parents[1] / "data" / "tube_insert"
# Initial search windows center on the hand-local fit from the placement calibration.
CARRY_ENDPOINT_SEED_M = np.array([[-.056, .019, .037], [.036, .016, .042]])


def chroma(rgb):
    r, g, b = rgb.astype(np.float32).transpose(2, 0, 1)
    return np.minimum(g-r, b-r)


class TubeConfirmation:
    def __init__(self, view):
        self.view = view
        # Two small aligned chroma patches from a confirmed held tube at this station.
        self.templates = []
        for name in ("mouth", "tip"):
            path = DATA / f"held-{name}.png"
            patch = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
            if patch is None:
                raise ValueError(f"无法读取试管视觉模板：{path}")
            self.templates.append(patch.astype(np.float32)-64)

    def keypoints(self, rgb, world_points, *, carry=False):
        pixels = np.array([self.view.project(point) for point in world_points])
        axis = pixels[1]-pixels[0]
        length = np.linalg.norm(axis)
        if not 90 < length < 205:
            raise ValueError("夹爪中的试管未形成可检查的完整顶视轮廓")
        axis /= length
        side = np.array([-axis[1], axis[0]])
        signal = chroma(rgb)
        radius = 44 if carry else 34
        observed, scores = [], []
        for center, patch, minimum in zip(
            pixels, self.templates, (.86, .88) if carry else (.59, .74)
        ):
            h, w = patch.shape
            x0, y0 = radius+w//2, radius+h//2
            matrix = np.column_stack([axis, side, center-axis*x0-side*y0])
            region = cv2.warpAffine(
                signal, matrix, (w+2*radius, h+2*radius),
                flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP,
            )
            match = cv2.matchTemplate(region, patch, cv2.TM_CCOEFF_NORMED)
            _, score, _, (u, v) = cv2.minMaxLoc(match)
            if score < minimum:
                raise ValueError(f"试管端点在顶视图中的识别置信不足 ({score:.2f})")
            observed.append(matrix@np.array([u+w//2, v+h//2, 1.]))
            scores.append(score)
        displacement = observed[1]-observed[0]
        if not .78*length < displacement@axis < 1.2*length or abs(displacement@side) > 19:
            raise ValueError("试管两端位置与夹持姿态不一致")
        return np.array(observed), scores

    def check_empty(self, rgb, hole):
        if np.percentile(self.hole_regions(chroma(rgb), hole)[0], 90) > 20:
            raise ValueError("顶视图未确认目标孔为空")

    def check_placed(self, rgb, before, hole):
        current = self.hole_regions(chroma(rgb), hole)
        previous = self.hole_regions(chroma(before), hole)
        differences = [a-b for a, b in zip(current, previous)]
        central = (current[0] > 25) & (differences[0] > 12)
        above = (current[1] > 23) & (differences[1] > 10)
        below = (current[2] > 23) & (differences[2] > 10)
        scores = [float(mask.mean()) for mask in (central, above, below)]
        if scores[0] < .52 or scores[1] < .25 or scores[2] < .24:
            raise ValueError(f"顶视图未确认试管穿过目标孔，颜色匹配比例 {scores}")
        return scores

    def hole_regions(self, signal, hole):
        x, y = self.view.project(hole).round().astype(int)
        h, w = signal.shape
        if not (30 <= x < w-30 and 50 <= y < h-57):
            raise ValueError("目标孔离顶视图边缘过近")
        return [signal[y-8:y+8, x-10:x+10], signal[y-49:y-17, x-17:x+29],
                signal[y+21:y+55, x-28:x+20]]
