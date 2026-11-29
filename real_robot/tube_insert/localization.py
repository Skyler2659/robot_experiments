"""Locate the reusable tabletop tube and rack from the calibrated top RGB."""

from dataclasses import dataclass

import cv2
import numpy as np


@dataclass(frozen=True)
class TopView:
    K: np.ndarray
    T_W_C: np.ndarray

    @property
    def projection(self):
        return self.K @ np.linalg.inv(self.T_W_C)[:3]

    def project(self, point):
        pixel = self.projection @ np.r_[point, 1.]
        return pixel[:2] / pixel[2]

    def on_plane(self, pixel, z):
        ray = self.T_W_C[:3, :3] @ np.linalg.solve(self.K, [*pixel, 1.])
        origin = self.T_W_C[:3, 3]
        return origin + ray * ((z - origin[2]) / ray[2])

    def overhead(self, image, z):
        # Raster u points along +Y and v along +X in the right base.
        x_min, y_min, x_max, y_max = .14, -.18, .64, .65
        scale = 1900
        plane = np.array([[0., 1/scale, x_min], [1/scale, 0., y_min], [0., 0., z], [0., 0., 1.]])
        warped = cv2.warpPerspective(
            image, self.projection @ plane,
            (round((y_max-y_min)*scale), round((x_max-x_min)*scale)),
            flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP,
        )

        def to_world(pixel):
            u, v = pixel
            return np.array([x_min+v/scale, y_min+u/scale, z])

        return warped, to_world, scale


def pose_on_y(center, axis):
    y = np.asarray(axis, dtype=float)
    y = y / np.linalg.norm(y)
    z = np.array([0., 0., 1.]) - y * y[2]
    z /= np.linalg.norm(z)
    pose = np.eye(4)
    pose[:3, :3] = np.column_stack([np.cross(y, z), y, z])
    pose[:3, 3] = center
    return pose


def find_rack(view, rgb, rim_z, *, pitch=.025):
    overhead, to_world, scale = view.overhead(rgb, rim_z)
    gray = cv2.cvtColor(overhead, cv2.COLOR_RGB2GRAY)
    circles = cv2.HoughCircles(
        cv2.GaussianBlur(gray, (5, 5), 0), cv2.HOUGH_GRADIENT, 1.2, 29,
        param1=36, param2=17, minRadius=13, maxRadius=25,
    )
    if circles is None:
        raise ValueError("顶视图中未找到管架孔")
    points = circles[0, :, :2]
    row_index = np.arange(6)
    solutions = []
    for start in points:
        for end in points:
            delta = end - start
            if delta[0] <= 0 or abs(np.linalg.norm(delta) - 5*pitch*scale) > 17:
                continue
            proposed = start + row_index[:, None] * delta/5
            distances = np.linalg.norm(proposed[:, None, :] - points[None, :, :], axis=2)
            matched = points[distances.argmin(axis=1)]
            if np.max(distances.min(axis=1)) > 11:
                continue
            a, b = np.linalg.lstsq(np.column_stack([row_index-2.5, np.ones(6)]), matched, rcond=None)[0]
            row = b + (row_index-2.5)[:, None]*a
            error = np.linalg.norm(row-matched, axis=1)
            if np.max(error) <= 8:
                solutions.append((np.mean(error**2), row))
    if not solutions:
        raise ValueError("未识别出六个等距管架孔")
    solutions.sort(key=lambda result: result[0])
    score, row = solutions[0]
    if any(other_score < score+5 and np.linalg.norm(other.mean(axis=0)-row.mean(axis=0)) > 20
           for other_score, other in solutions[1:]):
        raise ValueError("顶视图中有多组候选管架孔")
    return np.asarray([to_world(p) for p in row]), float(np.sqrt(score)/scale)


def find_flat_tube(view, rgb, center_z):
    overhead, to_world, scale = view.overhead(rgb, center_z)
    r, g, b = (c.astype(np.int16) for c in cv2.split(overhead))
    mask = ((g-r > 11) & (b-r > 7) & (g > 31)).astype('uint8')*255
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    candidates = []
    for contour in contours:
        center, dims, angle = cv2.minAreaRect(contour)
        length, width = max(dims), min(dims)
        if not (.073 < length/scale < .115 and .011 < width/scale < .029
                and cv2.contourArea(contour) > .68*length*width):
            continue
        angle = np.deg2rad(angle+(90 if dims[0] < dims[1] else 0))
        d = np.array([np.cos(angle), np.sin(angle)])
        candidates.append((np.array(center), d, length, width))
    if len(candidates) != 1:
        raise ValueError(f"桌面上应可识别一支平放试管，当前候选数为 {len(candidates)}")
    center, d, length, width = candidates[0]
    side = np.array([-d[1], d[0]])
    xs = np.linspace(-length/2-3, length/2+3, 200)
    ys = np.linspace(-.65*width, .65*width, 51)
    uv = center + xs[None, :, None]*d + ys[:, None, None]*side
    strip = cv2.remap(overhead, uv[..., 0].astype('float32'), uv[..., 1].astype('float32'), cv2.INTER_LINEAR)
    gray = cv2.cvtColor(strip, cv2.COLOR_RGB2GRAY)

    def rim_score(end):
        core = np.median(end[18:33, 8:20])
        rim = np.median(end[[13, 15, 35, 37], 8:20])
        return float(rim-core)

    scores = (rim_score(gray), rim_score(gray[:, ::-1]))
    if abs(scores[0]-scores[1]) < 4:
        raise ValueError("试管管口特征不明确，请将管口朝向顶相机重新摆放")
    if scores[0] > scores[1]:
        d = -d
    mouth = to_world(center+d*length/2)
    tip = to_world(center-d*length/2)
    return mouth, tip, scores
