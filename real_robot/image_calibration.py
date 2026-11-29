"""Rectify camera images using an explicit per-device pinhole calibration."""

import numpy as np


class ImageRectifier:
    def __init__(self, calibration):
        import cv2

        self.size = tuple(calibration["image_size"])
        if len(self.size) != 2 or any(type(v) is not int or v <= 0 for v in self.size):
            raise ValueError("Image calibration needs image_size=[width, height]")
        raw_k = np.asarray(calibration["raw_K"], dtype=float)
        output_k = np.asarray(calibration["rectified_K"], dtype=float)
        distortion = np.asarray(calibration["D"], dtype=float).reshape(-1)
        for k in (raw_k, output_k):
            if (k.shape != (3, 3) or not np.isfinite(k).all()
                    or k[0, 0] <= 0 or k[1, 1] <= 0
                    or not np.allclose(k[2], [0, 0, 1])):
                raise ValueError("Image calibration needs valid raw_K and rectified_K")
        if distortion.size not in (4, 5, 8, 12, 14) or not np.isfinite(distortion).all():
            raise ValueError("Image calibration needs OpenCV distortion coefficients D")
        self.maps = cv2.initUndistortRectifyMap(
            raw_k, distortion, None, output_k, self.size, cv2.CV_32FC1
        )

    def __call__(self, rgb):
        import cv2

        if rgb.shape != (self.size[1], self.size[0], 3) or rgb.dtype != np.uint8:
            raise ValueError("Camera image differs from the calibrated size or uint8 RGB format")
        return cv2.remap(rgb, *self.maps, interpolation=cv2.INTER_LINEAR)
