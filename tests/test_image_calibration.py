import numpy as np
import pytest

from real_robot.image_calibration import ImageRectifier


def calibration():
    return {
        "image_size": [80, 60],
        "raw_K": [[45, 0, 40], [0, 45, 30], [0, 0, 1]],
        "rectified_K": [[47, 0, 39], [0, 47, 29], [0, 0, 1]],
        "D": [0.15, -0.04, 0.002, -0.001, 0],
    }


def test_rectification_matches_opencv_and_preserves_rgb_channels():
    cv2 = pytest.importorskip("cv2")
    spec = calibration()
    rgb = np.random.default_rng(0).integers(0, 256, (60, 80, 3), dtype=np.uint8)
    expected = cv2.undistort(
        rgb, np.asarray(spec["raw_K"], float), np.asarray(spec["D"]),
        None, np.asarray(spec["rectified_K"], float),
    )
    actual = ImageRectifier(spec)(rgb)
    # Float remap tables and undistort's fixed-point maps may round differently.
    assert np.abs(actual.astype(float) - expected).mean() < 0.05
    assert np.abs(actual.astype(float) - rgb).mean() > 10


def test_rectification_rejects_unmatched_resolution():
    pytest.importorskip("cv2")
    with pytest.raises(ValueError, match="calibrated size"):
        ImageRectifier(calibration())(np.zeros((80, 60, 3), dtype=np.uint8))


def test_rectification_rejects_invalid_calibration():
    pytest.importorskip("cv2")
    spec = calibration()
    spec["D"] = [float("nan")] * 5
    with pytest.raises(ValueError, match="distortion"):
        ImageRectifier(spec)
