from pathlib import Path
import sys
import numpy as np
import pytest

# Giúp pytest import đúng dù chạy ở gốc repo, trong assignment1/, hay trong Docker
sys.path.insert(0, str(Path(__file__).resolve().parent))

from scan import filter_and_convert_vectorized, make_sample_scan
from transforms import (
    apply_transform,
    homogeneous_transform,
    inverse_transform,
    rotation_matrix,
)


@pytest.mark.parametrize("theta_deg", [0.0, 30.0, 90.0, 135.0, -45.0, 270.0])
def test_rotation_preserves_length(theta_deg: float) -> None:
    rng = np.random.default_rng(42)
    vectors = rng.uniform(-10.0, 10.0, size=(20, 2))
    R = rotation_matrix(theta_deg)
    rotated = (R @ vectors.T).T
    assert np.allclose(np.linalg.norm(rotated, axis=1), np.linalg.norm(vectors, axis=1))


@pytest.mark.parametrize(
    "pose",
    [(0.0, 0.0, 0.0), (2.0, 1.0, 90.0), (-3.5, 4.2, -135.0), (1.2, -0.8, 37.5)],
)
def test_transform_inverse_gives_identity(pose: tuple[float, float, float]) -> None:
    T = homogeneous_transform(*pose)
    T_inv = inverse_transform(T)
    assert np.allclose(T @ T_inv, np.eye(3))
    assert np.allclose(T_inv @ T, np.eye(3))


def test_board12_box_lands_at_2_2() -> None:
    # Board 12: robot ở (2, 1), hướng 90°, hộp cách 1 m phía trước (1, 0) -> world (2, 2)
    T_world_robot = homogeneous_transform(2.0, 1.0, 90.0)
    p_world = apply_transform(T_world_robot, np.array([1.0, 0.0]))
    assert np.allclose(p_world, np.array([2.0, 2.0]))


def test_invalid_scan_readings_are_removed() -> None:
    tiny_scan = np.array([1.0, np.inf, 0.0, 2.5, np.nan, -0.5, 3.0], dtype=float)
    pts = filter_and_convert_vectorized(tiny_scan)
    assert pts.shape == (3, 2)
    assert np.all(np.isfinite(pts))
    assert np.allclose(pts[0], np.array([1.0, 0.0]))

    full_pts = filter_and_convert_vectorized(make_sample_scan())
    assert full_pts.shape == (354, 2)
    assert np.all(np.isfinite(full_pts))