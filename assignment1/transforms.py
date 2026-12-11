from pathlib import Path
import sys
import numpy as np


def rotation_matrix(theta_deg: float) -> np.ndarray:
    """Ma trận quay 2D R(theta) ngược chiều kim đồng hồ."""
    th = np.deg2rad(theta_deg)
    c, s = np.cos(th), np.sin(th)
    return np.array([[c, -s], [s, c]], dtype=float)


def homogeneous_transform(x: float, y: float, theta_deg: float) -> np.ndarray:
    """Ma trận biến đổi thuần nhất 3x3 T(x, y, theta)."""
    T = np.eye(3, dtype=float)
    T[:2, :2] = rotation_matrix(theta_deg)
    T[:2, 2] = [x, y]
    return T


def inverse_transform(T: np.ndarray) -> np.ndarray:
    """Phép biến đổi ngược T^-1 = [[R^T, -R^T t], [0, 0, 1]]."""
    R = T[:2, :2]
    t = T[:2, 2]
    T_inv = np.eye(3, dtype=float)
    T_inv[:2, :2] = R.T
    T_inv[:2, 2] = -R.T @ t
    return T_inv


def apply_transform(T: np.ndarray, point_xy: np.ndarray) -> np.ndarray:
    """Áp dụng ma trận T (3x3) lên điểm 2D [x, y] -> [x', y']."""
    p_h = np.array([point_xy[0], point_xy[1], 1.0], dtype=float)
    return (T @ p_h)[:2]


if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    from scan import detect_obstacles, make_sample_scan

    # 11.2: Robot ở (2, 1), hướng 90°; LiDAR gắn trước tâm robot 0.10 m
    T_world_robot = homogeneous_transform(2.0, 1.0, 90.0)
    T_robot_lidar = homogeneous_transform(0.10, 0.0, 0.0)
    T_world_lidar = T_world_robot @ T_robot_lidar

    scan = make_sample_scan()
    obstacles = detect_obstacles(scan, threshold=3.0)

    print("11.2 Obstacle centroids in World Frame:")
    for idx, obs in enumerate(obstacles, start=1):
        p_lidar = obs["centroid"]
        p_world = apply_transform(T_world_lidar, p_lidar)
        print(
            f"  Obstacle {idx}: lidar=({p_lidar[0]:.3f}, {p_lidar[1]:.3f}) m "
            f"-> world=({p_world[0]:.3f}, {p_world[1]:.3f}) m"
        )

    # 11.3: Điểm world (3, 1) trong hệ tọa độ robot
    T_robot_world = inverse_transform(T_world_robot)
    p_robot = apply_transform(T_robot_world, np.array([3.0, 1.0]))
    print(f"\n11.3 World (3, 1) in robot frame: ({p_robot[0]:.3f}, {p_robot[1]:.3f}) m")