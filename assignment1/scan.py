import math
import timeit
import numpy as np


def make_sample_scan() -> np.ndarray:
    """Dữ liệu LiDAR 360° đúng theo đề Assignment 1 (0° trước, 90° trái)."""
    scan = np.full(360, 4.0)
    scan[30:41] = 1.2
    scan[175:186] = 2.0
    scan[260:271] = 0.8
    scan[120:125] = np.inf  # no return
    scan[300] = 0.0         # faulty reading
    return scan


def filter_and_convert_vectorized(scan: np.ndarray) -> np.ndarray:
    """Câu 10.1: Lọc mẫu lỗi và đổi tọa độ cực -> Descartes (N, 2), hoàn toàn vector hóa."""
    angles = np.deg2rad(np.arange(len(scan)))
    valid = np.isfinite(scan) & (scan > 0.0)
    r = scan[valid]
    theta = angles[valid]
    x = r * np.cos(theta)
    y = r * np.sin(theta)
    return np.column_stack((x, y))


def filter_and_convert_loop(scan: np.ndarray) -> np.ndarray:
    """Câu 10.3: Phiên bản vòng lặp Python thuần để so sánh hiệu năng."""
    points = []
    for i, r in enumerate(scan):
        if math.isfinite(r) and r > 0.0:
            theta = math.radians(i)
            points.append((r * math.cos(theta), r * math.sin(theta)))
    return np.array(points, dtype=float)


def detect_obstacles(scan: np.ndarray, threshold: float = 3.0) -> list[dict]:
    """Câu 10.2: Tự động phát hiện cụm vật cản liên tiếp < threshold bằng np.diff."""
    angles = np.deg2rad(np.arange(len(scan)))
    valid = np.isfinite(scan) & (scan > 0.0)
    near = valid & (scan < threshold)

    # Pad False ở hai đầu để không bỏ sót cụm chạm biên 0° hoặc 359°
    padded = np.concatenate(([False], near, [False])).astype(int)
    diff = np.diff(padded)
    starts = np.where(diff == 1)[0]
    ends = np.where(diff == -1)[0]  # chỉ số kết thúc độc quyền [start, end)

    obstacles = []
    for start, end in zip(starts, ends):
        r_seg = scan[start:end]
        th_seg = angles[start:end]
        xs = r_seg * np.cos(th_seg)
        ys = r_seg * np.sin(th_seg)
        obstacles.append({
            "start_deg": int(start),
            "end_deg": int(end - 1),               # góc cuối thực tế (inclusive)
            "angular_span_deg": int((end - 1) - start),
            "num_readings": int(end - start),
            "mean_distance": float(np.mean(r_seg)),
            "centroid": np.array([float(np.mean(xs)), float(np.mean(ys))]),
        })
    return obstacles


if __name__ == "__main__":
    scan = make_sample_scan()

    # 10.1
    pts_vec = filter_and_convert_vectorized(scan)
    print(f"10.1 Valid points shape: {pts_vec.shape} (N = {len(pts_vec)})")

    # 10.2
    obstacles = detect_obstacles(scan, threshold=3.0)
    print(f"\n10.2 Detected {len(obstacles)} obstacles (< 3.0 m):")
    for idx, obs in enumerate(obstacles, start=1):
        cx, cy = obs["centroid"]
        print(
            f"  Obstacle {idx}: angles {obs['start_deg']}°..{obs['end_deg']}° "
            f"(span = {obs['angular_span_deg']}°, {obs['num_readings']} beams), "
            f"mean_dist = {obs['mean_distance']:.3f} m, "
            f"centroid = ({cx:.3f}, {cy:.3f}) m"
        )

    # 10.3: Kiểm tra kết quả giống nhau trước rồi mới đo thời gian
    pts_loop = filter_and_convert_loop(scan)
    assert np.allclose(pts_vec, pts_loop), "Mismatch between vectorized and loop!"

    runs = 1000
    t_vec = timeit.timeit(lambda: filter_and_convert_vectorized(scan), number=runs)
    t_loop = timeit.timeit(lambda: filter_and_convert_loop(scan), number=runs)
    speedup = t_loop / t_vec
    print(f"\n10.3 Benchmark ({runs} runs):")
    print(f"  Vectorized NumPy: {t_vec * 1000:.2f} ms")
    print(f"  Plain Python loop: {t_loop * 1000:.2f} ms")
    print(f"  Speed-up: {speedup:.2f}x")