from collections import deque
import matplotlib
matplotlib.use("Agg")  # BẮT BUỘC đặt trước pyplot để chạy không lỗi trong Docker!
import matplotlib.pyplot as plt
import numpy as np
from pathlib import Path
from matplotlib.colors import ListedColormap

L1, L2 = 1.0, 0.8
PILLAR_CENTER = np.array([1.2, 0.6])
PILLAR_RADIUS = 0.25
STEP_DEG = 2
GRID_SIZE = 360 // STEP_DEG  # 180

def forward_kinematics(theta1_deg: float, theta2_deg: float, l1: float = L1, l2: float = L2):
    t1 = np.deg2rad(theta1_deg)
    t12 = np.deg2rad(theta1_deg + theta2_deg)
    elbow = np.array([l1 * np.cos(t1), l1 * np.sin(t1)])
    hand = elbow + np.array([l2 * np.cos(t12), l2 * np.sin(t12)])
    return elbow, hand

def point_to_segment_distance(p: np.ndarray, a: np.ndarray, b: np.ndarray) -> float:
    ab = b - a
    t = np.clip(np.dot(p - a, ab) / np.dot(ab, ab), 0.0, 1.0)
    closest = a + t * ab
    return float(np.linalg.norm(p - closest))

def is_collision(theta1_deg: float, theta2_deg: float) -> bool:
    origin = np.array([0.0, 0.0])
    elbow, hand = forward_kinematics(theta1_deg, theta2_deg)
    d1 = point_to_segment_distance(PILLAR_CENTER, origin, elbow)
    d2 = point_to_segment_distance(PILLAR_CENTER, elbow, hand)
    return (d1 <= PILLAR_RADIUS) or (d2 <= PILLAR_RADIUS)

def build_cspace_grid() -> np.ndarray:
    blocked = np.zeros((GRID_SIZE, GRID_SIZE), dtype=bool)
    for i in range(GRID_SIZE):
        for j in range(GRID_SIZE):
            blocked[i, j] = is_collision(i * STEP_DEG, j * STEP_DEG)
    return blocked

def bfs_torus(
    blocked: np.ndarray,
    start_idx: tuple[int, int],
    goal_idx: tuple[int, int],
    wrap: bool = True,
):
    if blocked[start_idx] or blocked[goal_idx]:
        return None
    n = blocked.shape[0]
    queue = deque([start_idx])
    parent = {start_idx: None}

    while queue:
        i, j = queue.popleft()
        if (i, j) == goal_idx:
            path = []
            cur = goal_idx
            while cur is not None:
                path.append(cur)
                cur = parent[cur]
            return path[::-1]

        for di, dj in ((-1, 0), (1, 0), (0, -1), (0, 1)):
            if wrap:
                ni, nj = (i + di) % n, (j + dj) % n
            else:
                ni, nj = i + di, j + dj
                if not (0 <= ni < n and 0 <= nj < n):
                    continue
            if not blocked[ni, nj] and (ni, nj) not in parent:
                parent[(ni, nj)] = (i, j)
                queue.append((ni, nj))
    return None


def plot_cspace(blocked: np.ndarray, path: list[tuple[int, int]] | None, out_path: Path) -> None:
    fig, (ax_c, ax_w) = plt.subplots(1, 2, figsize=(13.5, 6.0))

    # --- Panel 1: Configuration Space (C-space) ---
    cmap = ListedColormap(["#f8f9fa", "#d62728"])  # nền xám nhạt = tự do, đỏ = va chạm
    half = STEP_DEG / 2
    ax_c.imshow(
        blocked.T,
        origin="lower",
        cmap=cmap,
        extent=[-half, 360 - half, -half, 360 - half],
        interpolation="nearest",
        zorder=1,
    )
    # Vẽ khung ranh giới chuẩn [0°, 360°] × [0°, 360°]
    ax_c.plot([0, 360, 360, 0, 0], [0, 0, 360, 360, 0], color="#444444", linewidth=1.0, linestyle=":", zorder=2)

    if path:
        xs, ys = [], []
        for idx, (i, j) in enumerate(path):
            if idx > 0:
                prev_i, prev_j = path[idx - 1]
                if abs(i - prev_i) > 1 or abs(j - prev_j) > 1:
                    xs.append(np.nan)
                    ys.append(np.nan)
            xs.append(i * STEP_DEG)
            ys.append(j * STEP_DEG)

        ax_c.plot(xs, ys, color="#0052cc", linewidth=3.5, zorder=4, label="BFS shortest path (135 steps)")

        # Vẽ mũi tên chỉ rõ hướng đi xuyên biên Torus: 0° -> 358° -> 270° -> 180° -> 90°
        for x_from, x_to in [(350, 290), (260, 200), (170, 110)]:
            ax_c.annotate(
                "",
                xy=(x_to, 0),
                xytext=(x_from, 0),
                arrowprops=dict(arrowstyle="->", color="#0052cc", lw=2.2),
                zorder=5,
            )
        ax_c.annotate(
            "wraps across\n0° ↔ 360°",
            xy=(358, 0),
            xytext=(275, 42),
            arrowprops=dict(arrowstyle="->", color="#0052cc", lw=1.4),
            fontsize=9,
            color="#0052cc",
            fontweight="bold",
        )

        ax_c.scatter(path[0][0] * STEP_DEG, path[0][1] * STEP_DEG, color="#2ca02c", edgecolor="black", s=95, zorder=6, label="Start (0°, 0°)")
        ax_c.scatter(path[-1][0] * STEP_DEG, path[-1][1] * STEP_DEG, color="#ffbf00", edgecolor="black", s=105, zorder=6, label="Goal (90°, 0°)")

    blocked_pct = 100.0 * np.sum(blocked) / blocked.size
    ax_c.set_xlim(-14, 374)
    ax_c.set_ylim(-14, 374)
    ax_c.set_xticks([0, 90, 180, 270, 360])
    ax_c.set_yticks([0, 90, 180, 270, 360])
    ax_c.set_xlabel(r"$\theta_1$ (degrees)")
    ax_c.set_ylabel(r"$\theta_2$ (degrees)")
    ax_c.set_title(f"C-Space (2° grid) — Blocked: {blocked_pct:.2f}%")
    ax_c.legend(loc="upper right", framealpha=0.95)
    ax_c.grid(True, linestyle="--", alpha=0.35)

    # --- Panel 2: Real-Room Workspace & Arm Motion ---
    # Vòng tròn giới hạn tầm với r_max = L1 + L2 và r_min = |L1 - L2|
    outer_circle = plt.Circle((0, 0), L1 + L2, fill=False, edgecolor="#bbbbbb", linestyle="--", linewidth=1.2)
    inner_circle = plt.Circle((0, 0), abs(L1 - L2), fill=False, edgecolor="#cccccc", linestyle=":", linewidth=1.0)
    pillar_patch = plt.Circle(PILLAR_CENTER, PILLAR_RADIUS, facecolor="#d62728", edgecolor="#8b0000", alpha=0.85, zorder=4, label="Pillar (1.2, 0.6), r=0.25 m")
    ax_w.add_patch(outer_circle)
    ax_w.add_patch(inner_circle)
    ax_w.add_patch(pillar_patch)

    if path:
        # Vẽ quỹ đạo đầu tay (hand path)
        hand_pts = np.array([forward_kinematics(i * STEP_DEG, j * STEP_DEG)[1] for i, j in path])
        ax_w.plot(hand_pts[:, 0], hand_pts[:, 1], color="#0052cc", linestyle="--", linewidth=2.0, zorder=3, label="End-effector path (270° CW)")

        # Vẽ các tư thế trung gian của cánh tay (mờ dần)
        sample_indices = np.linspace(0, len(path) - 1, 10, dtype=int)[1:-1]
        for idx in sample_indices:
            i, j = path[idx]
            elbow, hand = forward_kinematics(i * STEP_DEG, j * STEP_DEG)
            ax_w.plot([0, elbow[0], hand[0]], [0, elbow[1], hand[1]], color="#4c78a8", alpha=0.35, linewidth=2.0, zorder=3)
            ax_w.scatter([elbow[0], hand[0]], [elbow[1], hand[1]], color="#4c78a8", alpha=0.45, s=18, zorder=3)

        # Vẽ tư thế Start (xanh lá) và Goal (vàng cam) đậm nét
        e_s, h_s = forward_kinematics(path[0][0] * STEP_DEG, path[0][1] * STEP_DEG)
        e_g, h_g = forward_kinematics(path[-1][0] * STEP_DEG, path[-1][1] * STEP_DEG)
        ax_w.plot([0, e_s[0], h_s[0]], [0, e_s[1], h_s[1]], color="#2ca02c", linewidth=3.5, marker="o", markersize=6, zorder=5, label="Start arm (0°, 0°)")
        ax_w.plot([0, e_g[0], h_g[0]], [0, e_g[1], h_g[1]], color="#e69f00", linewidth=3.5, marker="o", markersize=6, zorder=5, label="Goal arm (90°, 0°)")

    ax_w.scatter([0], [0], color="black", s=70, zorder=6, label="Base (0, 0)")
    ax_w.set_aspect("equal", adjustable="box")
    ax_w.set_xlim(-2.1, 2.1)
    ax_w.set_ylim(-2.1, 2.1)
    ax_w.set_xlabel("x (m)")
    ax_w.set_ylabel("y (m)")
    ax_w.set_title("Physical 2R Arm Motion Along BFS Path")
    ax_w.legend(loc="lower left", fontsize=8.5, framealpha=0.95)
    ax_w.grid(True, linestyle="--", alpha=0.35)

    fig.tight_layout()
    fig.savefig(out_path, dpi=160)
    plt.close(fig)


if __name__ == "__main__":
    blocked = build_cspace_grid()
    total_cells = blocked.size
    blocked_cells = int(np.sum(blocked))
    blocked_fraction = blocked_cells / total_cells

    start_idx = (0 // STEP_DEG, 0 // STEP_DEG)     # (0°, 0°) -> (0, 0)
    goal_idx = (90 // STEP_DEG, 0 // STEP_DEG)     # (90°, 0°) -> (45, 0)
    path_wrap = bfs_torus(blocked, start_idx, goal_idx, wrap=True)
    path_no_wrap = bfs_torus(blocked, start_idx, goal_idx, wrap=False)

    print(f"Grid size: {blocked.shape} ({total_cells} cells)")
    print(f"Blocked cells: {blocked_cells} / {total_cells} ({blocked_fraction:.4f} = {blocked_fraction * 100:.2f}%)")
    print(f"BFS without wrap-around: {'NO PATH (trapped at corner!)' if path_no_wrap is None else f'{len(path_no_wrap)-1} steps'}")

    if path_wrap is None:
        print("BFS with wrap-around: No collision-free path found!")
    else:
        print(f"BFS with torus wrap-around: {len(path_wrap) - 1} steps ({len(path_wrap)} waypoints)")
        print("Sample waypoints (theta1, theta2) in degrees:")
        step = max(1, (len(path_wrap) - 1) // 9)
        for k in range(0, len(path_wrap), step):
            i, j = path_wrap[k]
            print(f"  step {k:3d}: ({i * STEP_DEG:3d}°, {j * STEP_DEG:3d}°)")
        if (len(path_wrap) - 1) % step != 0:
            i, j = path_wrap[-1]
            print(f"  step {len(path_wrap)-1:3d}: ({i * STEP_DEG:3d}°, {j * STEP_DEG:3d}°)")

    out_file = Path(__file__).resolve().parent / "cspace.png"
    plot_cspace(blocked, path_wrap, out_file)
    print(f"Saved plot to: {out_file}")