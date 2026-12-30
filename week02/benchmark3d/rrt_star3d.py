"""三维 RRT*（3D Rapidly-exploring Random Tree Star）与 Matplotlib 立体生长动画。

将第 2 周的 2D RRT* 完整推广到三维连续体素空间 ``(x, y, z)``：
1. 三维均匀采样（按 ``goal_sample_rate`` 向目标偏置）；
2. 沿欧氏方向定步扩展 ``step_size``，并用 ``scene3d.segment_is_free_3d`` 做
   三维 Liang-Barsky 闭立方体判交（拒擦障碍棱与角）；
3. 球形邻域 ``rewire_radius`` 内选最优可见父节点；
4. 局部重连并将代价缩减按 BFS 精确传播至整棵子树。

在项目根目录运行：
    python -B -m week02.benchmark3d.rrt_star3d --seed 42
    python -B -m week02.benchmark3d.rrt_star3d --seed 42 --save week02/outputs/rrt_star3d.gif
"""

import argparse
from collections.abc import Callable
from collections import deque
from dataclasses import dataclass
from math import dist
from pathlib import Path
import random

from week02.benchmark3d.scene3d import (
    GOAL_3D,
    Grid3D,
    Point3D,
    RESOLUTION,
    SCENE_3D,
    START_3D,
    path_length_3d,
    point_is_free_3d,
    scene_shape,
    segment_is_free_3d,
)


@dataclass(frozen=True)
class StepEvent3D:
    """记录单次 3D RRT* 采样迭代的关键状态。"""

    iteration: int
    sample_point: Point3D
    nearest_idx: int
    new_point: Point3D
    added: bool
    new_idx: int | None
    chosen_parent_idx: int | None
    rewired_edges: tuple[tuple[int, int, int], ...]
    best_cost: float | None
    best_path: tuple[Point3D, ...] | None


@dataclass
class RRTStar3DResult:
    """3D RRT* 搜索结果与树结构。"""

    path: list[Point3D] | None
    cost: float | None
    nodes: list[Point3D]
    parents: list[int | None]
    costs: list[float]
    iterations_run: int
    first_solution_iter: int | None
    history: list[StepEvent3D]


def _steer_3d(origin: Point3D, target: Point3D, step_size: float) -> Point3D:
    d = dist(origin, target)
    if d <= step_size or d == 0.0:
        return target
    ratio = step_size / d
    return (
        origin[0] + (target[0] - origin[0]) * ratio,
        origin[1] + (target[1] - origin[1]) * ratio,
        origin[2] + (target[2] - origin[2]) * ratio,
    )


def _trace_path_3d(
    nodes: list[Point3D],
    parents: list[int | None],
    goal_parent_idx: int,
    goal: Point3D,
) -> list[Point3D]:
    chain: list[Point3D] = []
    cur: int | None = goal_parent_idx
    while cur is not None:
        chain.append(nodes[cur])
        cur = parents[cur]
    chain.reverse()
    if dist(chain[-1], goal) > 1e-9:
        chain.append(goal)
    return chain


def _propagate_subtree_costs_3d(
    root_idx: int,
    nodes: list[Point3D],
    children: list[set[int]],
    costs: list[float],
) -> None:
    queue: deque[int] = deque([root_idx])
    while queue:
        cur = queue.popleft()
        cur_pt = nodes[cur]
        cur_cost = costs[cur]
        for ch in children[cur]:
            costs[ch] = cur_cost + dist(cur_pt, nodes[ch])
            queue.append(ch)


def search(
    grid: Grid3D,
    start: Point3D,
    goal: Point3D,
    *,
    max_iter: int = 1600,
    step_size: float = 1.6,
    goal_sample_rate: float = 0.12,
    goal_tolerance: float = 1.8,
    rewire_radius: float = 3.2,
    seed: int = 42,
    record_history: bool = False,
) -> RRTStar3DResult:
    """在三维体素地图的连续空间上运行 3D RRT*。"""
    def free(a, b):
        return segment_is_free_3d(a, b, grid)

    def sample(rng):
        return tuple(rng.uniform(0., size - 1.) for size in scene_shape(grid))

    return search_space(start, goal, free, sample, max_iter=max_iter, step_size=step_size,
                        goal_sample_rate=goal_sample_rate, goal_tolerance=goal_tolerance,
                        rewire_radius=rewire_radius, seed=seed, record_history=record_history,
                        point_free=lambda p: point_is_free_3d(p, grid))


def search_space(
    start: Point3D,
    goal: Point3D,
    free: Callable[[Point3D, Point3D], bool],
    sample: Callable[[random.Random], Point3D],
    *,
    max_iter: int,
    step_size: float,
    goal_sample_rate: float,
    goal_tolerance: float,
    rewire_radius: float,
    seed: int,
    record_history: bool = False,
    point_free: Callable[[Point3D], bool] | None = None,
) -> RRTStar3DResult:
    """共用采样、选父和子树重连。连续场景通过 free 验证整条边及端点。"""
    start_pt = (float(start[0]), float(start[1]), float(start[2]))
    goal_pt = (float(goal[0]), float(goal[1]), float(goal[2]))

    valid = point_free or (lambda p: free(p, p))
    if not valid(start_pt) or not valid(goal_pt):
        return RRTStar3DResult(
            path=None,
            cost=None,
            nodes=[],
            parents=[],
            costs=[],
            iterations_run=0,
            first_solution_iter=None,
            history=[],
        )

    if dist(start_pt, goal_pt) <= 1e-9:
        return RRTStar3DResult(
            path=[start_pt],
            cost=0.0,
            nodes=[start_pt],
            parents=[None],
            costs=[0.0],
            iterations_run=0,
            first_solution_iter=0,
            history=[],
        )

    rng = random.Random(seed)

    nodes: list[Point3D] = [start_pt]
    parents: list[int | None] = [None]
    costs: list[float] = [0.0]
    children: list[set[int]] = [set()]
    goal_candidates: list[int] = []
    history: list[StepEvent3D] = []
    first_solution_iter: int | None = None

    def current_best_goal() -> tuple[int | None, float | None]:
        best_idx: int | None = None
        best_val: float | None = None
        for idx in goal_candidates:
            cand = costs[idx] + dist(nodes[idx], goal_pt)
            if best_val is None or cand < best_val:
                best_val = cand
                best_idx = idx
        return best_idx, best_val

    for iteration in range(1, max_iter + 1):
        if rng.random() < goal_sample_rate:
            sample_pt = goal_pt
        else:
            sample_pt = sample(rng)

        nearest_idx = min(range(len(nodes)), key=lambda i: dist(nodes[i], sample_pt))
        nearest_pt = nodes[nearest_idx]
        new_pt = _steer_3d(nearest_pt, sample_pt, step_size)

        if dist(nearest_pt, new_pt) <= 1e-9 or not free(nearest_pt, new_pt):
            if record_history:
                b_idx, b_cost = current_best_goal()
                b_path = (
                    tuple(_trace_path_3d(nodes, parents, b_idx, goal_pt))
                    if b_idx is not None
                    else None
                )
                history.append(
                    StepEvent3D(
                        iteration=iteration,
                        sample_point=sample_pt,
                        nearest_idx=nearest_idx,
                        new_point=new_pt,
                        added=False,
                        new_idx=None,
                        chosen_parent_idx=None,
                        rewired_edges=(),
                        best_cost=b_cost,
                        best_path=b_path,
                    )
                )
            continue

        neighbor_indices = [
            i for i, pt in enumerate(nodes) if dist(pt, new_pt) <= rewire_radius
        ]
        best_parent = nearest_idx
        best_new_cost = costs[nearest_idx] + dist(nearest_pt, new_pt)

        for cand_idx in neighbor_indices:
            if cand_idx == nearest_idx:
                continue
            cand_cost = costs[cand_idx] + dist(nodes[cand_idx], new_pt)
            if cand_cost < best_new_cost and free(nodes[cand_idx], new_pt):
                best_parent = cand_idx
                best_new_cost = cand_cost

        new_idx = len(nodes)
        nodes.append(new_pt)
        parents.append(best_parent)
        costs.append(best_new_cost)
        children.append(set())
        children[best_parent].add(new_idx)

        rewired: list[tuple[int, int, int]] = []
        for nbr_idx in neighbor_indices:
            if nbr_idx == best_parent or nbr_idx == 0:
                continue
            through_new = best_new_cost + dist(new_pt, nodes[nbr_idx])
            if through_new + 1e-12 < costs[nbr_idx] and free(new_pt, nodes[nbr_idx]):
                old_parent = parents[nbr_idx]
                assert old_parent is not None
                children[old_parent].remove(nbr_idx)
                parents[nbr_idx] = new_idx
                children[new_idx].add(nbr_idx)
                costs[nbr_idx] = through_new
                _propagate_subtree_costs_3d(nbr_idx, nodes, children, costs)
                rewired.append((nbr_idx, old_parent, new_idx))

        if dist(new_pt, goal_pt) <= goal_tolerance and free(new_pt, goal_pt):
            goal_candidates.append(new_idx)
            if first_solution_iter is None:
                first_solution_iter = iteration

        if record_history:
            b_idx, b_cost = current_best_goal()
            b_path = (
                tuple(_trace_path_3d(nodes, parents, b_idx, goal_pt))
                if b_idx is not None
                else None
            )
            history.append(
                StepEvent3D(
                    iteration=iteration,
                    sample_point=sample_pt,
                    nearest_idx=nearest_idx,
                    new_point=new_pt,
                    added=True,
                    new_idx=new_idx,
                    chosen_parent_idx=best_parent,
                    rewired_edges=tuple(rewired),
                    best_cost=b_cost,
                    best_path=b_path,
                )
            )

    best_parent_idx, best_goal_cost = current_best_goal()
    if best_parent_idx is None:
        return RRTStar3DResult(
            path=None,
            cost=None,
            nodes=nodes,
            parents=parents,
            costs=costs,
            iterations_run=max_iter,
            first_solution_iter=first_solution_iter,
            history=history,
        )

    final_path = _trace_path_3d(nodes, parents, best_parent_idx, goal_pt)
    return RRTStar3DResult(
        path=final_path,
        cost=best_goal_cost,
        nodes=nodes,
        parents=parents,
        costs=costs,
        iterations_run=max_iter,
        first_solution_iter=first_solution_iter,
        history=history,
    )


def _select_frames(history: list[StepEvent3D], max_frames: int = 44) -> list[int]:
    if not history:
        return []
    key = {0, len(history) - 1}
    last_cost: float | None = None
    for idx, ev in enumerate(history):
        if ev.best_cost is not None and (last_cost is None or ev.best_cost < last_cost - 0.35):
            key.add(idx)
            last_cost = ev.best_cost
    stride = max(1, len(history) // max_frames)
    for idx in range(0, len(history), stride):
        key.add(idx)
    ordered = sorted(key)
    if len(ordered) > max_frames:
        step = len(ordered) / max_frames
        ordered = sorted({ordered[int(i * step)] for i in range(max_frames)} | {len(history) - 1})
    return ordered


def show_search(output: Path | None, seed: int = 42, max_iter: int = 1200) -> None:
    """播放或导出 3D RRT* 立体树生长与重连动画。"""
    import matplotlib

    if output:
        matplotlib.use("Agg")

    import numpy as np
    from matplotlib import pyplot as plt
    from matplotlib.animation import FuncAnimation, PillowWriter
    from matplotlib.patches import Patch
    from mpl_toolkits.mplot3d.art3d import Line3DCollection

    grid = SCENE_3D
    result = search(grid, START_3D, GOAL_3D, max_iter=max_iter, seed=seed, record_history=True)
    frame_indices = _select_frames(result.history, max_frames=44)
    frame_set = set(frame_indices)

    snapshots: list[tuple[StepEvent3D, list[tuple[Point3D, Point3D]], int]] = []
    live_nodes: list[Point3D] = [tuple(float(v) for v in START_3D)]
    live_parents: list[int | None] = [None]
    total_rewires = 0

    for idx, ev in enumerate(result.history):
        if ev.added and ev.new_idx is not None:
            live_nodes.append(ev.new_point)
            live_parents.append(ev.chosen_parent_idx)
            for ch, _, new_p in ev.rewired_edges:
                live_parents[ch] = new_p
                total_rewires += 1
        if idx in frame_set:
            edges = [
                (live_nodes[p], live_nodes[c])
                for c, p in enumerate(live_parents)
                if p is not None
            ]
            snapshots.append((ev, edges, total_rewires))

    occupied = np.array([[list(row) for row in layer] for layer in grid]).transpose(2, 1, 0) == "#"
    size_x, size_y, size_z = occupied.shape
    corners = np.indices(tuple(s + 1 for s in occupied.shape)) - 0.5

    # 按高度层给立体障碍着色，增强三维层次感
    z_idx = np.broadcast_to(np.arange(size_z), occupied.shape)
    facecolors = np.empty(occupied.shape, dtype=object)
    layer_palette = ["#64748b", "#5b6e82", "#4f647a", "#475569", "#3b4c5e", "#334155", "#1e293b"]
    for z in range(size_z):
        facecolors[z_idx == z] = layer_palette[z % len(layer_palette)]

    fig = plt.figure(figsize=(8.2, 6.4), layout="constrained")
    ax = fig.add_subplot(projection="3d")
    ax.voxels(*corners, occupied, facecolors=facecolors, edgecolors="#1e293b", linewidth=0.35, alpha=0.42)
    ax.set(
        xlabel="X (m)",
        ylabel="Y (m)",
        zlabel="Z (m)",
        xlim=(-0.5, size_x - 0.5),
        ylim=(-0.5, size_y - 0.5),
        zlim=(-0.5, size_z - 0.5),
    )
    ax.set_box_aspect((size_x, size_y, size_z * 1.15))
    ax.view_init(elev=27, azim=-56)

    dummy_seg = [(START_3D, START_3D)]
    tree_lc = Line3DCollection(dummy_seg, colors="#38bdf8", linewidths=0.75, alpha=0.52)
    rewire_lc = Line3DCollection(dummy_seg, colors="#d946ef", linewidths=2.2, alpha=0.95)
    ax.add_collection3d(tree_lc)
    ax.add_collection3d(rewire_lc)

    route_line, = ax.plot([], [], [], "-", color="#ea580c", linewidth=3.2, label="Best 3D path", zorder=6)
    ax.plot([], [], [], color="#38bdf8", linewidth=1.2, label="3D RRT* tree")
    ax.plot([], [], [], color="#d946ef", linewidth=2.2, label="Rewired edges")
    ax.plot([START_3D[0]], [START_3D[1]], [START_3D[2]], marker="o", color="#16a34a", markersize=8, label="Start", zorder=7)
    ax.plot([GOAL_3D[0]], [GOAL_3D[1]], [GOAL_3D[2]], marker="D", color="#7e22ce", markersize=8, label="Goal", zorder=7)

    handles, _ = ax.get_legend_handles_labels()
    ax.legend(
        handles=[Patch(facecolor="#5b6e82", alpha=0.45, label="3D Obstacles"), *handles],
        loc="upper center",
        bbox_to_anchor=(0.5, -0.02),
        ncols=3,
        frameon=False,
        fontsize=8.5,
    )

    def draw_frame(frame_idx: int) -> None:
        is_hold = frame_idx >= len(snapshots)
        snap = snapshots[min(frame_idx, len(snapshots) - 1)]
        ev, edges, rewire_count = snap
        tree_lc.set_segments(edges if edges else dummy_seg)
        if not is_hold:
            rewire_segs = [
                (result.nodes[new_p], result.nodes[ch])
                for ch, _, new_p in ev.rewired_edges
            ]
            rewire_lc.set_segments(rewire_segs if rewire_segs else dummy_seg)
        else:
            rewire_lc.set_segments(dummy_seg)

        if ev.best_path is not None and ev.best_cost is not None:
            route_line.set_data_3d(*zip(*ev.best_path))
            cost_str = f"best={ev.best_cost * RESOLUTION:.2f} m"
        else:
            route_line.set_data_3d([], [], [])
            cost_str = "searching..."

        ax.set_title(
            f"3D RRT* (seed={seed}) | iter {ev.iteration}/{max_iter} | rewires={rewire_count} | {cost_str}",
            loc="left",
            fontsize=10,
        )

    frames = list(range(len(snapshots))) + [len(snapshots)] * 10
    animation = FuncAnimation(fig, draw_frame, frames=frames, interval=150, repeat=False)
    if output:
        output.parent.mkdir(parents=True, exist_ok=True)
        animation.save(output, writer=PillowWriter(fps=7))
        plt.close(fig)
        print(
            f"Saved 3D RRT* animation to {output} "
            f"(seed={seed}, iter={max_iter}, length={path_length_3d(result.path or []):.2f} m)"
        )
    else:
        plt.show()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, default=42, help="Random seed for 3D RRT*.")
    parser.add_argument("--max-iter", type=int, default=1200, help="Maximum 3D RRT* iterations.")
    parser.add_argument("--save", type=Path, metavar="OUTPUT.gif", help="Export 3D animation GIF.")
    args = parser.parse_args()
    show_search(args.save, seed=args.seed, max_iter=args.max_iter)


if __name__ == "__main__":
    main()
