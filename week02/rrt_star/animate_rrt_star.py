"""二维 RRT* 在连续空间中进行增量采样、选父与重连以寻找渐近最优路径。

RRT*（Rapidly-exploring Random Tree Star）在 RRT 的基础上引入两项关键改进：
1. 邻域选父（Choose Parent）：新节点扩展后，不直接挂在最近邻下，而是在
   半径 ``rewire_radius`` 的邻域内，寻找从起点经该邻居到达新节点累计代价
   最小且视线无碰撞的父节点。
2. 局部重连（Rewire）：检查同一邻域内其他已有节点；若改由新节点中转可
   缩短其到起点的累计代价且连线无碰撞，则改写父节点并向下更新整棵子树的
   累计代价。

随着采样迭代增加，搜索树不断「拉直」旧分支，路径长度持续收敛。坐标沿用
第 1 周的 ``(row, col)`` 格心约定，障碍碰撞采用 ``week02.benchmark_map`` 的
精确线段-AABB 净空检测。

在项目根目录运行：
    python -B -m week02.rrt_star.animate_rrt_star --seed 42
    python -B -m week02.rrt_star.animate_rrt_star --seed 42 --save week02/outputs/rrt_star.gif
"""

import argparse
from collections import deque
from dataclasses import dataclass
from math import dist
from pathlib import Path
import random

from week02.benchmark_map import (
    BENCHMARK_GRID,
    GOAL,
    RESOLUTION,
    START,
    path_length,
    point_clearance,
    segment_is_free,
)


Point = tuple[float, float]


@dataclass(frozen=True)
class StepEvent:
    """记录单次 RRT* 采样迭代的关键状态，用于动画与可视化演示。"""

    iteration: int
    sample_point: Point
    nearest_idx: int
    new_point: Point
    added: bool
    new_idx: int | None
    candidate_neighbors: tuple[int, ...]
    chosen_parent_idx: int | None
    rewired_edges: tuple[tuple[int, int, int], ...]  # (child_idx, old_parent, new_parent)
    best_cost: float | None
    best_path: tuple[Point, ...] | None


@dataclass
class RRTStarResult:
    """RRT* 搜索结果与树结构。"""

    path: list[Point] | None
    cost: float | None
    nodes: list[Point]
    parents: list[int | None]
    costs: list[float]
    iterations_run: int
    first_solution_iter: int | None
    history: list[StepEvent]


def _steer(origin: Point, target: Point, step_size: float) -> Point:
    """从 origin 朝 target 前进不超过 step_size 的距离。"""
    distance = dist(origin, target)
    if distance <= step_size or distance == 0.0:
        return target
    ratio = step_size / distance
    return (
        origin[0] + (target[0] - origin[0]) * ratio,
        origin[1] + (target[1] - origin[1]) * ratio,
    )


def _trace_path(
    nodes: list[Point],
    parents: list[int | None],
    goal_parent_idx: int,
    goal: Point,
) -> list[Point]:
    """沿父节点指针回溯并反转得到从起点到终点的正向路径。"""
    chain: list[Point] = []
    cur: int | None = goal_parent_idx
    while cur is not None:
        chain.append(nodes[cur])
        cur = parents[cur]
    chain.reverse()
    if dist(chain[-1], goal) > 1e-9:
        chain.append(goal)
    return chain


def _propagate_subtree_costs(
    root_idx: int,
    nodes: list[Point],
    children: list[set[int]],
    costs: list[float],
) -> None:
    """重连改父后，按 BFS 精确重算该节点整棵子树的累计代价。"""
    queue: deque[int] = deque([root_idx])
    while queue:
        cur = queue.popleft()
        cur_pt = nodes[cur]
        cur_cost = costs[cur]
        for child in children[cur]:
            costs[child] = cur_cost + dist(cur_pt, nodes[child])
            queue.append(child)


def search(
    grid: tuple[str, ...],
    start: Point,
    goal: Point,
    *,
    max_iter: int = 1500,
    step_size: float = 1.8,
    goal_sample_rate: float = 0.10,
    goal_tolerance: float = 1.8,
    rewire_radius: float = 3.5,
    clearance_margin: float = 0.0,
    seed: int = 42,
    record_history: bool = False,
) -> RRTStarResult:
    """在二维栅格地图的连续空间上运行 RRT* 并返回最优可行路径与树结构。"""
    start_pt = (float(start[0]), float(start[1]))
    goal_pt = (float(goal[0]), float(goal[1]))

    if (
        point_clearance(start_pt, grid, resolution=RESOLUTION) <= clearance_margin
        or point_clearance(goal_pt, grid, resolution=RESOLUTION) <= clearance_margin
    ):
        return RRTStarResult(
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
        return RRTStarResult(
            path=[start_pt],
            cost=0.0,
            nodes=[start_pt],
            parents=[None],
            costs=[0.0],
            iterations_run=0,
            first_solution_iter=0,
            history=[],
        )

    rows = len(grid)
    cols = len(grid[0])
    rng = random.Random(seed)

    nodes: list[Point] = [start_pt]
    parents: list[int | None] = [None]
    costs: list[float] = [0.0]
    children: list[set[int]] = [set()]
    goal_candidates: list[int] = []
    history: list[StepEvent] = []
    first_solution_iter: int | None = None

    def current_best_goal() -> tuple[int | None, float | None]:
        best_idx: int | None = None
        best_val: float | None = None
        for idx in goal_candidates:
            cand_cost = costs[idx] + dist(nodes[idx], goal_pt)
            if best_val is None or cand_cost < best_val:
                best_val = cand_cost
                best_idx = idx
        return best_idx, best_val

    for iteration in range(1, max_iter + 1):
        # 1. 随机采样（按 goal_sample_rate 概率向目标偏置）
        if rng.random() < goal_sample_rate:
            sample_pt = goal_pt
        else:
            sample_pt = (rng.uniform(0.0, rows - 1.0), rng.uniform(0.0, cols - 1.0))

        # 2. 寻找最近邻并向采样点扩展一步
        nearest_idx = min(range(len(nodes)), key=lambda i: dist(nodes[i], sample_pt))
        nearest_pt = nodes[nearest_idx]
        new_pt = _steer(nearest_pt, sample_pt, step_size)

        if dist(nearest_pt, new_pt) <= 1e-9 or not segment_is_free(
            nearest_pt, new_pt, grid, clearance_margin=clearance_margin
        ):
            if record_history:
                b_idx, b_cost = current_best_goal()
                b_path = (
                    tuple(_trace_path(nodes, parents, b_idx, goal_pt))
                    if b_idx is not None
                    else None
                )
                history.append(
                    StepEvent(
                        iteration=iteration,
                        sample_point=sample_pt,
                        nearest_idx=nearest_idx,
                        new_point=new_pt,
                        added=False,
                        new_idx=None,
                        candidate_neighbors=(),
                        chosen_parent_idx=None,
                        rewired_edges=(),
                        best_cost=b_cost,
                        best_path=b_path,
                    )
                )
            continue

        # 3. 邻域选父：在 rewire_radius 内找使累计代价最小的可见父节点
        neighbor_indices = [
            i for i, pt in enumerate(nodes) if dist(pt, new_pt) <= rewire_radius
        ]
        best_parent = nearest_idx
        best_new_cost = costs[nearest_idx] + dist(nearest_pt, new_pt)

        for cand_idx in neighbor_indices:
            if cand_idx == nearest_idx:
                continue
            cand_cost = costs[cand_idx] + dist(nodes[cand_idx], new_pt)
            if cand_cost < best_new_cost and segment_is_free(
                nodes[cand_idx], new_pt, grid, clearance_margin=clearance_margin
            ):
                best_parent = cand_idx
                best_new_cost = cand_cost

        new_idx = len(nodes)
        nodes.append(new_pt)
        parents.append(best_parent)
        costs.append(best_new_cost)
        children.append(set())
        children[best_parent].add(new_idx)

        # 4. 局部重连：检查邻域节点改由 new_idx 中转是否更短
        rewired: list[tuple[int, int, int]] = []
        for nbr_idx in neighbor_indices:
            if nbr_idx == best_parent or nbr_idx == 0:
                continue
            through_new_cost = best_new_cost + dist(new_pt, nodes[nbr_idx])
            if through_new_cost + 1e-12 < costs[nbr_idx] and segment_is_free(
                new_pt, nodes[nbr_idx], grid, clearance_margin=clearance_margin
            ):
                old_parent = parents[nbr_idx]
                assert old_parent is not None
                children[old_parent].remove(nbr_idx)
                parents[nbr_idx] = new_idx
                children[new_idx].add(nbr_idx)
                costs[nbr_idx] = through_new_cost
                _propagate_subtree_costs(nbr_idx, nodes, children, costs)
                rewired.append((nbr_idx, old_parent, new_idx))

        # 5. 检查新节点是否可直连终点
        if dist(new_pt, goal_pt) <= goal_tolerance and segment_is_free(
            new_pt, goal_pt, grid, clearance_margin=clearance_margin
        ):
            goal_candidates.append(new_idx)
            if first_solution_iter is None:
                first_solution_iter = iteration

        if record_history:
            b_idx, b_cost = current_best_goal()
            b_path = (
                tuple(_trace_path(nodes, parents, b_idx, goal_pt))
                if b_idx is not None
                else None
            )
            history.append(
                StepEvent(
                    iteration=iteration,
                    sample_point=sample_pt,
                    nearest_idx=nearest_idx,
                    new_point=new_pt,
                    added=True,
                    new_idx=new_idx,
                    candidate_neighbors=tuple(neighbor_indices),
                    chosen_parent_idx=best_parent,
                    rewired_edges=tuple(rewired),
                    best_cost=b_cost,
                    best_path=b_path,
                )
            )

    best_goal_parent, best_goal_cost = current_best_goal()
    if best_goal_parent is None:
        return RRTStarResult(
            path=None,
            cost=None,
            nodes=nodes,
            parents=parents,
            costs=costs,
            iterations_run=max_iter,
            first_solution_iter=first_solution_iter,
            history=history,
        )

    final_path = _trace_path(nodes, parents, best_goal_parent, goal_pt)
    return RRTStarResult(
        path=final_path,
        cost=best_goal_cost,
        nodes=nodes,
        parents=parents,
        costs=costs,
        iterations_run=max_iter,
        first_solution_iter=first_solution_iter,
        history=history,
    )


def _select_animation_frames(history: list[StepEvent], max_frames: int = 56) -> list[int]:
    """挑选关键帧（含早期扩展、首次找到解、显著重连与等间隔采样），控制 GIF 体积。"""
    if not history:
        return []
    key_indices = {0, len(history) - 1}
    last_cost: float | None = None
    for idx, ev in enumerate(history):
        if ev.added and idx < 25:
            key_indices.add(idx)
        if ev.best_cost is not None and (last_cost is None or ev.best_cost < last_cost - 0.5):
            key_indices.add(idx)
            last_cost = ev.best_cost

    ordered = sorted(key_indices)
    if len(ordered) > max_frames:
        step = len(ordered) / max_frames
        ordered = sorted({ordered[int(i * step)] for i in range(max_frames)} | {len(history) - 1})
    elif len(ordered) < max_frames:
        stride = max(1, len(history) // max_frames)
        for idx in range(0, len(history), stride):
            key_indices.add(idx)
        ordered = sorted(key_indices)
        if len(ordered) > max_frames:
            step = len(ordered) / max_frames
            ordered = sorted(
                {ordered[int(i * step)] for i in range(max_frames)} | {len(history) - 1}
            )
    return ordered


def show_search(
    output: Path | None,
    seed: int = 42,
    max_iter: int = 1200,
    rewire_radius: float = 3.5,
) -> None:
    """播放或导出 RRT* 树生长、邻域选父与局部重连的 Matplotlib 动画。"""
    import matplotlib

    if output:
        matplotlib.use("Agg")

    from matplotlib import pyplot as plt
    from matplotlib.animation import FuncAnimation, PillowWriter
    from matplotlib.collections import LineCollection
    from matplotlib.colors import ListedColormap
    from matplotlib.patches import Circle
    from matplotlib.ticker import MultipleLocator

    grid = BENCHMARK_GRID
    result = search(
        grid,
        START,
        GOAL,
        max_iter=max_iter,
        rewire_radius=rewire_radius,
        seed=seed,
        record_history=True,
    )

    # 重放历史以获取每个帧对应的实时树边集合（反映重连后的树结构）。
    frame_indices = _select_animation_frames(result.history, max_frames=54)
    snapshots: list[tuple[StepEvent, list[tuple[Point, Point]], int]] = []
    live_parents: list[int | None] = [None]
    live_nodes: list[Point] = [(float(START[0]), float(START[1]))]
    total_rewires = 0
    frame_set = set(frame_indices)

    for idx, ev in enumerate(result.history):
        if ev.added and ev.new_idx is not None:
            live_nodes.append(ev.new_point)
            live_parents.append(ev.chosen_parent_idx)
            for child_idx, _, new_parent in ev.rewired_edges:
                live_parents[child_idx] = new_parent
                total_rewires += 1
        if idx in frame_set:
            edges = [
                (
                    (live_nodes[p][1], live_nodes[p][0]),
                    (live_nodes[c][1], live_nodes[c][0]),
                )
                for c, p in enumerate(live_parents)
                if p is not None
            ]
            snapshots.append((ev, edges, total_rewires))

    rows, cols = len(grid), len(grid[0])
    obstacles = [[int(cell == "#") for cell in row] for row in grid]
    fig, ax = plt.subplots(figsize=(7.2, 6.8), layout="constrained")
    ax.imshow(obstacles, cmap=ListedColormap(["#f8fafc", "#1e293b"]), vmin=0, vmax=1)
    ax.set(
        xlim=(-0.5, cols - 0.5),
        ylim=(rows - 0.5, -0.5),
        xticks=range(0, cols, 2),
        yticks=range(0, rows, 2),
        xlabel="X / Column (m)",
        ylabel="Y / Row (m)",
    )
    ax.xaxis.set_minor_locator(MultipleLocator(1, offset=0.5))
    ax.yaxis.set_minor_locator(MultipleLocator(1, offset=0.5))
    ax.grid(which="minor", color="#e2e8f0", linewidth=0.6)
    ax.tick_params(which="minor", bottom=False, left=False)

    tree_lc = LineCollection([], colors="#38bdf8", linewidths=0.85, alpha=0.65, zorder=2)
    rewire_lc = LineCollection([], colors="#d946ef", linewidths=2.2, alpha=0.95, zorder=4)
    ax.add_collection(tree_lc)
    ax.add_collection(rewire_lc)

    # 图例代理对象
    ax.plot([], [], color="#38bdf8", linewidth=1.2, label="RRT* tree")
    ax.plot([], [], color="#d946ef", linewidth=2.2, label="Rewired edges")
    sample_dot, = ax.plot([], [], "x", color="#ef4444", markersize=7, zorder=5, label="Sample")
    route_line, = ax.plot([], [], color="#f97316", linewidth=2.8, zorder=5, label="Best path")
    neighbor_circle = Circle(
        (0.0, 0.0),
        radius=rewire_radius,
        fill=False,
        edgecolor="#6366f1",
        linestyle="--",
        linewidth=1.1,
        alpha=0.8,
        visible=False,
        zorder=3,
    )
    ax.add_patch(neighbor_circle)

    ax.plot(START[1], START[0], marker="o", color="#16a34a", markersize=9, zorder=6, label="Start")
    ax.plot(GOAL[1], GOAL[0], marker="D", color="#7e22ce", markersize=9, zorder=6, label="Goal")
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.10), ncols=3, frameon=False)

    def draw_frame(frame_idx: int) -> None:
        is_hold = frame_idx >= len(snapshots)
        snap_idx = min(frame_idx, len(snapshots) - 1)
        ev, edges, rewire_count = snapshots[snap_idx]
        tree_lc.set_segments(edges)

        if not is_hold:
            sample_dot.set_data([ev.sample_point[1]], [ev.sample_point[0]])
            if ev.added:
                neighbor_circle.set_center((ev.new_point[1], ev.new_point[0]))
                neighbor_circle.set_visible(True)
            else:
                neighbor_circle.set_visible(False)
            rewire_segs = [
                (
                    (result.nodes[new_p][1], result.nodes[new_p][0]),
                    (result.nodes[c][1], result.nodes[c][0]),
                )
                for c, _, new_p in ev.rewired_edges
            ]
            rewire_lc.set_segments(rewire_segs)
        else:
            sample_dot.set_data([], [])
            neighbor_circle.set_visible(False)
            rewire_lc.set_segments([])

        if ev.best_path is not None and ev.best_cost is not None:
            route_line.set_data(
                [p[1] for p in ev.best_path], [p[0] for p in ev.best_path]
            )
            cost_str = f"best={ev.best_cost * RESOLUTION:.2f} m"
        else:
            route_line.set_data([], [])
            cost_str = "searching..."

        ax.set_title(
            f"2D RRT* (seed={seed}) | iter {ev.iteration}/{max_iter} | "
            f"rewires={rewire_count} | {cost_str}",
            loc="left",
            fontsize=10.5,
        )

    total_frames = list(range(len(snapshots))) + [len(snapshots)] * 10
    animation = FuncAnimation(fig, draw_frame, frames=total_frames, interval=140, repeat=False)
    if output:
        output.parent.mkdir(parents=True, exist_ok=True)
        animation.save(output, writer=PillowWriter(fps=7))
        plt.close(fig)
        print(
            f"Saved RRT* animation to {output} "
            f"(seed={seed}, iter={max_iter}, path_length={path_length(result.path or []):.2f} m)"
        )
    else:
        plt.show()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, default=42, help="Random seed for RRT*.")
    parser.add_argument("--max-iter", type=int, default=1200, help="Maximum RRT* iterations.")
    parser.add_argument("--save", type=Path, metavar="OUTPUT.gif", help="Export animation GIF.")
    args = parser.parse_args()
    show_search(args.save, seed=args.seed, max_iter=args.max_iter)


if __name__ == "__main__":
    main()
