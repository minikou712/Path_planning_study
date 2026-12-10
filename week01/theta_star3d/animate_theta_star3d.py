"""三维 Basic Theta* 在体素地图中寻找任意角度的折线路径。

节点坐标为 (x, y, z)，地图以 grid[z][y][x] 存放。六邻接用于产生候选体素。
对每个候选体素，先尝试从当前节点的父节点直达它。若视线被挡，才经当前节点
前进一格。路径累计代价和剩余距离估计分别用航段欧氏距离和到终点的欧氏距离。

视线检查将航段写成起点加上 t 倍位移，t 从 0 增长到 1。用精确分数比较
各轴下一次跨越体素面的时刻。如果多个轴同时跨界，检查此处接触的每个
相邻体素，避免擦过障碍的边或角。父节点回溯得到可跨越多格的航段，
动画在同一张越墙地图上展示它们。

在项目根目录运行 python -m week01.theta_star3d.animate_theta_star3d。
也可直接运行本文件，使用 --save result.gif 导出动画。
"""


import argparse
from fractions import Fraction
from heapq import heappop, heappush
from itertools import combinations, count
from math import dist, inf
from pathlib import Path


WALL_LAYER = ("...#...",) * 3
EXAMPLE_GRID = (WALL_LAYER, WALL_LAYER, (".......",) * 3)
START = (0, 1, 0)
GOAL = (6, 1, 0)
STEPS = ((1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1))


def voxel_is_free(grid, point):
    # 节点坐标用 (x, y, z)，存储按高程层、行、列索引。
    x, y, z = point
    return (
        0 <= z < len(grid)
        and 0 <= y < len(grid[z])
        and 0 <= x < len(grid[z][y])
        and grid[z][y][x] != "#"
    )


def voxel_neighbors(grid, point):
    """生成可通行的六邻接体素。"""
    x, y, z = point
    for dx, dy, dz in STEPS:
        candidate = (x + dx, y + dy, z + dz)
        if voxel_is_free(grid, candidate):
            yield candidate


def line_of_sight(grid, start, goal):
    """检查两个体素中心的连线，触及障碍体素的边或角也算碰撞。"""
    if not voxel_is_free(grid, start) or not voxel_is_free(grid, goal):
        return False

    delta = tuple(end - begin for begin, end in zip(start, goal))
    direction = tuple(1 if offset > 0 else -1 for offset in delta)
    # 沿线段从 t=0 到 t=1 遍历。第一道体素边界距中心半格，
    # 后续边界间距一整格，用分数精确识别同时跨越多轴边界的情况。
    interval = {axis: Fraction(1, abs(offset)) for axis, offset in enumerate(delta) if offset}
    next_crossing = {axis: spacing / 2 for axis, spacing in interval.items()}
    current = start

    while current != goal:
        crossing = min(next_crossing.values())
        axes = [axis for axis, time in next_crossing.items() if time == crossing]
        # 同时跨两个面时，线段触到一条体素边。跨三个面时触到一个格角。
        # 检查各轴组合，可覆盖此处接触的全部体素，包括只擦到边或角的体素。
        for size in range(1, len(axes) + 1):
            for moved in combinations(axes, size):
                touched = tuple(
                    value + direction[axis] if axis in moved else value
                    for axis, value in enumerate(current)
                )
                if not voxel_is_free(grid, touched):
                    return False

        current = tuple(
            value + direction[axis] if axis in axes else value
            for axis, value in enumerate(current)
        )
        for axis in axes:
            next_crossing[axis] += interval[axis]

    return True


def search(grid, start, goal):
    """返回路径和节点的展开顺序。"""
    order = count()
    frontier = [(dist(start, goal), next(order), start)]
    best_cost = {start: 0.0}
    parent = {start: start}
    closed = set()
    expanded = []

    while frontier:
        _, _, current = heappop(frontier)
        if current in closed:
            continue
        closed.add(current)
        expanded.append(current)

        if current == goal:
            path = [goal]
            while path[-1] != start:
                path.append(parent[path[-1]])
            return path[::-1], expanded

        for cell in voxel_neighbors(grid, current):
            if cell in closed:
                continue
            # 能从当前格子的父节点直达邻居时，直接用直线连接。
            # 否则沿当前格子到邻居走一步，此步由邻接规则保证可通行。
            previous = parent[current]
            if not line_of_sight(grid, previous, cell):
                previous = current
            cost = best_cost[previous] + dist(previous, cell)
            if cost < best_cost.get(cell, inf):
                best_cost[cell] = cost
                parent[cell] = previous
                # 允许斜线后使用欧氏距离估计剩余长度。
                heappush(frontier, (cost + dist(cell, goal), next(order), cell))

    return None, expanded


def show_search(output):
    import matplotlib

    if output:
        matplotlib.use("Agg")

    import numpy as np
    from matplotlib import pyplot as plt
    from matplotlib.animation import FuncAnimation, PillowWriter
    from matplotlib.patches import Patch

    path, expanded = search(EXAMPLE_GRID, START, GOAL)
    # Matplotlib 的体素掩膜按 (x, y, z) 排列，因此交换原数组的 x、z 轴。
    occupied = np.array([[list(row) for row in layer] for layer in EXAMPLE_GRID]).transpose(2, 1, 0) == "#"
    size_x, size_y, size_z = occupied.shape
    # 体素角点比整数中心偏移半格，使节点和路径落在单元中心。
    corners = np.indices(tuple(size + 1 for size in occupied.shape)) - 0.5

    fig = plt.figure(figsize=(7.2, 5.6), layout="constrained")
    ax = fig.add_subplot(projection="3d")
    ax.voxels(*corners, occupied, facecolors="#708695", edgecolors="#324653", alpha=0.52)
    ax.set(
        xlabel="X", ylabel="Y", zlabel="Z",
        xlim=(-0.5, size_x - 0.5), ylim=(-0.5, size_y - 0.5), zlim=(-0.5, size_z - 0.5),
        xticks=range(size_x), yticks=range(size_y), zticks=range(size_z),
    )
    ax.set_box_aspect(occupied.shape)
    ax.view_init(elev=28, azim=-62)
    visited, = ax.plot([], [], [], ".", color="#0891b2", markersize=7, label="Expanded")
    route, = ax.plot([], [], [], "-", color="#ea580c", linewidth=3, label="Any-angle path")
    for point, label, color, marker in [
        (START, "Start", "#15803d", "o"),
        (GOAL, "Goal", "#7e22ce", "D"),
    ]:
        ax.plot(*([value] for value in point), marker=marker, color=color, label=label)
    handles, _ = ax.get_legend_handles_labels()
    ax.legend(handles=[Patch(facecolor="#708695", alpha=0.52, label="Obstacle"), *handles],
              loc="lower center", ncols=3)

    def draw_frame(frame):
        # 最后一帧保留完整的展开轨迹，并叠加沿体素中心连成的折线。
        visible = expanded[:frame]
        visited.set_data_3d(*(zip(*visible) if visible else ([], [], [])))
        finished = frame > len(expanded)
        if finished and path is not None:
            route.set_data_3d(*zip(*path))
            length = sum(dist(a, b) for a, b in zip(path, path[1:]))
            status = f"path length: {length:.2f} grid units"
        else:
            route.set_data_3d([], [], [])
            status = "no route" if finished else f"{len(visible)} / {len(expanded)} expanded"
        ax.set_title(f"3D Theta* | {status}", loc="left")

    frames = [*range(len(expanded) + 1), *([len(expanded) + 1] * 8)]
    animation = FuncAnimation(fig, draw_frame, frames=frames, interval=160, repeat=False)
    if output:
        animation.save(output, writer=PillowWriter(fps=6))
        plt.close(fig)
    else:
        plt.show()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--save", type=Path, metavar="OUTPUT.gif", help="Export a GIF.")
    args = parser.parse_args()
    show_search(args.save)


if __name__ == "__main__":
    main()
