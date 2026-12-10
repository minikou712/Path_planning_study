"""三维 A* 寻路演示：在体素（立体小方格）地图中寻找最短路线。

可以把地图想象成一叠由小方格组成的楼层。每个小方格是一个搜索节点：
空格可以通行，``#`` 是障碍。机器人每次只能沿一个坐标轴移动一格，
也就是向前、向后、向左、向右、向上或向下；不能斜着穿过角落。

A* 会同时考虑「已经走了多远」和「到终点至少还要走多远」：

* g：从起点到当前体素已经走过的步数。
* h：从当前体素到终点的估计步数。
* f = g + h：搜索优先级；优先检查 f 较小的候选体素。

因为每步只能改变 x、y、z 中的一个坐标，本例用三维曼哈顿距离估算 h：
``|x差| + |y差| + |z差|``。它忽略障碍，因而不会把剩余距离估得比实际更长。
在每步代价相同、移动规则如上的情况下，这种估计能引导搜索，同时保留最短路结果。

每发现一条代价更低的路线，就更新候选体素的 g 和父节点。终点从堆中
弹出后，沿父节点逆序追溯，再反转得到从起点到终点的体素路径。

坐标写作 ``(x, y, z)``，但地图数据按 ``grid[z][y][x]`` 存放：
z 选择楼层，y 选择楼层中的行，x 选择行中的列。绘图时也按 x、y、z
显示体素和路径。示例地图在部分楼层的中间 x 位置有墙，因此路线需要
改变 z（楼层）绕过障碍。

在项目根目录运行 python -m week01.astar3d.animate_astar3d。
也可直接运行本文件，使用 --save result.gif 导出动画。
"""


import argparse
from heapq import heappop, heappush
from itertools import count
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


def search(grid, start, goal):
    """返回路径和节点的展开顺序。"""

    def heuristic(cell):
        # 每步只改变一个坐标，因此坐标差之和是剩余步数的下界。
        return sum(abs(a - b) for a, b in zip(cell, goal))

    # frontier 是待检查格子的优先队列，元素按 (f, 顺序号, g, 坐标) 排列。
    # 顺序号用于打破 f 相同时的平局，也避免队列拿坐标参与比较。
    order = count()
    frontier = [(heuristic(start), next(order), 0, start)]

    # best_cost 保存目前已知从起点到每个格子的最小实际步数 g。
    best_cost = {start: 0}

    # parent 记住每个格子是从哪里走来的，找到终点后用它倒着还原路径。
    parent = {}
    expanded = []

    while frontier:
        _, _, cost, current = heappop(frontier)
        # 同一格子可能因发现更短路线而再次入队。
        # 若队列里取出的 g 已不是最新最优值，这条旧记录就跳过。
        if cost != best_cost[current]:
            continue

        # 「展开」表示正式检查这个格子，并尝试从它继续向外走。
        expanded.append(current)
        if current == goal:
            # 终点从堆中弹出时，其路径代价才确定为最优。
            # 沿 parent 从终点回到起点；反转后就是正向路线。
            path = [goal]
            while path[-1] != start:
                path.append(parent[path[-1]])
            return path[::-1], expanded

        # 每次移动代价为 1，因此相邻格子的候选 g 比当前值多 1。
        next_cost = cost + 1
        for cell in voxel_neighbors(grid, current):
            # 只在第一次到达或找到更短路线时更新记录。
            if next_cost < best_cost.get(cell, float("inf")):
                best_cost[cell] = next_cost
                parent[cell] = current
                # 队列优先级 f = g + h：真实已走步数 + 到终点的估计步数。
                priority = next_cost + heuristic(cell)
                heappush(frontier, (priority, next(order), next_cost, cell))

    # 队列耗尽仍未遇到终点，表示所有可达格子都已检查，但没有可行路线。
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
    route, = ax.plot([], [], [], "-", color="#ea580c", linewidth=3, label="Shortest path")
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
            status = f"shortest path: {len(path) - 1} steps"
        else:
            route.set_data_3d([], [], [])
            status = "no route" if finished else f"{len(visible)} / {len(expanded)} expanded"
        ax.set_title(f"3D A* | {status}", loc="left")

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
