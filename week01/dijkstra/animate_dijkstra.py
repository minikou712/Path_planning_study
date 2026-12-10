"""Dijkstra 在四邻接栅格上按累计代价寻找最短路径。

地图坐标为 (行, 列)，上下左右相邻的可通行格子构成一条代价为 1 的边。
优先队列按起点到候选格子的累计代价 g 排序。弹出代价最小的格子后，
用 g + 1 更新邻居。只有新代价更低时，才重新入堆并改写邻居的父节点。

由于每条边的代价非负，一条仍未展开的路径无法改进当前弹出的最小代价。
终点出堆时即可回溯最短路径。当前地图的边代价相同，因此搜索按步数
逐层向外展开。动画先展示这些展开节点，再绘出最终路径。

在项目根目录运行 python -m week01.dijkstra.animate_dijkstra。
也可直接运行本文件，使用 --save result.gif 导出动画。
"""


import argparse
from heapq import heappop, heappush
from itertools import count
from pathlib import Path


EXAMPLE_GRID = (
    "S.#..",
    ".#...",
    ".#.#G",
    ".....",
)
START = (0, 0)
GOAL = (2, 4)


def neighbors(
    grid: tuple[str, ...], point: tuple[int, int]
) -> list[tuple[int, int]]:
    """Return traversable cardinal neighbors in row-column coordinates."""
    row, col = point
    candidates = [(row - 1, col), (row + 1, col), (row, col - 1), (row, col + 1)]
    reachable = []
    for next_row, next_col in candidates:
        if 0 <= next_row < len(grid) and 0 <= next_col < len(grid[next_row]):
            if grid[next_row][next_col] != "#":
                reachable.append((next_row, next_col))
    return reachable


def search(grid, start, goal):
    """返回路径和节点的展开顺序。"""
    # frontier 按累计代价 g 排序。顺序号用于打破相同代价的平局。
    order = count()
    frontier = [(0, next(order), start)]

    # best_cost 保存目前已知从起点到每个格子的最小实际步数 g。
    best_cost = {start: 0}

    # parent 记住每个格子是从哪里走来的，找到终点后用它倒着还原路径。
    parent = {}
    expanded = []

    while frontier:
        cost, _, current = heappop(frontier)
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
        for cell in neighbors(grid, current):
            # 只在第一次到达或找到更短路线时更新记录。
            if next_cost < best_cost.get(cell, float("inf")):
                best_cost[cell] = next_cost
                parent[cell] = current
                heappush(frontier, (next_cost, next(order), cell))

    # 队列耗尽仍未遇到终点，表示所有可达格子都已检查，但没有可行路线。
    return None, expanded


def show_search(output):
    import matplotlib

    if output:
        # 保存文件时使用无界面后端，适合没有图形窗口的环境。
        matplotlib.use("Agg")

    from matplotlib import pyplot as plt
    from matplotlib.animation import FuncAnimation, PillowWriter
    from matplotlib.colors import ListedColormap
    from matplotlib.ticker import MultipleLocator

    # 先完成搜索，动画随后按 expanded 的顺序逐格显示搜索过程。
    grid = EXAMPLE_GRID
    path, expanded = search(grid, START, GOAL)
    rows, cols = len(grid), len(grid[0])
    # imshow 用数字矩阵上色：0 表示可通行格子，1 表示障碍。
    obstacles = [[int(cell == "#") for cell in row] for row in grid]
    fig, ax = plt.subplots(figsize=(6.4, 5.6), layout="constrained")
    ax.imshow(obstacles, cmap=ListedColormap(["#f7fafc", "#263642"]), vmin=0, vmax=1)
    ax.set(xticks=range(cols), yticks=range(rows), xlabel="Column", ylabel="Row")
    ax.xaxis.set_minor_locator(MultipleLocator(1, offset=0.5))
    ax.yaxis.set_minor_locator(MultipleLocator(1, offset=0.5))
    ax.grid(which="minor", color="#c4ced6", linewidth=1)
    ax.tick_params(which="minor", bottom=False, left=False)

    # 这两个图形对象先创建为空；每一帧只更新它们显示的数据。
    visited, = ax.plot([], [], ".", color="#0891b2", markersize=18, label="Expanded")
    route, = ax.plot([], [], color="#f97316", linewidth=3, label="Shortest path")
    for (row, col), label, color, marker in [
        (START, "Start", "#15803d", "o"),
        (GOAL, "Goal", "#7e22ce", "D"),
    ]:
        ax.plot(col, row, marker=marker, color=color, markersize=9, zorder=4, label=label)
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.13), ncols=4, frameon=False)

    def draw_frame(frame):
        # 当前帧显示已经展开的前 frame 个格子。
        visible = expanded[:frame]
        # 栅格使用 (行, 列)，绘图使用 (x, y)，所以列对应 x，行对应 y。
        visited.set_data([col for row, col in visible], [row for row, col in visible])
        # 搜索格子全部显示完之后，再额外留一帧画出最终路径或「无路可走」。
        finished = frame > len(expanded)
        if finished and path is not None:
            route.set_data([col for row, col in path], [row for row, col in path])
            status = f"shortest path: {len(path) - 1} steps"
            ax.set_title(f"Dijkstra search | {status}", loc="left")
        else:
            route.set_data([], [])
            status = "no route" if finished else f"{len(visible)} / {len(expanded)} expanded"
            ax.set_title(f"Dijkstra search | {status}", loc="left")

    # 从空白帧开始逐格展示；最后重复停留几帧，方便看清最终结果。
    frames = [0, *range(1, len(expanded) + 1), *([len(expanded) + 1] * 6)]
    animation = FuncAnimation(fig, draw_frame, frames=frames, interval=220, repeat=False)
    if output:
        animation.save(output, writer=PillowWriter(fps=5))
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
