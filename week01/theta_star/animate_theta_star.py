"""二维 Basic Theta* 在栅格搜索中生成任意角度的折线路径。

以格子中心为节点。四邻接负责产生候选邻居。更新邻居时，先检查当前格子的
父节点能否直线到达该邻居。若可见，邻居可直接继承这个父节点；若被遮挡，
则尝试经当前格子前进。每段长度和到终点的启发值都采用欧氏距离。

视线检查按顺序遍历线段触及的格子。恰好过格角时，同时检查两侧相接的格子，
这样线路碰到障碍边界也视为碰撞。终点出堆后沿父节点回溯得到航点，
相邻航点可以跨越多个格子。Basic Theta* 搜索得到可行路径，通常能减少
转折和长度，但不保证连续空间中的全局最短路径。

在项目根目录运行 python -m week01.theta_star.animate_theta_star。
也可直接运行本文件，使用 --save result.gif 导出动画。
"""


import argparse
from heapq import heappop, heappush
from itertools import count
from math import dist, inf
from pathlib import Path


DEMO_GRID = (
    "S.#..",
    ".#...",
    ".#..G",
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


def line_of_sight(grid, start, goal):
    """检查格子中心之间的线段，触及障碍物边界也视为碰撞。"""
    def is_free(row, col):
        return 0 <= row < len(grid) and 0 <= col < len(grid[row]) and grid[row][col] != "#"

    row, col = start
    goal_row, goal_col = goal
    row_count, col_count = abs(goal_row - row), abs(goal_col - col)
    step_row = 1 if goal_row > row else -1
    step_col = 1 if goal_col > col else -1
    crossed_rows = crossed_cols = 0
    if not is_free(row, col):
        return False

    while (row, col) != goal:
        # 起点在格子中心，第一条边界相距半格。交叉相乘对比过线时刻，
        # 以整数算术识别恰好经过格角的情况。
        row_crossing = (2 * crossed_rows + 1) * col_count
        col_crossing = (2 * crossed_cols + 1) * row_count
        if row_crossing == col_crossing:
            # 穿过格角时也检查两侧相接的格子，防止路径擦过障碍角。
            if not (is_free(row + step_row, col) and is_free(row, col + step_col)):
                return False
        if row_crossing <= col_crossing:
            row += step_row
            crossed_rows += 1
        if col_crossing <= row_crossing:
            col += step_col
            crossed_cols += 1
        if not is_free(row, col):
            return False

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

        for cell in neighbors(grid, current):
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
        # 保存文件时使用无界面后端，适合没有图形窗口的环境。
        matplotlib.use("Agg")

    from matplotlib import pyplot as plt
    from matplotlib.animation import FuncAnimation, PillowWriter
    from matplotlib.colors import ListedColormap
    from matplotlib.ticker import MultipleLocator

    # 先完成搜索，动画随后按 expanded 的顺序逐格显示搜索过程。
    grid = DEMO_GRID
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
    route, = ax.plot([], [], color="#f97316", linewidth=3, label="Any-angle path")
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
            length = sum(dist(a, b) for a, b in zip(path, path[1:]))
            status = f"path length: {length:.2f} grid units"
            ax.set_title(f"Theta* search | {status}", loc="left")
        else:
            route.set_data([], [])
            status = "no route" if finished else f"{len(visible)} / {len(expanded)} expanded"
            ax.set_title(f"Theta* search | {status}", loc="left")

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
