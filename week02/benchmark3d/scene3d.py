"""第 2 周扩展：三维体素基准场景与精确三维 AABB 碰撞检测。

沿用第 1 周三维脚本（``week01/astar3d``、``week01/theta_star3d``）的坐标约定：
- 节点坐标写作 ``(x, y, z)``，表示体素中心。
- 地图数据按 ``grid[z][y][x]`` 存放：``z`` 为高程层，``y`` 为行，``x`` 为列。
- 每个障碍体素 ``(ox, oy, oz)`` 占据闭立方体
  ``[ox - 0.5, ox + 0.5] × [oy - 0.5, oy + 0.5] × [oz - 0.5, oz + 0.5]``。
- 分辨率 ``RESOLUTION = 1.0`` 米/体素。

本模块仅使用 Python 标准库，确保 3D RRT* 与第 1 周的 3D A*、3D Theta* 共享完全
一致的三维障碍边界与拒擦棱/角碰撞判定。
"""

from functools import lru_cache
from math import dist


Point3D = tuple[float, float, float]
Grid3D = tuple[tuple[str, ...], ...]

RESOLUTION: float = 1.0
START_3D: tuple[int, int, int] = (1, 2, 1)
GOAL_3D: tuple[int, int, int] = (12, 7, 1)


def _build_scene_3d() -> Grid3D:
    """构建 14×10×7 的三维山脊 + 高塔 + 坡地障碍场景。"""
    size_x, size_y, size_z = 14, 10, 7
    voxels = [
        [["." for _ in range(size_x)] for _ in range(size_y)]
        for _ in range(size_z)
    ]

    # 1. 中段横贯山脊挡墙（底部三层 z=0..2 全宽封堵，y=0..5 抬高至 z=3 形成鞍部）
    for x in range(4, 6):
        for y in range(size_y):
            for z in range(0, 3):
                voxels[z][y][x] = "#"
            if y <= 5:
                voxels[3][y][x] = "#"

    # 2. 偏右高耸立柱/集电塔（z=0..5），迫使越墙后在空中水平绕柱
    for x in range(8, 10):
        for y in range(4, 8):
            for z in range(0, 6):
                voxels[z][y][x] = "#"

    # 3. 前侧低矮台地障碍（z=0..2），形成立体峡谷通道
    for x in range(9, 12):
        for y in range(0, 3):
            for z in range(0, 3):
                voxels[z][y][x] = "#"

    return tuple(
        tuple("".join(row) for row in layer)
        for layer in voxels
    )


SCENE_3D: Grid3D = _build_scene_3d()


def scene_shape(grid: Grid3D) -> tuple[int, int, int]:
    """返回三维体素地图尺寸 (size_x, size_y, size_z)。"""
    size_z = len(grid)
    size_y = len(grid[0]) if size_z else 0
    size_x = len(grid[0][0]) if size_y else 0
    return (size_x, size_y, size_z)


@lru_cache(maxsize=32)
def extract_voxels(grid: Grid3D) -> tuple[tuple[int, int, int], ...]:
    """提取全部障碍体素的 (x, y, z) 中心坐标。"""
    return tuple(
        (x, y, z)
        for z, layer in enumerate(grid)
        for y, row in enumerate(layer)
        for x, cell in enumerate(row)
        if cell == "#"
    )


def point_in_bounds_3d(point: Point3D, grid: Grid3D) -> bool:
    """判断连续三维点是否落在 [-0.5, size-0.5] 地图包围盒内。"""
    size_x, size_y, size_z = scene_shape(grid)
    if size_x == 0 or size_y == 0 or size_z == 0:
        return False
    x, y, z = point
    return (
        -0.5 <= x <= size_x - 0.5
        and -0.5 <= y <= size_y - 0.5
        and -0.5 <= z <= size_z - 0.5
    )


def point_is_free_3d(point: Point3D, grid: Grid3D) -> bool:
    """判断连续三维点是否严格在地图内且未落入任何障碍体素（含表面/棱/角）。"""
    if not point_in_bounds_3d(point, grid):
        return False
    x, y, z = point
    for ox, oy, oz in extract_voxels(grid):
        if (
            ox - 0.5 <= x <= ox + 0.5
            and oy - 0.5 <= y <= oy + 0.5
            and oz - 0.5 <= z <= oz + 0.5
        ):
            return False
    return True


def _segment_intersects_voxel(
    a: Point3D, b: Point3D, ox: int, oy: int, oz: int
) -> bool:
    """三维 Liang-Barsky 判交：线段与闭立方体相交（含触及面、棱、角）返回 True。"""
    t_min = 0.0
    t_max = 1.0
    for origin, end, center in (
        (a[0], b[0], ox),
        (a[1], b[1], oy),
        (a[2], b[2], oz),
    ):
        delta = end - origin
        low = center - 0.5
        high = center + 0.5
        if delta == 0.0:
            if origin < low or origin > high:
                return False
        else:
            t1 = (low - origin) / delta
            t2 = (high - origin) / delta
            if t1 > t2:
                t1, t2 = t2, t1
            if t1 > t_min:
                t_min = t1
            if t2 < t_max:
                t_max = t2
            if t_min > t_max:
                return False
    return True


def segment_is_free_3d(a: Point3D, b: Point3D, grid: Grid3D) -> bool:
    """判断三维线段 a->b 全程是否无越界且未触及任何障碍体素（含面、棱、角）。"""
    if not point_in_bounds_3d(a, grid) or not point_in_bounds_3d(b, grid):
        return False

    x_min, x_max = (a[0], b[0]) if a[0] <= b[0] else (b[0], a[0])
    y_min, y_max = (a[1], b[1]) if a[1] <= b[1] else (b[1], a[1])
    z_min, z_max = (a[2], b[2]) if a[2] <= b[2] else (b[2], a[2])

    for ox, oy, oz in extract_voxels(grid):
        if (
            x_max < ox - 0.5
            or x_min > ox + 0.5
            or y_max < oy - 0.5
            or y_min > oy + 0.5
            or z_max < oz - 0.5
            or z_min > oz + 0.5
        ):
            continue
        if _segment_intersects_voxel(a, b, ox, oy, oz):
            return False
    return True


def path_length_3d(
    path: list[Point3D] | tuple[Point3D, ...], resolution: float = RESOLUTION
) -> float:
    """计算三维折线路径的欧氏总航程（米）。"""
    if len(path) < 2:
        return 0.0
    return sum(dist(p, q) for p, q in zip(path, path[1:])) * resolution


def total_climb_3d(
    path: list[Point3D] | tuple[Point3D, ...], resolution: float = RESOLUTION
) -> float:
    """计算三维路径的累计正向爬升高度（米，仅统计 dz > 0 的爬升段）。"""
    if len(path) < 2:
        return 0.0
    return sum(max(0.0, q[2] - p[2]) for p, q in zip(path, path[1:])) * resolution
