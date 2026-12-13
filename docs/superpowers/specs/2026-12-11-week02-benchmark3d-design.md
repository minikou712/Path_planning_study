# 第 2 周扩展：3D 三算法对照（3D A* / 3D Theta* / 3D RRT*）与立体可视化设计

## 1. 意图与目标
扩展第 2 周的二维对照实验至三维体素空间，在同一立体障碍场景下复用 `week01` 的 **3D A\*** 和 **3D Theta\***，新增纯标准库 **3D RRT\***，输出三维定量对照指标、高清 Matplotlib 3D 静态对比图、3D RRT\* 树生长动画 GIF 以及可 360° 拖拽旋转的 Plotly 3D 交互 HTML。

## 2. 约束与几何口径
- 核心代码与单元测试仅依赖 Python 标准库，默认 Python 3.12 直接跑通 `unittest`。
- `week01` 保持只读；直接复用 `week01.astar3d.animate_astar3d.search` 和 `week01.theta_star3d.animate_theta_star3d.search`。
- 坐标系沿用 `week01` 三维约定：节点坐标 `(x, y, z)`，地图存储为 `grid[z][y][x]`（`tuple[tuple[str, ...], ...]`），分辨率 `RESOLUTION = 1.0 m/体素`，每个障碍体素 `(ox, oy, oz)` 占据闭立方体 `[ox-0.5, ox+0.5] × [oy-0.5, oy+0.5] × [oz-0.5, oz+0.5]`。

## 3. 架构方案（已确认）
- **选定方案**：在 `week02/benchmark3d/` 下构建 `scene3d.py`、`rrt_star3d.py`、`compare_3d.py`、`test_benchmark3d.py`，直接复用 `week01` 的 3D A\* 与 3D Theta\*。
- **放弃方案**：不复制重写 3D A\*/Theta\*（避免口径漂移）；本期不用连续 DEM 网格（与 `week01` 的 `grid[z][y][x]` 接口不兼容，留待第 4–5 周）。

## 4. 模块划分与产物
- `week02/benchmark3d/scene3d.py`：`14 × 10 × 7` 三维体素基准场景（起伏山脊 + 中段挡墙 + 局部立柱/高空横梁障碍），起点 `(1, 2, 1)`，终点 `(12, 7, 1)`；提供 3D 点/线段-AABB 精确碰撞（三维 Liang–Barsky）与路径三维总长、总爬升量计算。
- `week02/benchmark3d/rrt_star3d.py`：纯标准库 3D RRT\*（独立 `random.Random(seed)`、球形邻域选父、局部重连 + BFS 子树代价传播）与 Matplotlib 3D 树生长动图（导出 `week02/outputs/rrt_star3d.gif`）。
- `week02/benchmark3d/compare_3d.py`：10 组固定随机种子（`0..9`）对比 3D A\* / 3D Theta\* / 3D RRT\* 的成功率、三维航程、总爬升与 `time.perf_counter()` 纯搜索耗时；导出 `week02/outputs/benchmark_3d_comparison.png`（四宫格 3D 静态对比图）与 `week02/outputs/benchmark_3d_interactive.html`（Plotly 3D 可旋转交互网页）。
- `week02/benchmark3d/test_benchmark3d.py`：零第三方依赖单元测试，验证 3D AABB 棱/角碰撞与 `week01` 3D `line_of_sight` 口径对齐、3D RRT\* 重连子树代价传播、确定性种子及三算法基准报告。
