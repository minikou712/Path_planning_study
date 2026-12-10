# 第 2 周：采样规划（RRT*）、三算法对照与样条轨迹平滑设计文档

## 1. 意图与目标

本设计覆盖 [PLAN.md](../../../PLAN.md) 中「第 2 周 · 采样规划与轨迹平滑」的核心任务与验收要求：

1. **手写 2D RRT\***：清晰实现并可视化采样（sampling）、扩展（steering）、邻域选父（choose parent）和重连（rewiring）四个关键步骤。
2. **三算法固定地图同场对比**：在统一 2D 基准地图和固定随机种子下，对比 `week01` 已实现的 **A\***、**Theta\*** 与本期 **RRT\*** 的成功率、路径长度和求解耗时。
3. **连续样条平滑与净空检测**：用纯 Python 标准库实现**自然三次样条**与**三次 B 样条**平滑，并对平滑后的连续曲线做严格的碰撞与安全净空检测（同时展示样条切角/过冲风险及净空剖面）。
4. **形象化双重演示**：
   - 仓库内延续 `week01` 风格，提供可直接运行并导出 PNG/GIF 的 Matplotlib 脚本；
   - 交付完成后在对话内提供可交互的动态可视化演示（单步/播放观察 RRT\* 选父重连，交互调节观察样条平滑与净空变化）。

### 非目标（Non-goals）
- 本期不包含第 2 周标注的进阶内容（APF 局部极小值、Minimum Snap），留待核心验收完成后按需单开模块。
- 本期不扩展至 3D RRT\* 或三维山地场景（第 4–5 周任务）。
- 核心算法与单元测试不引入任何第三方库（`numpy`/`matplotlib`/`scipy` 仅在绘图函数内延迟导入）。

### 反目标（Anti-goals）
- 避免各算法使用不同的障碍物边界口径（例如 A\*/Theta\* 按格中心 `±0.5`，而 RRT\* 或净空检测按左上角 `[0, 1]`，导致对比失真）。
- 避免将动画记录、绘图或文件 I/O 混入求解耗时统计。
- 避免仅对稀疏离散点做碰撞检查而漏检障碍物尖角。

---

## 2. 约束条件

- **Python 环境**：
  - 默认 `python`（MSYS2 Python 3.12.11）仅含标准库，所有核心模块与 `unittest` 必须在 `python -B -m unittest ...` 下零依赖通过。
  - `D:\environment\anaconda3\python.exe`（Python 3.13）已安装 `numpy`、`matplotlib`、`PIL`、`scipy`，用于运行动画/静态图导出脚本。
- **复用 `week01`**：三算法对照直接导入 `week01.astar.animate_astar.search` 与 `week01.theta_star.animate_theta_star.search`，不修改 `week01` 现有代码。
- **坐标系一致性**：沿用 `week01` 二维栅格约定——地图为 `tuple[str, ...]`，索引为 `grid[row][col]`，整数 `(row, col)` 为格子中心；每个障碍格 `(r, c)` 占据闭正方形 `[r - 0.5, r + 0.5] × [c - 0.5, c + 0.5]`。地图分辨率 `RESOLUTION = 1.0` 米/格。

---

## 3. 架构方案对比与选定

考虑过两种架构：

| 方案 | 说明 | 权衡 |
| --- | --- | --- |
| **方式 A：共享基准地图 + 独立子模块 + 纯标准库核心（已选定）** | `week02/benchmark_map.py` 统一定义 20×20 基准地图、障碍几何与精确净空检测；`rrt_star/`、`smoothing/`、`benchmark/` 各自负责规划、平滑、对照及可视化与单测。 | 保证三算法和净空检测的几何口径完全一致；延续 `week01` 纯标准库核心风格，默认 Python 3.12 可跑通全部测试。代价是子模块依赖 `week02/benchmark_map.py`。 |
| **方式 B：严格单文件自包含 + SciPy 样条** | 每个脚本各自复制地图与碰撞函数，样条直接调 `scipy.interpolate`。 | 单文件无内部导入，但极易出现障碍边界偏差，且默认 Python 3.12 无法执行平滑单测。 |

用户已确认采用 **方式 A**。

---

## 4. 模块与数据设计

### 4.1 目录结构

```text
week02/
├── __init__.py
├── benchmark_map.py          # 统一 20×20 基准地图、精确线段-AABB 碰撞与净空计算
├── test_benchmark_map.py
├── rrt_star/
│   ├── __init__.py
│   ├── animate_rrt_star.py   # 2D RRT* 核心、事件记录与 Matplotlib 树生长动画
│   └── test_rrt_star.py
├── smoothing/
│   ├── __init__.py
│   ├── smooth_path.py        # 自然三次样条、三次 B 样条、连续曲线净空检查与对比图
│   └── test_smoothing.py
└── benchmark/
    ├── __init__.py
    ├── compare_planners.py   # A* / Theta* / RRT* 固定地图多随机种子对照与可视化
    └── test_benchmark.py
    # 运行输出目录（由脚本按需生成，保留交付产物）
    outputs/
    ├── rrt_star.gif
    ├── smoothing_clearance.png
    └── benchmark_comparison.png
```

> **设计决策说明（可按需调整）**：
> - **产物留存位置**：为满足第 2 周「提供原路径和平滑曲线图及碰撞检查结果」的验收要求，运行脚本后将三份核心可视化产物统一保留在 `week02/outputs/` 目录中，并在 `PLAN.md` 中记录命令与数据结果（若更希望保持仓库无图片文件、像 `week01` 一样仅保留脚本，可在审批时告知）。
> - **交互式演示形态**：两个交互式 HTML 演示以**对话内联交互组件**形式在代码验证通过后直接呈现（不在 `week02/` 中额外混入前端工程文件），内嵌基准地图与真实 RRT\* 轨迹数据，并在组件内实现与 Python 同口径的样条与 AABB 净空实时计算，方便直接拖动/调节观察。

### 4.2 统一基准地图与几何净空（`week02/benchmark_map.py`）

- **地图规格**：`20 × 20` 字符栅格，分辨率 `RESOLUTION = 1.0` m/格（物理尺寸 `20 m × 20 m`），起点 `START = (1, 1)`，终点 `GOAL = (18, 18)`。
- **障碍布局**：布置 3～4 块交错的矩形障碍区（模拟光伏阵列/建筑遮挡），保留宽度 3～4 格的可通行通道和典型绕角结构，满足：
  - A\*（四邻接）存在明显阶梯绕行；
  - Theta\* 能拉出多段清晰斜线；
  - RRT\* 在固定迭代预算内高成功率收敛，并能观察到明显的选父与重连降本；
  - 绕角处对样条平滑具有挑战性，便于观察过冲/净空差异。
- **精确几何函数**（全部纯标准库实现，支持任意浮点坐标 `(row, col)`）：
  - `extract_obstacles(grid) -> tuple[tuple[int, int], ...]`：缓存障碍格坐标列表。
  - `point_clearance(point, grid, resolution=RESOLUTION) -> float`：计算连续点到最近障碍格 AABB `[r-0.5, r+0.5] × [c-0.5, c+0.5]` 的欧氏距离（米）；若越出地图外框 `[-0.5, rows-0.5] × [-0.5, cols-0.5]` 或落入障碍内部，返回 `<= 0.0`（障碍内部为负渗透深度，边界为 `0.0`）。
  - `segment_clearance(a, b, grid, resolution=RESOLUTION) -> float`：精确计算线段 `a->b` 到所有障碍格 AABB（及越界判断）的最小欧氏距离（米）：若线段与任一障碍 AABB 相交（Liang–Barsky 判交）或端点越界，返回 `<= 0.0`；否则取端点到 AABB 距离与 AABB 四角到线段距离的最小值。
  - `segment_is_free(a, b, grid, clearance_margin=0.0, resolution=RESOLUTION) -> bool`：判定 `segment_clearance(a, b, grid, resolution) > clearance_margin`（当 `clearance_margin == 0.0` 时严格拒绝触碰障碍边界/格角，与 `week01` Theta\* 保持一致）。
  - `path_length(path, resolution=RESOLUTION) -> float`：折线欧氏总长（米）。

### 4.3 2D RRT\*（`week02/rrt_star/animate_rrt_star.py`）

- **核心接口**：
  ```python
  search(
      grid,
      start,
      goal,
      *,
      max_iter=1200,
      step_size=1.5,
      goal_sample_rate=0.10,
      goal_tolerance=1.5,
      rewire_radius=3.5,
      clearance_margin=0.0,
      seed=42,
      record_history=False,
  ) -> RRTStarResult
  ```
- **算法步骤**（每次迭代）：
  1. **采样（Sample）**：使用独立 `random.Random(seed)` 实例（不污染全局随机状态）。以 `goal_sample_rate` 概率直接采样 `goal`，否则在连续空间 `[-0.5, rows-0.5] × [-0.5, cols-0.5]`（或格心范围 `[0, rows-1] × [0, cols-1]`）均匀采样。此处采用 `[0, rows - 1] × [0, cols - 1]` 均匀采样，避免大量采样落在外边框半格死角。
  2. **最近邻与扩展（Nearest & Steer）**：找到树中欧氏距离最近的节点 `nearest`，沿方向截取最大步长 `step_size` 得到 `new_point`；检查 `segment_is_free(nearest, new_point)`，碰撞则跳过本次扩展。
  3. **邻域选父（Choose Parent）**：找出距离 `new_point` 不超过 `rewire_radius` 的所有树节点；在所有与 `new_point` 视线无碰撞的邻居中，选取使 `cost[cand] + dist(cand, new_point)` 最小的作为父节点。
  4. **重连（Rewire）**：对同一邻域内除新父节点外的每个节点 `nbr`，若 `cost[new] + dist(new, nbr) < cost[nbr]` 且线段无碰撞，则将 `parent[nbr]` 改指向 `new_idx`，并递归/BFS 向下传播更新 `nbr` 子树中所有后代的 `cost`（确保后续选父与路径代价始终准确）。
  5. **终点连接**：每当新节点距离 `goal <= goal_tolerance` 且到 `goal` 视线无碰撞时，更新最优终点连接候选（允许继续迭代重连以缩短最终路径）。
- **返回结构 `RRTStarResult`**：
  - `path`: `list[tuple[float, float]] | None`（首尾分别为 `start` 和 `goal`）
  - `cost`: `float | None`（网格单位，乘 `RESOLUTION` 为米）
  - `nodes`, `parents`, `costs`
  - `iterations_run`, `first_solution_iter`
  - `history`: 仅在 `record_history=True` 时记录关键事件（用于动画绘制采样点、扩展边、邻域圆、选父切换、重连高亮边及当前最优路径演进）。
- **可视化脚本**：支持 `python -B -m week02.rrt_star.animate_rrt_star [--seed 42] [--save rrt_star.gif]`，动态呈现树生长、重连瞬间高亮和右下/顶部实时迭代与路径长度变化。

### 4.4 样条平滑与连续曲线净空检测（`week02/smoothing/smooth_path.py`）

- **平滑算法（纯标准库）**：
  1. `natural_cubic_spline(waypoints, samples_per_segment=20)`：按弦长参数化 `t`，用追赶法（Thomas algorithm）求解自然边界条件（二阶导端值为 0）的三次样条，对 `row(t)` 和 `col(t)` 分别插值。必经过所有原始航点，便于直观展示急转角处的**过冲（overshoot）**现象。
  2. `clamped_cubic_bspline(waypoints, num_samples=240)`：采用 clamped 均匀节点向量（首尾节点重度为 `p+1 = 4`）的 Cox–de Boor 算法生成三次 B 样条（若航点数 `< 4`，自动降阶至 `degree = len(waypoints) - 1`）。首尾严格对齐起终点，具备凸包性、局部可控、无剧烈过冲。
  3. `safe_clamped_bspline(waypoints, grid, safety_margin=0.25, max_subdivisions=4)`：展示实用工程修复思路——若 B 样条存在净空不足的区段，对原始折线对应段加密中点控制点后重新生成 B 样条，直至满足安全净空或达到上限。
     - **几何口径说明（设计决策）**：因为中点加密 B 样条本质上向原始折线收敛，其最小净空上限受限于原始折线自身的最小净空。对于四邻接 **A\*** 路径（或带 `clearance_margin >= 0.35 m` 的 RRT\* 路径），原折线保证全程净空 `>= 0.50 m`（或 `>= 0.35 m`），因此加密 B 样条可严格恢复 `>= 0.25 m` 安全净空；对于 `0.0 m` 净空口径的原始 Theta\* 路径，若原折线局部已低于 `0.25 m`，`safe_clamped_bspline` 仍以 `safety_margin` 做统一报告并如实指出原始折线本身的净空瓶颈，不做强行外推畸变。
     - **平滑演示默认输入（设计决策）**：`smooth_path.py` 默认以基准地图上的 **A\* 路径**（自带 90° 拐角且原折线净空严格 `>= 0.50 m`）做主演示，同时在报告中附带对 **RRT\*（安全裕度 0.35 m）** 路径的平滑对比，清晰呈现「原折线安全 → 自然三次样条过冲碰撞/违约 → 普通三次 B 样条轻微切角 → 中点加密安全 B 样条全程满足 0.25 m 净空」的完整演进。
- **连续曲线净空检查**：
  - `check_curve_clearance(curve, grid, resolution=RESOLUTION, safety_margin=0.25) -> ClearanceReport`
  - 逐点计算 `point_clearance`，并逐微段计算 `segment_clearance(curve[i], curve[i+1])`，取两者较小值作为该段净空——既提供平滑曲线沿弧长的净空变化剖面，又确保不会因采样间隔漏掉障碍尖角。
  - 返回 `ClearanceReport`：包含 `is_collision_free`（`min_clearance > 0`）、`meets_safety_margin`（`min_clearance >= safety_margin`）、`min_clearance_m`、`worst_point`、`collision_indices`、`margin_violation_indices`、`arc_lengths`、`clearances`、`curve_length_m`。
- **可视化脚本**：支持 `python -B -m week02.smoothing.smooth_path [--save smoothing_clearance.png]`，输出双子图：
  - 左图：20×20 地图 + Theta\* 原折线 + 自然三次样条 + 三次 B 样条（及安全加密 B 样条），标注碰撞/净空不足点与最小净空圆；
  - 右图：各曲线「沿弧长距离 vs 到最近障碍净空（m）」对比剖面图，标出 `0 m` 碰撞线和 `0.25 m` 安全净空阈值线。

### 4.5 三算法固定地图对照实验（`week02/benchmark/compare_planners.py`）

- **对比对象**：
  - `A*`：`week01.astar.animate_astar.search`
  - `Theta*`：`week01.theta_star.animate_theta_star.search`
  - `RRT*`：`week02.rrt_star.animate_rrt_star.search`（`record_history=False`）
- **实验口径**：
  - 地图：`BENCHMARK_GRID`（`20 × 20`，分辨率 `1.0 m/格`，`START=(1, 1)`，`GOAL=(18, 18)`）；
  - 随机种子：`SEEDS = tuple(range(10))`（共 10 个固定种子 `0..9`）；
  - 计时口径：`time.perf_counter()` 仅包覆单次 `search(...)` 调用，不含地图构造、后处理、统计打印与绘图；确定性算法（A\*、Theta\*）同样执行 10 次并报告平均/中位耗时以平滑系统抖动；
  - 统计指标：成功率（`successes / total_runs`）、路径长度（均值 / 标准差 / 最小 / 最大，单位 `m`）、求解耗时（均值 / 中位 / 最小 / 最大，单位 `ms`）。
- **输出**：
  - 结构化控制台报告（含环境、地图维度、分辨率、种子列表、计时口径与指标表）；
  - 可选 `--save benchmark_comparison.png` 导出三算法并排路径图（RRT\* 子图叠加 10 个种子的全部路径并高亮最短路径）与柱状指标对比图。

---

## 5. 验收与验证策略

1. **单元测试**（使用默认 MSYS2 Python 3.12 零第三方依赖运行）：
   - `python -B -m unittest discover -s week02 -p "test_*.py" -v` 全部通过；
   - 同时回归 `python -B -m unittest discover -s week01 -p "test_*.py" -v` 确保零破坏。
   - 覆盖关键边界：精确线段-AABB 碰撞（过角、穿边、平行、越界）、RRT\* 可达/同起终点/全封堵不可达/重连确实更新子树代价/同种子可复现、三次样条插值精度、B 样条端点贴合与凸包安全加密、净空检测识别故意穿障曲线与安全曲线、基准对比返回完整指标结构。
2. **图像与动画产物验证**（使用 `D:\environment\anaconda3\python.exe` 生成并检查）：
   - 在 `week02/outputs/` 下生成 `rrt_star.gif`、`smoothing_clearance.png`、`benchmark_comparison.png`，人工检视图像无重叠/截断/报错，并将实际运行数据、地图参数与命令记录回 [PLAN.md](../../../PLAN.md) 第 2 周条目下。
3. **对话内交互演示**：
   - 在代码验证通过后，通过交互式 HTML 可视化组件提供：
     1. RRT\* 单步/自动播放演示（直观看到采样、扩展、邻域圈、选父、重连与代价收敛）；
     2. 样条平滑与连续净空交互演示（直观对比自然三次样条过冲碰撞与 B 样条安全平滑）。

---

## 6. 留给实现者决定的细节

- 20×20 基准地图中具体每一行障碍字符的微调（只需满足第 4.2 节的几何特征：通道宽 3～4 格、三种算法结果差异明显、自然三次样条在转角处可观察到净空下降或碰撞）。
- Matplotlib 配色、图例排版、GIF 帧率与抽帧步长（保证文件体积适中、视觉清晰）。
