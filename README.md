# Path_planning_study

光伏无人机路径规划 10 周学习与实战代码仓库，按「基础算法与仿真 → 山地光伏场与论文复现 → 真实地理数据与 DJI WPML 对接 → 预演与外场验证」推进。完整进度与验收记录见 [PLAN.md](PLAN.md)。

## 当前进度

- **第 1 周 · 二维/三维栅格与图搜索（已完成核心算法与测试）**
  - 二维四邻接基础栅格：[week01/grid.py](week01/grid.py)
  - 二维 Dijkstra：[week01/dijkstra/animate_dijkstra.py](week01/dijkstra/animate_dijkstra.py)
  - 二维 A\*：[week01/astar/animate_astar.py](week01/astar/animate_astar.py)
  - 二维 Basic Theta\*：[week01/theta_star/animate_theta_star.py](week01/theta_star/animate_theta_star.py)
  - 三维六邻接 A\*：[week01/astar3d/animate_astar3d.py](week01/astar3d/animate_astar3d.py)
  - 三维 Basic Theta\*：[week01/theta_star3d/animate_theta_star3d.py](week01/theta_star3d/animate_theta_star3d.py)
- **第 2 周 · 采样规划与轨迹平滑（已完成并通过验收）**
  - 统一 20×20 基准地图与精确线段-AABB 净空：[week02/benchmark_map.py](week02/benchmark_map.py)
  - 二维 RRT\*（采样、扩展、选父、重连与生长动画）：[week02/rrt_star/animate_rrt_star.py](week02/rrt_star/animate_rrt_star.py)
  - 纯标准库自然三次样条 / 三次 B 样条平滑与连续净空检查：[week02/smoothing/smooth_path.py](week02/smoothing/smooth_path.py)
  - A\* / Theta\* / RRT\* 固定种子基准对照：[week02/benchmark/compare_planners.py](week02/benchmark/compare_planners.py)
  - 3D 体素基准场景、3D RRT\* 与三算法 3D 立体对照：[week02/benchmark3d/compare_3d.py](week02/benchmark3d/compare_3d.py)、[week02/benchmark3d/rrt_star3d.py](week02/benchmark3d/rrt_star3d.py)
- **第 3 周 · 覆盖路径（CPP）、TSP 与多架次规划（已完成并通过验收）**
  - 光伏方阵 2D CPP、主航向角优化与多架次切分：[week03/cpp/pv_cpp.py](week03/cpp/pv_cpp.py)
  - 手写遗传算法（OX）与 2-opt 30 点 TSP：[week03/tsp_ga/ga_tsp.py](week03/tsp_ga/ga_tsp.py)
  - OR-Tools 100 点多架次与不对称坡度 VRP：[week03/vrp_ortools/multi_sortie_vrp.py](week03/vrp_ortools/multi_sortie_vrp.py)
- **第 4 周 · 山地光伏场景与能耗模型**。 [三维场景](week04/outputs/mountain_pv_scene.html) · [能耗模型](week04/energy_model.py)
- **第 5 周 · 等高线与跨坡覆盖对照、60 点故障复查**。 [覆盖对照](week05/coverage.py) · [GA 对照](week05/compare_inspection.py)
- **第 6 周 · 10 组固定种子对照与消融实验**。 [实验脚本](week06/benchmark.py) · [实验报告](week06/outputs/report.md) · [原始记录](week06/outputs/results.json)
- **第 6.5 周 · 黄山 AW3D30 上的 CAPG 复现**。 [实验报告](week06_5/outputs/report.md) · [三种航迹](week06_5/outputs/routes.png) · [400 条记录](week06_5/outputs/metrics.csv)
- **第 7 周 · WGS84 转换、连续地形净空与航点姿态**。 [交互剖面](week07/outputs/viewer.html) · [航点与姿态](week07/outputs/waypoints.csv) · [逐航迹结果](week07/outputs/routes.csv)
- **第 8 周 · 御 3 WPML 与 KMZ 离线导出**。 [生成入口](week08/run.py) · [最小闭环](week08/outputs/mavic3/minimal.kmz) · [拍照闭环](week08/outputs/mavic3/camera.kmz) · [全部分段](week08/outputs/mavic3/segments.zip)
- **第 9 周 · 普通版御 3 离线预览与任务预演**。 [三维回放](week09/outputs/replay.html) · [Google Earth 预览包](week09/outputs/earth_preview.kmz) · [预演报告](week09/outputs/report.md)
- **第 9.5 周 · 三维避障与返航优化**。 [实验报告](week09_5/outputs/report.md) · [电量预演](week09_5/outputs/report.html#battery) · [山脊案例](week09_5/outputs/ridge.png)

## 统一函数调用封装（`planners/`）

根目录的 [planners/](planners/__init__.py) 提供第 1–5 周的规划、平滑、任务调度与山地覆盖接口。`compare_coverage(scene)` 依次返回等高线和弓字形结果，`sweeps` 与 `transfers` 保存三维扫描和转场航点。

```python
from planners import plan_2d, plan_3d, smooth_path, astar_2d, theta_star_3d
from week02.benchmark_map import BENCHMARK_GRID, START, GOAL
from week02.benchmark3d.scene3d import SCENE_3D, START_3D, GOAL_3D

# 1. 二维统一调度：method 可选 "dijkstra" | "astar" | "theta_star" | "rrt_star"
res = plan_2d(BENCHMARK_GRID, START, GOAL, method="astar")
print(res.success, res.length_m, res.expanded_count, res.elapsed_ms)

# 2. 路径平滑与精确连续净空检查：method 可选 "natural_cubic" | "bspline" | "safe_bspline"
sm = smooth_path(res.path, grid=BENCHMARK_GRID, method="safe_bspline", safety_margin=0.25)
print(sm.length_m, sm.clearance.min_clearance_m, sm.clearance.meets_safety_margin)

# 3. 三维统一调度：method 可选 "astar" | "theta_star" | "rrt_star"
res3d = plan_3d(SCENE_3D, START_3D, GOAL_3D, method="theta_star")
print(res3d.length_m, res3d.climb_m)
```

## 交互式四算法演示页面（离线 / 手机 / GitHub Pages）

仓库根目录的 [index.html](index.html) 是零外部依赖的单文件交互实验室，电脑双击或手机浏览器打开即可实时演示并交互编辑地图：
- **四算法切换与同场对比**：Dijkstra、A\*、Theta\*、RRT\*（含单步、播放调速、RRT\* 跳至下次重连、自由绘制障碍与移动起终点）；
- **叠加样条平滑与连续净空剖面**：可实时叠加自然三次样条、未加密 B 样条和安全加密 B 样条，查看精确 AABB 碰撞点与净空变化。
- 推送到 GitHub 公共仓库后，可在仓库 **Settings → Pages → Branch: `main` / `/ (root)`** 一键开启 GitHub Pages，手机浏览器直接访问网页学习。

## 第 2 周可视化结果预览

### A\* / Theta\* / RRT\* 固定地图同场对比（20×20，1.0 m/格，10 组随机种子）

![Benchmark Comparison](week02/outputs/benchmark_comparison.png)



### RRT\* 树生长与局部重连动画

![RRT* Animation](week02/outputs/rrt_star.gif)

### 3D A\* / 3D Theta\* / 3D RRT\* 三维立体对照（14×10×7 体素，1.0 m/体素，10 组种子）

![3D Benchmark Comparison](week02/outputs/benchmark_3d_comparison.png)

![3D RRT* Animation](week02/outputs/rrt_star3d.gif)

> 另附离线可 360° 拖拽旋转的 Plotly 3D 交互网页：[week02/outputs/benchmark_3d_interactive.html](week02/outputs/benchmark_3d_interactive.html)

## 第 3 周可视化结果预览

### 光伏方阵 2D CPP 主航向角优化与多架次闭合切分

![PV 2D CPP](week03/outputs/cpp_heading_and_sorties.png)

### 手写 GA（OX）vs 2-opt 30 点 TSP 收敛与路径对比

![GA TSP Convergence](week03/outputs/tsp_ga_convergence.png)

### OR-Tools 100 点多架次闭合 VRP（含不对称坡度校验）

![OR-Tools 100-Point VRP](week03/outputs/vrp_100pts_sorties.png)

## 运行环境说明

本项目刻意将「**算法核心**」与「**可视化导出**」解耦，日常开发使用两套 Python 环境分工：

| 场景 | 环境 | 解释器与版本 | 主要依赖 |
| --- | --- | --- | --- |
| 核心算法 & 单元测试 | 默认 `python`（或任意 Python 3.12+） | Python 3.12.11（纯标准库即可） | **无第三方依赖** |
| 动画播放 & PNG/GIF 导出 | Anaconda **`base`** 环境 | `Python 3.13.5`（如 `D:\environment\anaconda3\python.exe`） | `numpy 2.1.3`、`matplotlib 3.10.0`、`Pillow 11.1.0`、`scipy 1.15.3`、`plotly`、`ortools 9.15.6755` |

在终端使用可视化脚本前，可先激活 Conda `base` 环境（或直接用完整路径调用 `python.exe`）：

```
conda activate base
```

## 快速运行与命令参数说明

### 1. Python 通用启动参数

- `-B`：运行时不生成 `__pycache__/*.pyc` 字节码缓存，保持仓库目录整洁。
- `-m <模块路径>`：以包模块方式从仓库根目录运行，确保 `week01`、`week02` 跨模块导入正确。
- `-v`（`unittest` 参数）：逐条打印每个单元测试的名称与通过状态。

### 2. 单元测试（零第三方依赖）

```powershell
# 运行统一封装包测试（planners）
python -B -m unittest planners.test_planners -v

# 运行第 1 周全部测试（25 项）
python -B -m unittest discover -s week01 -p "test_*.py" -v

# 运行第 2 周全部测试（34 项，含 3D 扩展）
python -B -m unittest discover -s week02 -p "test_*.py" -v

# 运行第 3 周全部测试（26 项；Anaconda base 完整执行 OR-Tools VRP）
D:\environment\anaconda3\python.exe -B -m unittest discover -s week03 -p "test_*.py" -v
```

### 3. 第 1 周可视化脚本（需 Conda `base` 环境）

5 个演示脚本均支持相同用法（不带 `--save` 弹窗播放动画，带 `--save` 导出 GIF）：

```powershell
python -B -m week01.dijkstra.animate_dijkstra [--save OUTPUT.gif]
python -B -m week01.astar.animate_astar [--save OUTPUT.gif]
python -B -m week01.theta_star.animate_theta_star [--save OUTPUT.gif]
python -B -m week01.astar3d.animate_astar3d [--save OUTPUT.gif]
python -B -m week01.theta_star3d.animate_theta_star3d [--save OUTPUT.gif]
```

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `--save <OUTPUT.gif>` | 无（弹窗显示） | 使用无界面后端 `Agg` 并将搜索展开与路径动画保存为 GIF |

### 4. 第 2 周规划、平滑与对照脚本（需 Conda `base` 环境）

```powershell
# 2D RRT* 树生长与重连动画
python -B -m week02.rrt_star.animate_rrt_star --seed 42 --max-iter 1200 --save week02/outputs/rrt_star.gif

# 三次样条 / B 样条平滑与连续净空剖面图
python -B -m week02.smoothing.smooth_path --margin 0.25 --save week02/outputs/smoothing_clearance.png

# A* / Theta* / RRT* 固定地图多随机种子基准对照
python -B -m week02.benchmark.compare_planners --rrt-iter 1500 --save week02/outputs/benchmark_comparison.png

# 3D RRT* 立体树生长与重连动画
python -B -m week02.benchmark3d.rrt_star3d --seed 42 --max-iter 1200 --save week02/outputs/rrt_star3d.gif

# 3D A* / 3D Theta* / 3D RRT* 立体对照静态图 + Plotly 3D 交互网页
python -B -m week02.benchmark3d.compare_3d --rrt-iter 1600 --save week02/outputs/benchmark_3d_comparison.png --html week02/outputs/benchmark_3d_interactive.html
```

| 脚本 | 参数 | 默认值 | 说明 |
| --- | --- | --- | --- |
| `week02.rrt_star.animate_rrt_star` | `--seed <INT>` | `42` | 固定随机种子，确保树生长与路径可复现 |
| `week02.rrt_star.animate_rrt_star` | `--max-iter <INT>` | `1200` | RRT\* 最大采样迭代次数 |
| `week02.rrt_star.animate_rrt_star` | `--save <OUTPUT.gif>` | 无（弹窗播放） | 导出树生长与重连高亮 GIF 动画 |
| `week02.smoothing.smooth_path` | `--margin <FLOAT>` | `0.25` | 要求的最小安全净空阈值（单位：米） |
| `week02.smoothing.smooth_path` | `--save <OUTPUT.png>` | 无（弹窗显示） | 导出「路径对比 + 沿弧长净空剖面」双子图 PNG |
| `week02.benchmark.compare_planners` | `--rrt-iter <INT>` | `1500` | RRT\* 在每个随机种子（`0..9` 共 10 组）下的迭代次数 |
| `week02.benchmark.compare_planners` | `--save <OUTPUT.png>` | 无（仅打印表格） | 导出三算法并排路径与长度/耗时柱状对比图 PNG |
| `week02.benchmark3d.rrt_star3d` | `--seed` / `--max-iter` / `--save` | `42` / `1200` / 无 | 固定种子、迭代次数，导出 3D RRT\* 生长动图 GIF |
| `week02.benchmark3d.compare_3d` | `--rrt-iter` / `--save` / `--html` | `1600` / 无 / 无 | 3D RRT\* 迭代次数，导出 3D 四宫格对比图 PNG 与 Plotly 3D 交互 HTML |

### 5. 第 3 周覆盖规划（CPP）、TSP 与多架次 VRP 脚本（需 Conda `base` 环境）

```powershell
# 光伏方阵 2D CPP：主航向角优化、Boustrophedon 单元分解与多架次精确断点切分
python -B -m week03.cpp.pv_cpp --spacing 12 --max-sortie 950 --save week03/outputs/cpp_heading_and_sorties.png

# 也可直接由相机几何参数推导航带间距与幅宽，并叠加转弯等效罚距
python -B -m week03.cpp.pv_cpp --altitude 30 --hfov 60 --side-overlap 0.65 --turn-penalty 15 --max-sortie 950 --save week03/outputs/cpp_heading_and_sorties.png

# 手写 GA（OX）vs 2-opt 30 点 TSP 收敛与路径对比
python -B -m week03.tsp_ga.ga_tsp --seed 42 --save week03/outputs/tsp_ga_convergence.png

# OR-Tools 100 点多架次闭合 VRP 与不对称坡度校验
python -B -m week03.vrp_ortools.multi_sortie_vrp --seed 42 --save week03/outputs/vrp_100pts_sorties.png
```

| 脚本 | 参数 | 默认值 | 说明 |
| --- | --- | --- | --- |
| `week03.cpp.pv_cpp` | `--spacing <FLOAT>` | `12.0`（未传相机参数时） | 直接指定航带间距（m）；不可与相机三参混用 |
| `week03.cpp.pv_cpp` | `--altitude` / `--hfov` / `--side-overlap` | 无 | 相机航高（m）、水平视场角（deg）与旁向重叠率 `[0, 1)`，自动推导幅宽与航带间距 |
| `week03.cpp.pv_cpp` | `--turn-penalty <FLOAT>` | `0.0` | 主航向选优时每次转弯折算的等效巡航距离惩罚（m/次） |
| `week03.cpp.pv_cpp` | `--max-sortie <FLOAT>` | `950.0` | 单架次最大闭合航程（m），长航带内自动二分插值断点 |
| `week03.cpp.pv_cpp` | `--save <OUTPUT.png>` | 无（弹窗显示） | 导出航向优化、子单元分解与多架次断点三联图 PNG |
| `week03.tsp_ga.ga_tsp` | `--seed` / `--points` / `--pop-size` / `--generations` | `42` / `30` / `140` / `350` | 固定点集规模、种群大小与进化代数 |
| `week03.tsp_ga.ga_tsp` | `--mutation-rate` / `--mutation-mode` / `--restarts` / `--save` | `0.25` / `mixed` / `20` / 无 | 变异概率、算子模式（`mixed`/`inversion`/`swap`）、多起点 2-opt 基准次数与出图路径 |
| `week03.vrp_ortools.multi_sortie_vrp` | `--points` / `--seed` / `--max-sortie` / `--max-vehicles` | `100` / `42` / `900.0` / 自动 | 节点总数（含起降点）、随机种子、单架次最大航程（m）与最大架次上限 |
| `week03.vrp_ortools.multi_sortie_vrp` | `--fixed-cost` / `--scale` / `--time-limit` / `--save` | `1000.0` / `100` / `4.0` / 无 | 每架次固定起降代价、整数缩放倍率、OR-Tools 求解限时（s）与三联对比图导出路径 |

### 6. 第 4 周山地光伏论文融合基线

第 4 周把论文精读中的 CAPG 能耗模型、Di Franco 的转弯与电池安全约束接入合成山地光伏场景，并复用 Week 3 的 OR-Tools VRP 完成有向能耗多架次巡检。

| 模块 | 文件 | 当前能力 |
| --- | --- | --- |
| 统一能耗引擎 | [week04/energy_model.py](week04/energy_model.py) | 四分量功率、爬升/下降不对称、转弯能耗、最低功率截断、70% 电池预算 |
| 山地巡检任务 | [week04/mission.py](week04/mission.py) | 61 节点有向瓦时矩阵、地形和障碍净空检查、禁飞区高空绕行 |
| 实验入口 | [week04/run_mountain_mission.py](week04/run_mountain_mission.py) | 矩阵摘要导出与 OR-Tools 闭合多架次求解 |

```powershell
# 只构造场景和安全有向能耗矩阵，不依赖 OR-Tools
python -B -m week04.run_mountain_mission --matrix-only --output week04/outputs/mountain_mission_matrix.json

# 使用 Anaconda base 中的 OR-Tools 求解电池约束巡检任务
D:\environment\anaconda3\python.exe -B -m week04.run_mountain_mission --time-limit 4 --output week04/outputs/mountain_mission.json

# 第 4 周单元测试
python -B -m unittest discover -s week04 -p "test_*.py" -v
```

固定 seed=42 时，场景包含 60 个故障点。当前实现生成 3,660 条有向可行边，其中 2,200 条经过禁飞区角点可见性图绕行。默认 548 Wh × 70% 电池预算下，Anaconda base 求解得到的示例闭合架次总能耗约为 107.89 Wh。这些数值来自合成场景，用于算法回归和消融实验。

### 7. 第 5 周山地覆盖对照

同一座 400 m × 400 m 合成山地光伏场，种子 `42`，目标离地高度 30 m，相机视场 60° × 45°。两条闭合航线均通过净空检查。按 1 m 网格统计有效可巡检面积，仅扫描时开启相机。能耗包含起降、转场与转弯。

| 方法 | 估算能耗 (Wh) | 总爬升 (m) | 覆盖率 | 总航程 (m) |
| --- | ---: | ---: | ---: | ---: |
| CAPG 等高线 | 374.11 | 144.50 | 97.12% | 7553.15 |
| CPP 跨坡弓字形 | 370.28 | 528.86 | 99.69% | 7201.03 |

![山地光伏场扫描、转场、漏扫网格与飞行高程对比](week05/outputs/coverage_comparison.png)

从项目根目录运行下列命令复现表中结果。Anaconda `base` 使用 OR-Tools 为等高线基元排序，Matplotlib 导出图表。标准库环境可运行 `python -B -m week05.compare_coverage`，使用贪心定向和有向 2-opt，转场和能耗会随排序改变。

```powershell
D:\environment\anaconda3\python.exe -B -m week05.compare_coverage --output week05/outputs/coverage_comparison.json --save week05/outputs/coverage_comparison.png
D:\environment\anaconda3\python.exe -B -m week05.compare_inspection --output week05/outputs/inspection_comparison.json
D:\environment\anaconda3\python.exe -B -m unittest discover -s week05 -p "test_*.py" -v
```

`--seed` 控制场景与生长选种，`--altitude` 设置离地高度，`--contour-spacing` 设置等高距，`--side-overlap` 设置弓字形旁向重叠率，`--grid-step` 设置覆盖网格步长。覆盖率低于 97% 时保留统计并返回退出码 1。参数与能耗分项见 [覆盖 JSON](week05/outputs/coverage_comparison.json)，60 点 GA 的两种排序目标和逐段结果见 [巡检 JSON](week05/outputs/inspection_comparison.json)。

### 8. 第 6 周固定种子对照与消融实验

种子 42–51 各运行 5 种覆盖方案和 5 档巡检能耗权重。覆盖达标要求安全闭合、覆盖率 ≥ 97% 且单架次估计能耗 ≤ 383.6 Wh。完整 CAPG 和跨坡弓字形分别达标 10/10、6/10，配对平均节能 9.22%。只统计双方均达标的 6 组时，节能率为 3.91%。这些数字来自合成地形和能耗模型。

[报告与逐场景结果](week06/outputs/report.md) · [覆盖对照图](week06/outputs/coverage.png) · [消融热图](week06/outputs/ablation.png) · [权重与收敛曲线](week06/outputs/convergence.png) · [覆盖 CSV](week06/outputs/coverage.csv) · [巡检 CSV](week06/outputs/inspection.csv)

从仓库根目录使用 Anaconda `base` 运行。批量实验使用 OR-Tools 9.15.6755，报告使用 pandas 2.2.3、NumPy 2.1.3、Matplotlib 3.10.0 和 Markdown 3.8。

```powershell
# 读取现有原始结果，重建图表、CSV、Markdown 及 HTML 报告
D:\environment\anaconda3\python.exe -B -m week06.report

# 按保存的配置另存复跑数据和报告，便于逐种子核对
D:\environment\anaconda3\python.exe -B -m week06.benchmark --config week06/outputs/results.json --workers 4 --output week06/replay/results.json
D:\environment\anaconda3\python.exe -B -m week06.report --folder week06/replay
python -B -m unittest discover -s week06 -p "test_*.py" -v
```

直接运行 `python -B -m week06.benchmark` 会以默认配置更新 `week06/outputs/results.json`。JSON 中保留 50 条巡检回路的访问顺序与 5,000 个逐代最优值。计时随本机负载变化。

### 9. 第 6.5 周黄山 CAPG 复现

按[作者公开代码与黄山高程数据](https://github.com/goyasq/UAV-CAPG-Mountainous-Coverage/tree/f4b6e84bd1677f87391ef61bd3f4a710a2a7e30c)重建 20 个地块。复现默认设置、只改网格视场的对照，以及统一 97% / 98% / 99% 目标的重规划与消融。[论文 DOI](https://doi.org/10.1109/LRA.2025.3621932) · [原始地块与精度](week06_5/outputs/areas.json) · [配置](week06_5/outputs/settings.json) · [航迹归档](week06_5/outputs/tracks.npz)

在仓库根目录运行。当前工作区已准备好隔离环境和作者源码。新检出时使用含第 6 周依赖的 Anaconda 环境执行一次以下初始化，GeoTIFF 随固定版本源码下载。

```powershell
D:\environment\anaconda3\python.exe -m venv --system-site-packages week06_5/.venv
week06_5\.venv\Scripts\python.exe -m pip install rasterio==1.4.4
git clone --branch master https://github.com/goyasq/UAV-CAPG-Mountainous-Coverage.git week06_5/.cache/source
git -C week06_5/.cache/source checkout --detach f4b6e84bd1677f87391ef61bd3f4a710a2a7e30c
```

复核已有结果可直接使用归档。校验命令会按固定版本的作者能耗模型和第 6 周模型复算航迹，核对 CSV。制图命令从 CSV、地块清单和归档生成三张 PNG、Markdown 和 HTML 报告。

```powershell
$capgPython = 'week06_5\.venv\Scripts\python.exe'
& $capgPython -B -m week06_5.evaluate --verify
& $capgPython -B -m week06_5.report
& $capgPython -B -m unittest week06_5.test_huangshan -v
```

完整重跑按以下顺序更新缓存、归档和报告。作者的 OR-Tools 引导局部搜索按墙钟限时 60 秒，重新求解可能返回不同顺序。若相同参数的批次中断，`reference` 和 `matched` 支持 `--resume`。第三方仓库、解算中间文件和本地环境均在 Git 忽略目录内。

```powershell
$capgPython = 'week06_5\.venv\Scripts\python.exe'
& $capgPython -B -m week06_5.terrain
& $capgPython -B -m week06_5.reference --workers 8
& $capgPython -B -m week06_5.matched --workers 7
& $capgPython -B -m week06_5.evaluate --collect
& $capgPython -B -m week06_5.report
```

### 10. 第 7 周黄山航迹与巡检 CSV 核验

沿用第 9 节的地块清单、原始 GeoTIFF 和 400 条归档三维航迹，保留原航高。按 25 m 仿真净空检查全部 1,205,057 段，380 条通过，已知部分最低 36.82 m。`low_04` 的 21 个缺测像元影响 20 条航迹、1,105 段。选择各地块统一 98% 覆盖目标的 CAPG 作为航点明细，共 53,651 个航点、43,376 次曝光。19 条通过，`low_04` 有 64 段无法确认。20 条任务的 124 个返航段全部通过，最低 48.97 m。

[交互核验页面](week07/outputs/viewer.html) · [航迹汇总](week07/outputs/routes.csv) · [航点与姿态](week07/outputs/waypoints.csv) · [异常航段](week07/outputs/issues.csv) · [栅格、版本与基准](week07/outputs/metadata.json)

使用第 9 节的环境和固定版本作者数据，在项目根目录执行。页面可离线打开。航点索引从 0 开始，`next_` 字段描述该点至下一点的航段。

```powershell
$geoPython = 'week06_5\.venv\Scripts\python.exe'
& $geoPython -m pip install pyproj==3.7.2 affine==3.0.1
& $geoPython -B -m week07.run
& $geoPython -B -m week07.run --csv week07/inspection.csv
& $geoPython -B -m week07.viewer
& $geoPython -B -m unittest week07.test_geography -v
```

**坐标与高度**　按地块左上像元中心和末端像元中心恢复旧航迹的东、南向坐标。经度在前，纬度在后，水平距离用起点所在的 UTM 带计算，黄山为 EPSG:32650。WGS84 → UTM → WGS84 最大数值误差约 3.46×10⁻⁹ m，验收上限 1 mm。实际空间精度取决于原始数据。黄山 DSM 原始采样约 30 m，垂直基准和高程精度待核实，航点与目标高程均沿用栅格基准。

**连续净空**　[地形模块](week07/terrain.py) 按原始栅格坐标与飞行高程线性插值，将航段沿格线切开。每格的双线性地表沿直线形成二次函数，比较端点和内部极小点获得最低净空。检查使用原始像元，黄山源图沿用作者的非正值缺测规则。遇到越界、缺测或无法确定飞行高度，记为 `unknown`。已知部分低于阈值时记为 `below` 并保留缺测原因。模型仅覆盖栅格表达的地表与直线航段，现场线缆、设备、转弯和定位误差需另行核验。

**返航与姿态**　280 条带曝光索引的归档从最后一次曝光算起，120 条缺少曝光索引的原生归档只将末段单列为返航，所有航段均参与检查。[姿态模块](week07/navigation.py) 按 WGS84 测地线求真北顺时针偏航，范围为 [−180°, 180°)。默认沿下一航段正射，末点沿入航方向，纯升降保持航向，云台俯仰为 −90°。指定目标时机头朝向目标，俯仰为 `atan2(目标高程 − 航点高程, 水平测地距离)`，目标高度未知时俯仰留空。

**独立巡检 CSV**　[模拟输入](week07/inspection.csv) 在 `high_01` 构造 HOME → A → B，程序自动补回首点。四个航点均离地 50 m，但 B → HOME 在 90% 处仅余 5.30 m。[示例航点](week07/outputs/inspection/waypoints.csv) · [异常返航段](week07/outputs/inspection/issues.csv)

自有数据按行给出 `id,longitude,latitude,source`，首点为返航空中点。每行可选 `agl_m` 或同基准 `altitude_m`，两者都空时用 `--default-agl`，默认 50 m。斜视目标需给出 `target_longitude,target_latitude`，`target_altitude_m` 留空时从地表取值。用 `--csv` 指定点表，`--raster` 指定带 CRS 的米制高程 GeoTIFF，`--height-reference` 记录共同垂直基准，`--clearance` 设置仿真阈值，`--output` 指定输出目录。自有点表默认写入 `week07/outputs/custom/`。

### 11. 第 8 周御 3 航线导出

输入为第 7 周的 [waypoints.csv](week07/outputs/waypoints.csv)。本批次按消费版 DJI Mavic 3 和 DJI Fly 的公开样例生成，使用 WPML 1.0.2，机型编号 68、子型号 0。目标设备准确版本、原生 KMZ 和遥控器打开结果待核实。消费版文件布局参考公开的 Mavic 3 样例，具体导入方式随 DJI Fly 版本和遥控器而异。[御 3 用户手册，航点飞行第 30–33 页](https://dl.djicdn.com/downloads/DJI_Mavic_3/20240723/DJI_Mavic_3_User_Manual_v2.3_CHS.pdf) · [DJI Fly 文件结构参考](https://github.com/DarkProteus/drones/blob/149e74f53f9c2330b6126811c71715b1c1c6d5ae/src/lib/wpml.ts) · [DJI Fly 文件管理说明](https://www.litchiutilities.com/docs/import.php)

| 文件 | 核对内容 |
| --- | --- |
| [minimal.kmz](week08/outputs/mavic3/minimal.kmz) | `minimal_02` 的 0 → 1 → 0，3 个航点，无相机动作 |
| [camera.kmz](week08/outputs/mavic3/camera.kmz) | 同一地块的 0 → 1 → 2 → 3 → 2 → 1 → 0，相对起飞点 49–50 m，正射 7 次云台定位，在去程 2、3 号点各拍照一次 |
| [segments.zip](week08/outputs/mavic3/segments.zip) | 解压后按地块取用单独的 KMZ，每份内含 `wpmz/template.kml` 和 `wpmz/waylines.wpml` |
| [segments.csv](week08/outputs/mavic3/segments.csv) | 每份 KMZ 的源索引范围、模拟起飞坐标与地表高程、相对高度范围、航点数、照片数和校验值 |
| [routes.csv](week08/outputs/mavic3/routes.csv) · [manifest.json](week08/outputs/mavic3/manifest.json) | 逐地块导出状态、跳过原因、源文件校验值与生成参数 |

从项目根目录使用 Python 3.12 或 3.13 运行。导出和回读使用标准库。

```powershell
python -B -m week08.run
python -B -m week08.run --inspect week08/outputs/mavic3/camera.kmz
python -B -m week08.run --key matched_minimal_02_98_capg --output week08/outputs/single
python -B -m unittest week08.test_wpml -v
```

**地形与分段**　[分段模块](week08/missions.py) 读取完整回路，检查索引、坐标、姿态、离地高度和第 7 周逐段净空标志。修改过坐标或高程时，先用第 7 周重新计算与该几何一致的净空记录，再用 `--waypoints` 指向新文件。`low_04` 有 64 段无法确认，整条跳过。第 7 周的独立巡检反例也会因返航净空 5.30 m 被拒绝。

样件采用 3 m/s、每段最多 99 点、相对高度 2–120 m、地表净空至少 25 m 的仿真参数，可分别用 `--speed`、`--max-points`、`--min-height`、`--max-height`、`--clearance` 调整。每段以首点下方地表为独立的模拟起飞基准，执行高度为 `altitude_m − 本段首点 surface_m`。沿途保留原坐标、高程、真北偏航和俯仰，新增返程按相反顺序沿原航段返回，保持对应位置的朝向并关闭拍照。分段交界点只在前一段曝光。

**本次离线核验**　19 个地块的 50,954 个源航点生成 1,176 个闭环文件，计 103,046 个执行航点、41,218 次拍照。逐份[回读 XML](week08/verify.py)检查坐标、高度、动作索引和拍照归属。另按分段清单恢复原高程，使用原始 DSM 复核全部 101,870 个直线航段，最低净空 39.38 m。文件数用于分段管理，实际起飞位置、续航架次、起降路径与失联自动返航仍需结合现场规划。原始 DSM 采样约 30 m，设备平滑后的轨迹可能偏离线段。

**设备对照**　用 `--inspect` 加设备原生 KMZ 路径，可读取机型、相机、命名空间、航点数、相机动作和高度模式。DJI Fly 样例的模板只写任务信息，执行文件的 `executeHeightMode` 为 `relativeToStartPoint`。导出设置为直线到点停、完成后返航、失联执行返航，DJI Fly 的自动返航高度由设备侧设置。应在目标设备核对最小闭环和带动作样件的相对航高、轨迹、朝向及拍照位置。

**行业版**　`--model m3e` 和 `--model m3t` 分别使用 77/0 与 77/1、相机 66 与 67，默认广角。Pilot 2 的模板和执行文件都写入航点，`heightMode` 和 `executeHeightMode` 均为 `relativeToStartPoint`。可编辑模板另需 `ellipsoidHeight`，因此用 `--ellipsoid-offset` 显式提供已知的局部椭球高减栅格高程差，单位为米。仅适用于该差值可近似视作常量的区域。黄山源图垂直基准尚待核实。行业版只做了合成高差参数下的结构测试。[生成模块](week08/wpml.py) · [DJI 模板规范](https://developer.dji.com/doc/cloud-api-tutorial/en/api-reference/dji-wpml/template-kml.html) · [执行航线规范](https://developer.dji.com/doc/cloud-api-tutorial/en/api-reference/dji-wpml/waylines-wpml.html) · [通用元素与机型编号](https://developer.dji.com/doc/cloud-api-tutorial/en/api-reference/dji-wpml/common-element.html)

### 12. 第 9 周普通版御 3 离线预演

已确认目标机型为普通版 Mavic 3，控制软件为 DJI Fly。双击 [replay.html](week09/outputs/replay.html) 即可离线打开全部任务，页面已内嵌黄山地表和时间轴。选择「拍照样件」并播放可查看 7 点闭环从起飞、云台调姿、两次拍照到降落的过程。选择「直返风险最大处」可比较 `medium_04 / part_016.kmz` 的计划路径和从 49 号航点直返的假设路径。净空分别为 47.91 m 和 −32.77 m。原始资料约 30 m 采样，实际起降点、线缆和禁飞区待现场核对。

[任务清单](week09/outputs/missions.csv) 保存源文件名、校验值、里程、预计耗时、电量、转弯、净空及直返情景统计。用相同文件名在 [逐航段记录](week09/outputs/legs.zip) 中查找对应 CSV。`sample=1` 为独立样件。`direct_status` 表示从该行起点触发的直返情景，`local_landing` 表示距模拟起飞点不超过 5 m，按手册单列原地降落分支。返航场景中的 120 m 是仿真假设，设备端设定待确认。[计算假设、结果与待核验项](week09/outputs/report.md)

在 Google Earth Pro 中打开 [earth_preview.kmz](week09/outputs/earth_preview.kmz)，展开「样件」或具体地块，勾选目标分段并双击定位。默认显示拍照样件。橙红色标记提示有待复核项。该预览包使用 `doc.kml` 和 `relativeToGround`，将 AW3D30 模型的离地高度叠加到查看器的地形上。第 8 周的 DJI 航线文件保存在 `week08/outputs/mavic3`。已按 [OGC KML 2.2 模式](https://schemas.opengis.net/kml/2.2.0/ogckml22.xsd) 验证预览包结构，客户端显示待核验。

复跑使用第 7 周地理环境、第 8 周原始归档和第 6.5 周下载的 GeoTIFF，命令从仓库根目录执行。

```powershell
$geoPython = 'week06_5\.venv\Scripts\python.exe'
& $geoPython -B -m week09.run
& $geoPython -B -m unittest week09.test_rehearsal -v
```

可用 `--rth` 修改直线返航情景高度，`--output` 另存结果。`--zones` 接受现场提供的 WGS84 GeoJSON FeatureCollection，支持无内洞的闭合 Polygon 和 MultiPolygon，坐标顺序为经度、纬度。检查按全高度禁飞区处理，接触边界计入。未提供图层时逐段记录为 `unchecked`。计算见 [预演模型](week09/flight.py) 和 [批处理入口](week09/run.py)。

#### 静态障碍物与局部绕行

第 4、5 周在合成场景中检查了障碍物和禁飞区。第 9 周黄山原始批次使用约 30 m 的 DSM，地形净空只衡量与栅格表面的垂直距离。现场实体障碍物数据缺失时，计划、提前直返和起降垂线的障碍状态均为 `unchecked`。禁飞区由独立的 `--zones` 图层检查。

在[回放](week09/outputs/replay.html#obstacles)点击「模拟避障」，再用「查看绕行候选」对比两种路径。独立示例在两个拍照点之间加入一条模拟线缆和两根支架，计划航段最低地形净空为 50 m，原始路径去回各穿过线缆一次。候选在去回程各增加一个抬高 4 m 的无拍照航点，距模拟障碍物表面最近 3.26 m。点击「直线返航」可查看仍有冲突的提前返航情景。该对照使用模拟数据，未写入第 8 周设备航线。

```powershell
& $geoPython -B -m week09.run --obstacles week09/simulated_obstacles.geojson --obstacle-margin 3 --output week09/obstacle_outputs
& $geoPython -B -m unittest week09.test_obstacles -v
```

输入使用 WGS84 GeoJSON FeatureCollection。每个对象有唯一的 `name` 和正的 `radius_m`。`Point` 坐标给出经度、纬度、底部高程，`height_m` 表示向上的高度。`LineString` 各顶点依次给出经度、纬度和高程，可用多个实测点描述线缆下垂。所有高程使用航迹的同一垂直基准，单位为米。[模拟图层示例](week09/simulated_obstacles.geojson)

[碰撞检测](week09/obstacles.py)按三维线段之间的最小距离判断，距离小于等于物体半径加缓冲值时记为冲突。`no_hit` 只表示未触及所提供图层内的对象。局部搜索在航段中点向两侧或向上试探 1～30 m，保持端点和拍照动作。候选需满足地形、已导入的禁飞区、实体障碍物、相对高度及点数预算，提前直返另行核验。若起降垂线被挡、固定航点受阻或找不到可行局部路径，结果在 `detour_status` 中记录。设备实时感知、动态障碍和现场验证仍需实机资料。

### 13. 第 9.5 周三维避障与返航优化

从第 9 周每个有效地块选取有直返记录、至少 3 次曝光且直返净空最低的分段，再补齐所有触地案例。19 个地块共 20 条压力样本。实际地表来自黄山 AW3D30，跨线、塔杆、树木、建筑与光伏板均为定向模拟。现场障碍与空域状态为 `unchecked`。[场景与种子](week09_5/outputs/scenes.json) · [航迹归档](week09_5/outputs/paths.zip)

打开[图文报告](week09_5/outputs/report.html)可切换分段和初始电量。`medium_04_016` 在第 49 号原航点定高直返时净空为 −32.77 m，三维绕行后为 26.14 m。初始电量改为 35% 后，预演在避障后的第 30 点触发提前返航，预计落地 20.22%。[方法与成对统计](week09_5/outputs/report.md) · [剖面图](week09_5/outputs/ridge.png)

在仓库根目录使用第 6.5～9 周环境、原始地表和归档，报告渲染使用 Markdown 3.8 和 Matplotlib。

```powershell
$geoPython = 'week06_5\.venv\Scripts\python.exe'
& $geoPython -B -m week09_5.run
& $geoPython -B -m unittest week09_5.test_experiment -v
```

[入口](week09_5/run.py)支持 `--output`。按 `case` 和 `step` 关联[返航对照](week09_5/outputs/returns.csv)、[逐点门槛](week09_5/outputs/thresholds.csv)与[电量情景](week09_5/outputs/battery.csv)。[避障对照](week09_5/outputs/avoidance.csv)保留各法的无解与超点数记录。几何通过与 99 点预算分别统计，曝光足迹相对本段原曝光并集计算。满电完成去程仍可能跳过受阻曝光点。实验仅输出离线候选，原生 DJI Fly 航线兼容性与实飞表现待验证。

## 导出手机端学习合集（Gemini App / Gem / NotebookLM）

运行下方命令可将 `PLAN.md` 与所有 `week*` 核心源码及测试一键汇总为单个 `study_bundle.md`，方便直接上传到手机端 Gemini App、自定义 Gem 知识库或 NotebookLM（支持问答与音频播客复习）：

```powershell
python -B scripts/export_study_bundle.py [--output study_bundle.md] [--no-tests]
```

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `--output <PATH>` | `study_bundle.md` | 指定输出的合并 Markdown 文件路径 |
| `--no-tests` | 关闭（默认含测试） | 仅打包 `PLAN.md` 与算法核心源码，省略 `test_*.py` 以缩减体积 |
