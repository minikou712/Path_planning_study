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

## 统一函数调用封装（`planners/`）

根目录的 [planners/](planners/__init__.py) 将第 1–2 周全部算法封装为统一函数接口（零第三方依赖，不改动 `week01`/`week02` 原文件，兼容 `list[str]` 与 `tuple[str, ...]` 地图）：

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

```powershell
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

# 运行第 3 周全部测试（20 项；Anaconda base 完整执行 OR-Tools VRP）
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
| `week03.tsp_ga.ga_tsp` | `--seed` / `--save` | `42` / 无 | 固定点集与 GA 种子，导出收敛曲线与路径对比图 |
| `week03.vrp_ortools.multi_sortie_vrp` | `--seed` / `--save` | `42` / 无 | 固定 100 点故障集，导出多架次闭合 VRP 航线与架次柱状图 |

## 导出手机端学习合集（Gemini App / Gem / NotebookLM）

运行下方命令可将 `PLAN.md` 与所有 `week*` 核心源码及测试一键汇总为单个 `study_bundle.md`，方便直接上传到手机端 Gemini App、自定义 Gem 知识库或 NotebookLM（支持问答与音频播客复习）：

```powershell
python -B scripts/export_study_bundle.py [--output study_bundle.md] [--no-tests]
```

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `--output <PATH>` | `study_bundle.md` | 指定输出的合并 Markdown 文件路径 |
| `--no-tests` | 关闭（默认含测试） | 仅打包 `PLAN.md` 与算法核心源码，省略 `test_*.py` 以缩减体积 |
