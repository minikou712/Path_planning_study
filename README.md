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

## 交互式四算法演示页面（离线 / 手机 / GitHub Pages）

仓库根目录的 [index.html](index.html) 是零外部依赖的单文件交互实验室，电脑双击或手机浏览器打开即可实时演示并交互编辑地图：
- **四算法切换与同场对比**：Dijkstra、A\*、Theta\*、RRT\*（含单步、播放调速、RRT\* 跳至下次重连、自由绘制障碍与移动起终点）；
- **叠加样条平滑与连续净空剖面**：可实时叠加自然三次样条、未加密 B 样条和安全加密 B 样条，查看精确 AABB 碰撞点与净空变化。
- 推送到 GitHub 公共仓库后，可在仓库 **Settings → Pages → Branch: `main` / `/ (root)`** 一键开启 GitHub Pages，手机浏览器直接访问网页学习。

## 第 2 周可视化结果预览

### A\* / Theta\* / RRT\* 固定地图同场对比（20×20，1.0 m/格，10 组随机种子）

![Benchmark Comparison](week02/outputs/benchmark_comparison.png)

### 原始折线 vs 自然三次样条 vs 三次 B 样条与连续净空剖面

![Smoothing and Clearance](week02/outputs/smoothing_clearance.png)

### RRT\* 树生长与局部重连动画

![RRT* Animation](week02/outputs/rrt_star.gif)

## 快速运行

所有核心算法与单元测试仅依赖 **Python 3.12+ 标准库**；导出动画和图表需安装 `numpy`、`matplotlib`、`pillow`。

```powershell
# 运行全部单元测试（零第三方依赖）
python -B -m unittest discover -s week01 -p "test_*.py" -v
python -B -m unittest discover -s week02 -p "test_*.py" -v

# 运行第 2 周可视化导出（需 Matplotlib + Pillow）
python -B -m week02.rrt_star.animate_rrt_star --seed 42 --save week02/outputs/rrt_star.gif
python -B -m week02.smoothing.smooth_path --save week02/outputs/smoothing_clearance.png
python -B -m week02.benchmark.compare_planners --save week02/outputs/benchmark_comparison.png
```

## 导出手机端学习合集（Gemini App / Gem / NotebookLM）

运行下方命令可将 `PLAN.md` 与所有 `week*` 核心源码及测试一键汇总为单个 `study_bundle.md`，方便直接上传到手机端 Gemini App、自定义 Gem 知识库或 NotebookLM（支持问答与音频播客复习）：

```powershell
python -B scripts/export_study_bundle.py
```
