# 光伏无人机路径规划 · 10 周学习与实战计划

每周投入 12～15 小时，按「基础算法 → 论文复现 → 工程对接 → 外场验证」推进。核心交付依次是可视化的二维搜索程序、可重复运行的论文对比实验、可导入目标设备的航线和一次小规模光伏巡检记录。每周按实际验收结果勾选，记录命令、结果和未验证事项。

## 第一阶段 · 基础算法与仿真

### 第 1 周 · 二维栅格与图搜索

- [x] 确认 Python 3.12.11 可运行，用字符串栅格和 Python 标准库开始首课。
- [x] 实现并验证四邻接，覆盖空地、地图边界和障碍物。
- [x] 手写二维 Dijkstra，再将堆优先级从 `g` 改为 `g + h` 实现 A*。四邻接、每步代价为 1 时，`h` 取曼哈顿距离。
- [x] 用 Matplotlib 显示障碍、搜索展开顺序和最终路径。进阶做三维 A*，掌握线段碰撞检测后再做 Theta*。
- [x] 三维 A* 参考演示采用六邻接和三维曼哈顿距离，逐帧展示体素展开和越墙路径。
- [x] 二维 Theta* 参考演示通过线段碰撞检测连接可见的航点，触及障碍物格角也视为碰撞。
- [x] 三维 Theta* 参考演示检查斜线经过的全部体素，包括只接触边或角的体素。
- [ ] 并行记录御 3 的确切型号、遥控器、固件及 Pilot 2 版本。热成像任务核对是否为 M3T，并用设备本身创建或导出最小航线以检查兼容性。

**验收** 两种算法对绕障用例均返回 8 步，对同起终点返回 0 步，对不可达用例返回 `None`。正常路径的每一步均合法且可视化结果与路径数据一致。

### 第 2 周 · 采样规划与轨迹平滑

- [x] 手写 RRT*，理解采样、扩展、选父及重连。用固定地图和随机种子比较 A* 与 RRT* 的成功率、路径长度及耗时。已实现的 Theta* 可加入同场比较。
- [x] 用三次样条或 B 样条平滑路径，并检查平滑后的连续曲线净空。APF 局部极小值和 Minimum Snap 作为进阶内容。

**验收** 提供原路径和平滑曲线图以及碰撞检查结果。记录地图维度、分辨率、随机种子和求解时间口径。

### 第 3 周 · 覆盖路径（CPP）、TSP 与多架次规划

- [x] 实现光伏方阵二维覆盖路径规划（CPP）：根据航高/视场角/旁向重叠率计算航带间距，在含禁飞障碍区的不规则光伏多边形上生成牛耕法（弓字形）扫描航线，遍历主航向角（0°～180°）对比总航程、转弯次数与空飞占比，并按单架次最大航程切分闭合架次。
- [x] 手写遗传算法（顺序交叉 OX + 变异），求解固定种子的 30 点 TSP，绘制收敛曲线，并与 2-opt 局部搜索（或参考最优解）对比解质量差距（Gap%）。
- [x] 用 OR-Tools 求解带单架次最大航程约束的 100 点多架次任务，绘制各架次的巡检顺序；代价矩阵接口支持不对称代价（`cost[i][j] != cost[j][i]`），用小算例验证顺坡/逆坡方向差异以便第 5 周复用。

**验收** CPP 全区域覆盖率满足航带间距约束且避开禁飞区，给出主航向角对比表与多架次切分图；TSP/VRP 每个巡检点恰好访问一次，各架次从指定起降点出发并闭合，满足航程上限，并对不可行实例报告结果。

## 第二阶段 · 山地光伏场与论文复现

### 第 4 周 · 主论文与模拟场景

- [ ] 筛选 3～5 篇相关研究，选定 1 篇主复现论文，记录目标函数、约束、参数、基线及论文未公开的数据。
- [ ] 用 Python 和 Plotly 构建可交互的山地光伏场，包含高程、光伏板阵列、障碍和禁飞区、60 个模拟故障点以及起降点。

**验收** 用固定种子可重建场景，在三维视图中能识别障碍和巡检点，并能说明复现实验所用数据与原论文数据的关系。

### 第 5 周 · 复现能耗和地形约束

- [ ] 将三维规划与 GA 串联，按论文实现地形净空约束和能耗模型，记录单位与参数来源。若模型区分爬升与下降，按方向分别计算两点间的通行代价。
- [ ] 保留距离最优基线；将第 3 周的二维 CPP 升级至山地高程面，对比沿等高线与跨坡向覆盖飞行的总爬升和能耗差异。

**验收** 生成覆盖 60 个模拟故障点的安全可行路线，记录各段的距离、爬升与能耗估算，并能报告无法连通的点对。

### 第 6 周 · 对照实验与报告

- [ ] 基线与改进算法使用相同场景、初始条件及一组固定种子，各跑 10 次。统一统计成功率、总航程、总爬升、总转角、模型估计能耗和耗时。
- [ ] 分别检验能耗权重和关键改进项的作用，保存配置、原始结果、收敛曲线和对比图。

**验收** 用保存的运行配置能重现主要结果，报告说明与论文的偏差，并将模拟估算与实测数据对应的结论写清楚。

## 第三阶段 · 真实地理数据与 DJI 对接

### 第 7 周 · 坐标、地形和航点姿态

- [ ] 读取有来源记录的 WGS84 巡检点 CSV 和 GeoTIFF DEM 或 DSM，用 rasterio 读取坐标系、分辨率和无数据区域。用 UTM 或 ENU 局部米制坐标规划，记录垂直基准及数据精度。
- [ ] 按任务几何输出经纬度、高程、机头偏航和云台俯仰。仿真可用 25 米净空初值，实际参数按场地和任务确定。

**验收** 校验坐标往返误差和航点高度，检查航点之间的线段和返航段。对高程缺失或覆盖范围外的区域报告无法确认净空。

### 第 8 周 · WPML 航线导出与导入

- [ ] 对照目标设备导出的 KMZ，检查 `template.kml` 的 `heightMode`、`waylines.wpml` 的 `executeHeightMode` 及机型支持的航点动作。
- [ ] 用 `xml.etree.ElementTree` 和 `zipfile` 生成 KMZ。先验证最小航线，再加入云台和拍照动作。

**验收** KMZ 结构自检通过，目标遥控器上的 Pilot 2 能导入并正确显示航点、航高和动作。记录验证所用机型及固件。

## 第四阶段 · 预演与外场

### 第 9 周 · 离线预览与任务预演

- [ ] 在司空 2 或 Google Earth Pro 预览航线，结合实测或可靠地形及现场资料核对起降、航段、转弯、禁飞区和返航净空。
- [ ] 核实硬件及固件的任务仿真能力。若支持整条任务仿真，验证起降、云台、拍照和返航。若只支持离线预览，记录已核验项目和仍待验证的动作。

**验收** 留存航线预览、航段核验记录和未验证项。预计耗时与电量作为外场对照数据。

### 第 10 周 · 小规模外场验证

- [ ] 明确设备、操作人员、场地许可和飞行条件，按实际现场确定净空、返航参数和中止条件。先在获准空旷场地验证 5～8 个航点，再到光伏场做小片区验证。
- [ ] 记录实际飞行时间、耗电量、照片位置和清晰度。按实际复用需要整理地图读取、规划、能耗和 KMZ 导出代码。

**验收** 完成获准的小规模任务，照片可定位到目标组件，实验记录能对应航线文件和设备。设备或场地条件缺失时，记录待验证项和已完成的离线结果。

## 第 1 周 · 当前练习

第 1 周的五个算法各自放在 `week01` 的子目录。每个演示脚本都包含自己的地图、搜索和动画，可直接运行，脚本开头有中文原理说明。同目录的测试覆盖该算法。

| 算法 | 脚本 |
| --- | --- |
| 二维 A* | [astar/animate_astar.py](week01/astar/animate_astar.py) |
| Dijkstra | [dijkstra/animate_dijkstra.py](week01/dijkstra/animate_dijkstra.py) |
| 三维 A* | [astar3d/animate_astar3d.py](week01/astar3d/animate_astar3d.py) |
| 二维 Theta* | [theta_star/animate_theta_star.py](week01/theta_star/animate_theta_star.py) |
| 三维 Theta* | [theta_star3d/animate_theta_star3d.py](week01/theta_star3d/animate_theta_star3d.py) |

`week01/grid.py` 包含首课地图与四邻接示例。地图坐标为从 0 开始的 `(行, 列)`，`#` 为障碍，每次上下左右移动一格。

在工作区根目录运行四邻接检查。

```powershell
python -B -m unittest week01.test_grid -v
```

已完成二维 A* 和 Dijkstra 的 Matplotlib 参考动画。在装有 Matplotlib 和 Pillow 的 Python 环境中，从工作区根目录运行。

```powershell
python -B -m week01.astar.animate_astar
python -B -m week01.dijkstra.animate_dijkstra
python -B -m week01.dijkstra.animate_dijkstra --save dijkstra.gif
```

三维 A* 示例的墙占据底部两层，并贯穿整个 Y 轴方向。最短路径需要爬升两格、沿 X 轴移动六格，再下降两格。

```powershell
python -B -m week01.astar3d.animate_astar3d
python -B -m week01.astar3d.animate_astar3d --save astar3d.gif
```

二维 Theta* 示例在首课地图中移除坐标 `(2, 3)` 的障碍，便于观察斜线捷径。同图上的四邻接 A* 路径长 8 格，Theta* 路径长约 7.24 格。

```powershell
python -B -m week01.theta_star.animate_theta_star
python -B -m week01.theta_star.animate_theta_star --save theta_star.gif
```

三维 Theta* 使用三维 A* 的同一张越墙地图。六邻接 A* 路径长 10 格，Theta* 通过两段斜线越墙，总长度约 7.21 格。

```powershell
python -B -m week01.theta_star3d.animate_theta_star3d
python -B -m week01.theta_star3d.animate_theta_star3d --save theta_star3d.gif
```

下面是二维 Dijkstra 和 A* 的验收用例。两个脚本的 `search(grid, start, goal)` 都返回路径和节点展开顺序。成功时路径包含首尾坐标，无路时路径为 `None`。

| 输入 | 预期 |
| --- | --- |
| 首课地图，从 `(0, 0)` 到 `(2, 4)` | 8 步，共 9 个坐标 |
| 起终点均为 `(0, 0)` | `[(0, 0)]` |
| 最后一行改为 `".#..."` | `None` |

## 第 2 周 · 采样规划与轨迹平滑记录

第 2 周的四个模块放在 `week02` 目录下，所有核心算法和单元测试均仅依赖 Python 标准库，绘图延迟导入 Matplotlib（建议使用已安装 `numpy`/`matplotlib`/`PIL` 的 Anaconda Python 运行可视化导出）。

| 模块 | 脚本 | 产物 |
| --- | --- | --- |
| 统一基准地图与精确净空 | [benchmark_map.py](week02/benchmark_map.py) | — |
| 二维 RRT* 与树生长动画 | [rrt_star/animate_rrt_star.py](week02/rrt_star/animate_rrt_star.py) | [rrt_star.gif](week02/outputs/rrt_star.gif) |
| 三次样条 / B 样条平滑与净空检测 | [smoothing/smooth_path.py](week02/smoothing/smooth_path.py) | [smoothing_clearance.png](week02/outputs/smoothing_clearance.png) |
| A* / Theta* / RRT* 固定种子对照 | [benchmark/compare_planners.py](week02/benchmark/compare_planners.py) | [benchmark_comparison.png](week02/outputs/benchmark_comparison.png) |
| 3D 基准场景、3D RRT* 与三算法 3D 对照 | [benchmark3d/compare_3d.py](week02/benchmark3d/compare_3d.py)、[benchmark3d/rrt_star3d.py](week02/benchmark3d/rrt_star3d.py) | [benchmark_3d_comparison.png](week02/outputs/benchmark_3d_comparison.png)、[rrt_star3d.gif](week02/outputs/rrt_star3d.gif)、[benchmark_3d_interactive.html](week02/outputs/benchmark_3d_interactive.html) |

**基准实验口径**
- 地图维度：`20 × 20` 栅格，物理尺寸 `20.0 m × 20.0 m`，分辨率 `1.0 m/格`；起点 `(1, 1)`，终点 `(18, 18)`。
- 障碍几何：障碍格 `(r, c)` 占据闭正方形 `[r-0.5, r+0.5] × [c-0.5, c+0.5]`，三算法与连续样条检测共用精确线段-AABB 净空口径。
- 随机种子：`0..9`（共 10 组）；RRT* 参数 `max_iter=1500`、`step_size=1.8`、`rewire_radius=3.5`。
- 求解时间口径：Python 3.13.5 下使用 `time.perf_counter()` 仅包覆单次纯 `search(...)` 调用（关闭历史记录，不含地图构造与绘图）。

**三算法对照结果（seeds `0..9`）**

| 算法 | 成功率 | 路径长度 mean ± std (m) | 路径长度 min..max (m) | 中位耗时 (ms) | 平均耗时 (ms) |
| --- | --- | --- | --- | --- | --- |
| A* | 10/10 (100%) | 50.00 ± 0.00 | 50.00 .. 50.00 | 0.63 | 0.65 |
| Theta* | 10/10 (100%) | 41.63 ± 0.00 | 41.63 .. 41.63 | 1.45 | 1.55 |
| RRT* | 10/10 (100%) | 39.30 ± 0.27 | 38.81 .. 39.79 | 727.39 | 722.13 |

**连续样条平滑与净空检查结果（安全裕度 `0.25 m`）**

| 曲线（基于 A* 简化折线） | 曲线长度 (m) | 最小净空 (m) | 无碰撞 (`>0`) | 满足安全裕度 (`>=0.25 m`) |
| --- | --- | --- | --- | --- |
| 原始 A* 折线 | 50.00 | 0.500 | 是 | 是 |
| 自然三次样条 | 53.21 | -0.487 | 否（急转过冲撞障/越界） | 否 |
| 三次 B 样条（未加密） | 38.41 | -0.404 | 否（拐角切角撞障） | 否 |
| 安全三次 B 样条（中点加密 `subdiv=2`） | 47.62 | 0.349 | 是 | 是 |

补充验证：基于 `clearance_margin=0.35 m`、`seed=42` 的 RRT* 路径（原长 `41.13 m`，最小净空 `0.357 m`），安全 B 样条（`subdiv=1`）输出平滑曲线长 `40.55 m`、最小净空 `0.258 m`，全程无碰撞且满足 `0.25 m` 安全裕度。

**三维扩展对照结果（14×10×7 体素，`1.0 m/体素`，起点 `(1, 2, 1)` → 终点 `(12, 7, 1)`，seeds `0..9`）**

| 三维算法 | 成功率 | 3D 航程 mean ± std (m) | 3D 航程 min..max (m) | 总爬升 (m) | 中位耗时 (ms) |
| --- | --- | --- | --- | --- | --- |
| 3D A*（复用 `week01`） | 10/10 (100%) | 22.00 ± 0.00 | 22.00 .. 22.00 | 2.00 | 1.16 |
| 3D Theta*（复用 `week01`） | 10/10 (100%) | 14.97 ± 0.00 | 14.97 .. 14.97 | 2.00 | 21.27 |
| 3D RRT*（`max_iter=1600, step=1.6, R=3.2`） | 10/10 (100%) | 14.47 ± 0.20 | 14.02 .. 14.70 | 1.86 | 258.21 |

**运行与验证命令**

```powershell
# 单元测试（默认 Python 3.12 零第三方依赖）
python -B -m unittest discover -s week01 -p "test_*.py" -v
python -B -m unittest discover -s week02 -p "test_*.py" -v

# 二维动画与图表导出（Anaconda Python）
D:\environment\anaconda3\python.exe -B -m week02.rrt_star.animate_rrt_star --seed 42 --save week02/outputs/rrt_star.gif
D:\environment\anaconda3\python.exe -B -m week02.smoothing.smooth_path --save week02/outputs/smoothing_clearance.png
D:\environment\anaconda3\python.exe -B -m week02.benchmark.compare_planners --save week02/outputs/benchmark_comparison.png

# 三维动画、3D 对比图与 Plotly 3D 交互网页导出（Anaconda Python）
D:\environment\anaconda3\python.exe -B -m week02.benchmark3d.rrt_star3d --seed 42 --save week02/outputs/rrt_star3d.gif
D:\environment\anaconda3\python.exe -B -m week02.benchmark3d.compare_3d --save week02/outputs/benchmark_3d_comparison.png --html week02/outputs/benchmark_3d_interactive.html
```

## 第 3 周 · 覆盖路径、TSP 与多架次规划记录

第 3 周三个模块位于 `week03/` 目录（并已统一接入 [planners/](planners/__init__.py)）：`cpp` 与 `tsp_ga` 仅依赖 Python 标准库，`vrp_ortools` 使用 Anaconda `base` 中安装的 `ortools 9.15.6755`。

| 模块 | 脚本 | 产物 |
| --- | --- | --- |
| 光伏方阵 2D CPP 与多架次切分 | [cpp/pv_cpp.py](week03/cpp/pv_cpp.py) | [cpp_heading_and_sorties.png](week03/outputs/cpp_heading_and_sorties.png) |
| 手写 GA（OX）与 2-opt 30 点 TSP | [tsp_ga/ga_tsp.py](week03/tsp_ga/ga_tsp.py) | [tsp_ga_convergence.png](week03/outputs/tsp_ga_convergence.png) |
| OR-Tools 100 点多架次与不对称 VRP | [vrp_ortools/multi_sortie_vrp.py](week03/vrp_ortools/multi_sortie_vrp.py) | [vrp_100pts_sorties.png](week03/outputs/vrp_100pts_sorties.png) |

**验收结果摘要**
- **光伏 2D CPP**（25° 倾斜不规则方阵 + 升压站禁飞区，`swath_spacing=12.0 m`，安全外扩 `buffer_m=2.0 m`）：
  - 显式 Boustrophedon 单元分解切出 **4 个无障碍子单元（C1–C4）**，单元内严格奇偶交替牛耕、单元间通过可见性图安全绕障。最优主航向角 `25°`（与阵列长边对齐）：总航程 `1754.5 m`（扫描 `1547.3 m`，空飞占比 `11.8%`）、`26` 次转弯、可飞区覆盖率 **`99.7%`**，全航段严格避开禁飞区及 2 m 缓冲；最差角 `110°` 总长 `1919.9 m`（空飞 `17.6%`，`40` 次转弯）。
  - 按 `max_sortie_length_m=950 m` 结合航带内二分精确预算断点插值，切分为 **3 个闭合架次**（`950.0 m`、`950.0 m`、`870.1 m`，含 **2 个精确断点**，总长 `2770.1 m`，相比仅按端点切分少 1 个架次并节省 `272.4 m`），所有扫描段 100% 完整飞行无漏扫；`150 m` 紧预算与禁飞区内起降点均准确报告不可行。
  - CLI 额外支持相机参数直连（`--altitude`、`--hfov`、`--side-overlap`）与主航向转弯惩罚（`--turn-penalty`）。
- **30 点 TSP（`seed=42`）**：纯手写 GA（OX + 倒置变异）收玫至 `1092.18 m`（相对参考最优 `Gap = +4.01%`），`NN + 2-opt` 与 `GA + 2-opt` 均达 `1050.08 m`（`0.00%`）。
- **OR-Tools 100 点多架次 VRP（`seed=42`，`max_sortie_cost=900 m`）**：自动求得 **5 个闭合架次**（`860.1 / 778.2 / 710.3 / 873.8 / 756.8 m`，总航程 `3979.13 m`），严格通过全点单次访问与浮点航程校验；12 点山地非线性坡度不对称算例正向能耗 `893.94` vs 反向 `1370.28`（反向惩罚 `+53.3%`）；`max_sortie_cost=200 m` 及 `max_vehicles=1` 均准确报告不可行。

**运行与验证命令**

```powershell
# 单元测试（Anaconda base 运行全部 89 项，含 OR-Tools VRP）
D:\environment\anaconda3\python.exe -B -m unittest discover -s week03 -p "test_*.py" -v
D:\environment\anaconda3\python.exe -B -m unittest planners.test_planners -v

# 导出第 3 周全部可视化图表
D:\environment\anaconda3\python.exe -B -m week03.cpp.pv_cpp --save week03/outputs/cpp_heading_and_sorties.png
D:\environment\anaconda3\python.exe -B -m week03.tsp_ga.ga_tsp --save week03/outputs/tsp_ga_convergence.png
D:\environment\anaconda3\python.exe -B -m week03.vrp_ortools.multi_sortie_vrp --save week03/outputs/vrp_100pts_sorties.png
```

## 参考资料

- [PythonRobotics 栅格搜索](https://github.com/AtsushiSakai/PythonRobotics/blob/master/docs/modules/5_path_planning/grid_base_search/grid_base_search_main.rst)
- [DJI Mavic 3 行业系列](https://enterprise.dji.com/mavic-3-enterprise)
- [DJI WPML 模板规范](https://developer.dji.com/doc/cloud-api-tutorial/en/api-reference/dji-wpml/template-kml.html)
- [DJI WPML 执行航线规范](https://developer.dji.com/doc/cloud-api-tutorial/en/api-reference/dji-wpml/waylines-wpml.html)
