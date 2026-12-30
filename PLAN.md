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
- [x] 已确认目标机型为普通版 DJI Mavic 3，使用 DJI Fly。
- [ ] 记录遥控器、固件和 DJI Fly 版本，并用设备本身创建最小航线以检查兼容性。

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

- [x] 精读并建档 CAPG（IEEE RA-L 2025）与 Di Franco & Buttazzo（JIRS 2016）两篇互补研究，记录目标函数、约束、参数、基线及论文未公开的数据。
- [x] 用 Python 和 Plotly 构建可交互的山地光伏场，包含高程、光伏板阵列、障碍和禁飞区、60 个模拟故障点以及起降点。

**验收** 用固定种子可重建场景，在三维视图中能识别障碍和巡检点，并能说明复现实验所用数据与原论文数据的关系。

### 第 5 周 · 复现能耗和地形约束

- [x] 将三维规划与 GA 串联，按论文实现地形净空约束和能耗模型，记录单位与参数来源。若模型区分爬升与下降，按方向分别计算两点间的通行代价。
- [x] 保留距离最优基线；将第 3 周的二维 CPP 升级至山地高程面，对比沿等高线与跨坡向覆盖飞行的总爬升和能耗差异。

**验收** 生成覆盖 60 个模拟故障点的安全可行路线，记录各段的距离、爬升与能耗估算，并能报告无法连通的点对。

### 第 6 周 · 对照实验与报告

- [x] 种子 42–51 的 10 个合成场景分别运行 5 种覆盖方案和 5 档 GA 能耗权重，共 100 次。按场景配对统计达标率、总航程、总爬升、总转角、覆盖率、模型估计能耗和耗时。
- [x] 独立检验高度量化、ATSP 转场排序、转弯定价，以及 60 点故障复查中的能耗权重。已保存 [配置与原始数据](week06/outputs/results.json)、[覆盖对照](week06/outputs/coverage.png)、[消融热图](week06/outputs/ablation.png) 和 [GA 收敛曲线](week06/outputs/convergence.png)。

**验收** 已按保存的配置复跑，除计时外，逐场景指标、巡检顺序和每代最优值完全一致。覆盖率 ≥ 97%、单架次 ≤ 383.6 Wh 时，完整 CAPG 达标 10/10，跨坡弓字形达标 6/10。全样本配对平均节能 9.22%，双方达标样本为 3.91%。[实验报告](week06/outputs/report.md) 记录了合成地形、能耗估算与原论文的差异，现场耗电与影像质量待外场核验。

### 第 6.5 周 · 黄山地形上的 CAPG 论文复现

- [x] 从作者发布的 AW3D30 黄山高程与选区规则重建 20 个地块，极缓、低、中、高起伏各 5 个。记录原始行列、经纬度边界、高程标准差与缺测填充值数量。[地块清单](week06_5/outputs/areas.json)
- [x] 跑通作者 CAPG、均匀网格、自适应弓字形和两项消融。将网格水平视场单独从默认的 90° 改为 60°，网格覆盖率由 80.37% 升至 97.10%，CAPG 对网格的配对节能率由 10.46% 变为 35.91%。
- [x] 按 97%、98%、99% 三档目标统一相机、曝光和补扫验收，比较 1、5、10 m 高度容差、最近格点与双线性取高、基元平滑和转弯功耗。[覆盖对照](week06_5/outputs/savings.png) · [消融](week06_5/outputs/ablation.png)

**验收** 已归档 400 条闭合航迹及计算参数。统一 98% 目标下，相对网格和弓字形平均节能 29.87% 和 27.22%。第 6 周转弯模型下，极缓档相对弓字形平均多耗 1.85%。结果为公开地表上的模拟估算。连续航段检查见第 7 周，实际组件成像待外场核验。[实验报告](week06_5/outputs/report.md)

## 第三阶段 · 真实地理数据与 DJI 对接

### 第 7 周 · 坐标、地形和航点姿态

- [x] 复用黄山 20 个地块，读取原始 GeoTIFF 和带来源的 WGS84 巡检点 CSV。按像元中心恢复经纬度，转换至 UTM 50N。源图采样约 30 m，垂直基准和高程精度待核实。[数据记录](week07/outputs/metadata.json)
- [x] 为每个地块的 98% 目标 CAPG 航迹输出高程、真北偏航和云台俯仰，共 53,651 个航点。支持正射与指定目标斜视。[航点明细](week07/outputs/waypoints.csv) · [模拟巡检](week07/inspection.csv)

**验收** 已复核 400 条航迹的 1,205,057 个航段，含返航。WGS84 与 UTM 数值往返误差最大约 3.46×10⁻⁹ m。按 25 m 仿真净空，380 条通过，已知最低净空 36.82 m。`low_04` 的 21 个原始缺测像元影响 20 条航迹、1,105 段，净空无法确认。独立 CSV 示例检出两端离地均为 50 m、途中仅余 5.30 m 的返航段。[交互核验](week07/outputs/viewer.html) · [汇总](week07/outputs/routes.csv) · [异常](week07/outputs/issues.csv)

### 第 8 周 · WPML 航线导出与导入

- [x] 使用 `xml.etree.ElementTree` 和 `zipfile` 将第 7 周航点导出为 WPML 1.0.2。按消费版御 3 和 DJI Fly 生成 [3 点最小闭环](week08/outputs/mavic3/minimal.kmz) 与 [7 点拍照闭环](week08/outputs/mavic3/camera.kmz)，另支持 M3E、M3T 的 Pilot 2 模板。
- [x] 按原始索引分段，检查相对起飞点高度、顺序动作、共享点拍照去重与闭环。回读每份 KMZ 并对照源数据。[地块结果](week08/outputs/mavic3/routes.csv) · [分段清单](week08/outputs/mavic3/segments.csv)
- [ ] 对照目标设备原生 KMZ 核实机型编号、模板结构、高度模式和动作。记录遥控器、固件、应用版本及设备端打开结果。

**离线验收** 19 个地块生成 1,176 个模拟闭环，保留 41,218 次曝光。按各段模拟起飞基准还原航高，复核 101,870 个航段，已知最低净空 39.38 m。`low_04` 有 64 段缺测，整条跳过。各段采用单独的模拟起飞位置，实际起降、自动返航、续航和设备兼容性待核验。[生成与检查方法](README.md#11-第-8-周御-3-航线导出)

## 第四阶段 · 预演与外场

### 第 9 周 · 离线预览与任务预演

- [x] 逐份回读普通版御 3 的 1,176 个分段 KMZ 和两份独立样件，完成起降、转弯、偏航、云台、拍照和原路返航的离线预演。[三维回放](week09/outputs/replay.html) · [预演记录](week09/outputs/report.md)
- [x] 接入静态三维障碍物检查，在独立的[模拟线缆对照](week09/outputs/replay.html#obstacles)中验证连续碰撞检测与局部绕行。原有 7 点路径两次穿线，9 点候选保留原拍照位置，计划路径冲突降为 0，提前直返仍有 1 处冲突。黄山批次现场实体障碍物状态为 `unchecked`。
- [x] 按原始 DSM 复核计划航段与提前直线返航，保存预计时间、电量和未验证项。生成 [Google Earth 预览包](week09/outputs/earth_preview.kmz)，已通过 OGC KML 2.2 结构校验。[任务清单](week09/outputs/missions.csv) · [逐航段记录](week09/outputs/legs.zip)
- [ ] 本机未检测到 Google Earth Pro，客户端显示待复核。待有实地资料后核查起降面、障碍物、禁飞区和设备实际转弯及返航轨迹。
- [ ] 用户手册及发布记录未确认整条外部 KMZ 的设备仿真能力。待取得实际遥控器、固件和 DJI Fly 版本后核实设备执行及原生航线兼容性。

**离线验收** 101,870 个计划空中航段的最低净空为 39.38 m。按 120 m 直返情景预演，125 个闭环存在低于 25 m 的触发点，3 个闭环的直线路径与地表相交。批次单个闭环预计耗时中位数为 618.10 秒，耗电中位数为 20.09 Wh。7 点拍照样件预计用时 92.28 秒、耗电 3.14 Wh，留作外场对照。

### 第 9.5 周 · 复杂山地光伏场三维避障与安全返航优化

- [x] 复用黄山 19 个有效地块、20 条高风险 CAPG 分段。叠加模拟树木、建筑、杆塔、下垂电缆和光伏板，分别保存来源、参数和种子。[场景](week09_5/outputs/scenes.json)
- [x] 比较直接飞行、垂直越障、水平绕障、3D A\*、Theta\*、RRT\*。用 1、3、5 m 缓冲统计连续冲突、航点、转弯、耗电、漏拍与曝光足迹。[避障记录](week09_5/outputs/avoidance.csv) · [对比图](week09_5/outputs/comparison.png)
- [x] 从避障后 956 个去程点分别评估定高、原路、仿地与三维绕障返航，按 99 点预算和预计耗电选路。预留 20% 电量，复核五档初始电量的提前返航条件。[实验报告](week09_5/outputs/report.md) · [交互预演](week09_5/outputs/report.html#battery)

**离线验收** 3 m 缓冲下，Theta\* 配原路返回有 20 条通过几何复核，11 条符合点数预算。改用逐点择优返航后，满电模拟能完成 20 条去程并返航，漏拍 27 / 759 次。三维独立搜索在 4 处未找到路径，原路返回通过。现场障碍与设备表现留到第 10 周核验。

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

```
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
- **30 点 TSP（`seed=42`）**：纯手写 GA（OX + 逆转/交换变异）收敛至 `1066.64 m`（适应度 `0.000938`，相对多起点 2-opt 参考最优 `Gap = +1.58%`），`NN + 2-opt`、`2-opt (20x)` 与 `GA + 2-opt` 均达 `1050.08 m`（`0.00%`）；提供闭合合法性自检 `verify_tsp_tour`、可切换 `inversion`/`swap`/`mixed` 变异及完整 CLI 调参选项。
- **OR-Tools 100 点多架次 VRP（`seed=42`，`max_sortie_cost=900 m`）**：自动求得 **5 个闭合架次**（`860.1 / 778.2 / 710.3 / 873.8 / 756.8 m`，总航程 `3979.13 m`），严格通过全点单次访问与原始浮点航程校验；4 点最小对照算例验证纯线性高程差单环守恒（`401.42 vs 401.42`）而非线性陡坡（`531.07 vs 913.42`）与高空风切变（`419.78 vs 383.06`）打破对称；12 点山地非线性坡度不对称算例正向能耗 `893.94` vs 反向 `1370.28`（反向惩罚 `+53.3%`）；`max_sortie_cost=200 m` 及 `max_vehicles=1` 均准确报告不可行。

**运行与验证命令**

```powershell
# 单元测试（Anaconda base 运行全部 95 项，含 OR-Tools VRP）
D:\environment\anaconda3\python.exe -B -m unittest discover -s week03 -p "test_*.py" -v
D:\environment\anaconda3\python.exe -B -m unittest planners.test_planners -v

# 导出第 3 周全部可视化图表
D:\environment\anaconda3\python.exe -B -m week03.cpp.pv_cpp --save week03/outputs/cpp_heading_and_sorties.png
D:\environment\anaconda3\python.exe -B -m week03.tsp_ga.ga_tsp --save week03/outputs/tsp_ga_convergence.png
D:\environment\anaconda3\python.exe -B -m week03.vrp_ortools.multi_sortie_vrp --save week03/outputs/vrp_100pts_sorties.png
```

## 第 4 周 · 论文融合山地光伏任务基线

第 4 周在 [week04/mountain_pv_scene.py](week04/mountain_pv_scene.py) 的合成山地场景上接入两篇论文的共享约束，形成了统一能耗引擎和故障点巡检任务适配层。

| 模块 | 作用 | 文件 |
| --- | --- | --- |
| CAPG 四分量能耗 | 悬停、水平阻力、爬升/下降不对称功率、加减速和最低功率截断，能量统一输出为 Wh | [week04/energy_model.py](week04/energy_model.py) |
| 转弯与电池约束 | 计入航向变化能耗，单架次预算默认使用 548 Wh × 70% = 383.6 Wh | [week04/energy_model.py](week04/energy_model.py) |
| 山地安全转场 | 直线不可行时升至高空，使用禁飞区角点可见性图绕行，再逐段复核地形、障碍物和禁飞区净空 | [week04/mission.py](week04/mission.py) |
| 多架次巡检 | 将 61 个节点转换为有向瓦时矩阵，复用 Week 3 OR-Tools VRP 在电池预算下求解闭合架次 | [week04/mission.py](week04/mission.py) |

**当前固定种子验收结果**

- seed=42、60 个故障点生成 61 个任务节点和 3,660 条有向可行边。
- 其中 2,200 条边使用高空可见性图绕行，所有边通过独立净空复核。
- Anaconda base 中使用 OR-Tools 求解，time_limit=2 s 时得到 1 条闭合架次，总能耗约 107.89 Wh，低于 383.6 Wh 的单架次预算。
- 该场景使用合成地形和默认机理参数，数值用于算法回归与消融，不代表论文中的实测飞行结果。

**运行与验证命令**

```powershell
# 标准库环境导出有向能耗矩阵摘要
python -B -m week04.run_mountain_mission --matrix-only --output week04/outputs/mountain_mission_matrix.json

# Anaconda base 环境求解电池约束多架次任务
D:\environment\anaconda3\python.exe -B -m week04.run_mountain_mission --time-limit 4 --output week04/outputs/mountain_mission.json

# 第 4 周测试
python -B -m unittest discover -s week04 -p "test_*.py" -v
```

## 第 5 周 · 山地覆盖与故障点复查实验

### 山地覆盖

固定种子 `42`，在第 4 周的 400 m × 400 m 合成场景中比较从同一起降点出发并返航的两条路线。扫描、转场、起降均计入里程、爬升和能耗。起降垂线外的地形净空要求为 8 m，每 1 m 采样核验，实体障碍和无限高禁飞区按 3 m 缓冲做整段相交检测。两条航线又通过了 0.25 m 步长的测试复核。

| 方法 | 扫描段数量 | 总航程 (m) | 扫描爬升 (m) | 全程爬升 (m) | 估算能耗 (Wh) | 覆盖率 | Wh / 覆盖公顷 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 等高线 CAPG | 38 | 7553.15 | 0.00 | 144.50 | 374.11 | 97.12% | 25.61 |
| 跨坡弓字形 CPP | 22 | 7201.03 | 431.37 | 528.86 | 370.28 | 99.69% | 24.69 |

覆盖率按可巡检地表的水平投影估算。剔除实体障碍和禁飞区的缓冲投影后，共有 150,412 个 1 m² 网格。扫描航点以实际离地高度计算矩形足迹，横幅沿北向，纵幅沿东向。每个格心命中一次即计入，转场和起降时关闭相机。等高线覆盖 146,087 格，弓字形覆盖 149,950 格。两种方法都达到 97% 的覆盖目标。此指标衡量可巡检面积，逐块组件成像质量需另行评估。

- **等高线**。按 Shao 等 CAPG 精读笔记对 4 m DEM 做可分离高斯平滑，以 1 m 等高距用 Marching Squares 提取候选线。对未覆盖格心随机选种，在最近候选线上双向生长，新增占比阈值 20%，最长 800 m，连续 50 次失败时停止。飞行高程按 5 m 量化。用 OR-Tools 的有向转场能耗选取各基元的方向和顺序。为便于重现，使用贪心下降局部搜索。标准库环境使用贪心定向与有向 2-opt，具体排序方式见 JSON 中的 `routing`。
- **弓字形**。复用第 3 周 Boustrophedon 单元分解，固定东西向，按 20% 旁向重叠得到 27.71 m 航带间距。两种方法均用 30 m 目标离地高度、60° × 45° 相机，水平采样间距最大 4 m。航高、重叠率、采样步长与净空为本次仿真设定。
- **能耗**。悬停 600 W、水平阻力系数 5.5 W·s²/m²、上升与下降系数 250 / 130 W·s/m、下限 300 W 来自 CAPG 精读笔记。水平速度上限 5 m/s，模拟垂直速度上限 1 m/s。连续扫描按正动能增量计加速项，转向按 Di Franco 与 Buttazzo 的角度耗时模型，模拟参数取 600 W 与 45°/s。基元排序使用转场代价，最终核算整条航线并补入接点转弯。CAPG 的转弯项为 47.97 Wh，弓字形为 14.44 Wh。两条路线的估算能耗均在 383.6 Wh 预算内。

### 60 个故障点复查

用同一组 61 个节点和安全航迹，分别按三维航程和有向 Wh 边权运行第 3 周 GA + 2-opt。种群 80，迭代 100 代，固定种子 42。两组启发式解都从起降点出发、各访问 60 个拍照点一次并返航。距离目标得到 2343.61 m、124.74 Wh，能耗目标得到 2295.23 m、120.36 Wh。每条边按停拍后重新起步核算，完整回路另计拍照点航向变化。报告保留不可连通点对、访问顺序、每段距离、爬升及能耗。节点 0 是起降点，节点 1～60 按 `panel_ids` 的顺序映射。

实验产物见 [覆盖航线与高程剖面](week05/outputs/coverage_comparison.png)、[覆盖配置与能耗分解](week05/outputs/coverage_comparison.json)、[故障巡检逐段报告](week05/outputs/inspection_comparison.json)。结果限于这组合成地形和参数，多种子统计见第 6 周计划。

```powershell
D:\environment\anaconda3\python.exe -B -m week05.compare_coverage --output week05/outputs/coverage_comparison.json --save week05/outputs/coverage_comparison.png
D:\environment\anaconda3\python.exe -B -m week05.compare_inspection --output week05/outputs/inspection_comparison.json
D:\environment\anaconda3\python.exe -B -m unittest discover -s week05 -p "test_*.py" -v
```

## 参考资料

- [PythonRobotics 栅格搜索](https://github.com/AtsushiSakai/PythonRobotics/blob/master/docs/modules/5_path_planning/grid_base_search/grid_base_search_main.rst)
- [DJI Mavic 3 行业系列](https://enterprise.dji.com/mavic-3-enterprise)
- [DJI WPML 模板规范](https://developer.dji.com/doc/cloud-api-tutorial/en/api-reference/dji-wpml/template-kml.html)
- [DJI WPML 执行航线规范](https://developer.dji.com/doc/cloud-api-tutorial/en/api-reference/dji-wpml/waylines-wpml.html)
