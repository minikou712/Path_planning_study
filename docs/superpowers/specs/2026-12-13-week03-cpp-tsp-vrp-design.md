# 第 3 周：覆盖路径（CPP）、遗传算法 TSP 与 OR-Tools 多架次 VRP 设计文档

## 1. 意图与目标

完整覆盖 [PLAN.md](../../../PLAN.md) 中「第 3 周 · 覆盖路径（CPP）、TSP 与多架次规划」的 3 个核心任务与验收标准：

1. **光伏方阵二维覆盖路径规划（CPP）**：由航高、相机视场角（FOV）和旁向重叠率计算航带间距；在含内部禁飞障碍区的不规则光伏多边形上生成牛耕法（弓字形）扫描航线；遍历 `0°～180°` 主航向角量化对比总航程、转弯次数和空飞占比；按单架次最大航程切分为闭合架次。
2. **手写遗传算法（GA）解 30 点 TSP**：固定种子 30 点算例，手写锦标赛选择、顺序交叉（OX）、倒置/交换变异和精英保留，记录收敛曲线，并与 **2-opt 局部搜索**（及 GA+2-opt / OR-Tools 近似参考解）对比解质量差距（Gap%）。
3. **OR-Tools 100 点多架次 VRP 与不对称代价接口**：求解带单架次最大航程约束的 100 点闭合多架次巡检，验证每点恰好访问一次、起降闭合、不超上限；支持**不对称代价矩阵**（`cost[i][j] != cost[j][i]`）并用山地顺坡/逆坡小算例验证方向敏感性；对不可行实例显式报告不可行原因。
4. **复用封装**：将第 3 周核心函数以零侵入方式接入 `planners/`，且保持默认 Python 3.12（未装 `ortools`）下 `import planners` 零报错（`ortools` 仅在调用 VRP 求解器时延迟导入）。

### 非目标（Non-goals）
- 本期 CPP 仅做二维平面多边形覆盖与简单凸禁飞区绕避，不做三维山地仿地高程（第 5 周任务）。
- 不做时间窗（VRPTW）或动态充电站选址，聚焦单起降点（Depot）+ 单架次航程上限的闭合多架次规划。

---

## 2. 环境与依赖约束

- **核心零依赖原则**：
  - `week03/cpp/` 与 `week03/tsp_ga/` 核心算法及单元测试仅用 Python 标准库，默认 MSYS2 Python 3.12 可直接跑通 `unittest`。
  - `week03/vrp_ortools/` 依赖 `ortools`（安装到 Anaconda `base` 环境 `D:\environment\anaconda3\python.exe`）；其单元测试在 Anaconda `base` 运行，若在无 `ortools` 的 Python 3.12 下执行发现测试，使用 `unittest.skipUnless` 友好跳过并在文档注明运行命令。
- **绘图延迟导入**：所有 Matplotlib 绘图代码延迟导入，产物统一保存在 `week03/outputs/`。

---

## 3. 架构方案与目录结构

选择「独立子模块 + 统一接入 `planners/`」（延续 `week02/` 架构，相比单文件大脚本更易测试、复核与在后续周次复用）：

```text
week03/
├── __init__.py
├── cpp/
│   ├── __init__.py
│   ├── pv_cpp.py          # 航带间距计算、多边形扫描线裁剪、禁飞区绕避、主航向角优化、多架次切分与出图
│   └── test_cpp.py
├── tsp_ga/
│   ├── __init__.py
│   ├── ga_tsp.py          # 手写 GA（OX + 变异 + 精英）、2-opt、GA+2-opt 对照与收敛/路径图
│   └── test_ga_tsp.py
├── vrp_ortools/
│   ├── __init__.py
│   ├── multi_sortie_vrp.py # OR-Tools VRP（支持不对称代价矩阵、不可行检测、100点算例 + 坡度算例 + 出图）
│   └── test_vrp.py
└── outputs/
    ├── cpp_heading_and_sorties.png
    ├── tsp_ga_convergence.png
    └── vrp_100pts_sorties.png
```

---

## 4. 模块与算法详细设计

### 4.1 光伏方阵二维覆盖路径规划（`week03/cpp/pv_cpp.py`）

1. **航带间距计算（纯标准库）**：
   - `compute_swath_spacing(altitude_m: float, hfov_deg: float, side_overlap: float) -> float`
   - 公式：地面成像幅宽 `footprint = 2 * altitude_m * tan(radians(hfov_deg) / 2)`，有效航带间距 `spacing = footprint * (1 - side_overlap)`。
   - 示例默认参数（贴近 M3T 热成像普查口径）：`altitude_m = 35.0 m`，`hfov_deg = 48.0°`（约等效幅宽 `31.2 m`），`side_overlap = 0.70` → `spacing ≈ 9.35 m`（或演示中取 `spacing = 12.0 m` 使 `180 m × 120 m` 光伏方阵形成清晰可读的 10～14 条扫描带）。
2. **默认光伏场景**：
   - 不规则斜边光伏方阵外边界多边形 `PV_POLYGON`（约 `180 m × 120 m` 的倾斜梯形/五边形，主阵列倾角约 `25°`），内含 1 个矩形/凸多边形禁飞障碍区 `NO_FLY_ZONES`（模拟升压站/高压塔禁飞区），起降点 `DEPOT = (0.0, 0.0)`。
3. **扫描线生成与禁飞区避让**：
   - 将外边界多边形与所有禁飞区整体旋转 `-heading_deg`，使扫描线水平平行于 X 轴；
   - 按步距 `swath_spacing` 生成水平扫描线 `y = y_min + spacing/2, ...`；
   - 计算每条扫描线与外多边形的交点区间，再对每个**按 `buffer_m = 2.0 m` 安全外扩后的禁飞区**求交区间并做**一维区间差集（interval subtraction）**，得到严格满足安全净空的合法扫描子段；
   - 交替按左右牛耕法（Boustrophedon）串联各扫描段；任意相邻航点连线若会穿过外扩禁飞区，沿外扩禁飞区边界凸角顺/逆时针最短绕行，确保扫描段与过渡段全程距原始禁飞区净空 `>= buffer_m`（零侵入）；
   - 旋转回世界坐标系，统计：有效扫描总长 `sweep_length_m`、转弯/过渡空飞总长 `transition_length_m`、总航程 `total_length_m`、转弯次数 `turn_count`、空飞占比 `deadhead_ratio` 以及采样网格覆盖率 `coverage_ratio`（在可飞区域 `PV_POLYGON \ buffered_NFZ` 上按规则采样网格计算，判定每个采样点到最近扫描段的距离是否 `<= coverage_radius`：默认取 `swath_spacing / 2` 校验航带间距覆盖，传入相机幅宽 `footprint_m` 时可同步输出传感幅宽覆盖率）。
4. **主航向角优化**：
   - `optimize_heading(polygon, no_fly_zones, swath_spacing, *, angle_step_deg=5.0, depot=None) -> HeadingSweepResult`
   - 遍历 `0°, 5°, ..., 175°`，返回最优航向角与全部角度的统计曲线（直观展示为何「沿光伏长边/组件排向飞」比垂直排向大幅减少转弯与空飞）。
5. **单架次最大航程切分**：
   - `split_cpp_into_sorties(waypoints, depot, max_sortie_length_m, no_fly_zones=()) -> SortieSplitResult`
   - 沿覆盖航线逐段累加航程（含飞出、覆盖、返航安全闭合校验），一旦加入下一段会导致「当前已飞 + 下一段 + 返回起降点」超过 `max_sortie_length_m`，立即切分闭合返航并开启新架次；若单个航点往返本身就超上限，标记 `feasible=False` 并报告原因。
6. **可视化（`cpp_heading_and_sorties.png`）**：
   - 3 联图：左图 = 0°～175° 主航向角 vs 总航程与转弯次数曲线（标出最优角 vs 最差角）；中图 = 最优角 vs 次优/垂直角扫描线对比；右图 = 按单架次最大航程切分后的彩色闭合多架次覆盖航线（标注禁飞区与起降点）。

### 4.2 手写遗传算法（GA）与 2-opt 解 30 点 TSP（`week03/tsp_ga/ga_tsp.py`）

1. **固定种子 30 点实例**：
   - `generate_pv_fault_points(n=30, seed=42, width=300.0, height=200.0)`：生成固定可复现的 30 个光伏故障巡检点，起降点 `depot_idx = 0`（默认 `(0.0, 0.0)`）。
2. **手写 GA 核心（纯标准库）**：
   - `solve_tsp_ga(points_or_matrix, *, pop_size=120, generations=350, crossover_rate=0.90, mutation_rate=0.20, elite_size=4, tournament_k=4, seed=42, local_search_2opt=False) -> TSPResult`
   - 染色体编码：固定 `0` 为起点，对 `1..n-1` 排列编码；
   - 算子：锦标赛选择 + **顺序交叉（Order Crossover, OX）** + 混合变异（段倒置 inversion + 随机交换 swap）+ 精英保留；
   - 记录每代最优路径长度 `best_history` 与种群平均长度 `mean_history`。
3. **2-opt 局部搜索与对照基线**：
   - `two_opt_improve(tour, dist_matrix) -> list[int]`：经典 2-opt 拆边重连直至局部最优；
   - 同场对比 3 种求解策略：
     1. 纯手写 GA；
     2. 贪心最近邻 + 2-opt（作为快速局部搜索基线）；
     3. Memetic GA（GA + 2-opt 精修，以及可选与 OR-Tools 30 点单架次解对比计算 `Gap%`）。
4. **可视化（`tsp_ga_convergence.png`）**：
   - 双联图：左图 = GA 每代最优/均值收敛曲线 + 2-opt 与 GA+2-opt 水平基线对比；右图 = 30 点闭合巡检路线对比（纯 GA vs GA+2-opt，标注 `Gap%`）。

### 4.3 OR-Tools 100 点多架次 VRP 与不对称代价（`week03/vrp_ortools/multi_sortie_vrp.py`）

1. **通用不对称代价矩阵求解接口**：
   - `solve_multi_sortie_vrp(cost_matrix, *, depot=0, max_sortie_cost, max_vehicles=None, scale=100, time_limit_s=5.0, fixed_vehicle_cost=1000.0) -> VRPResult`
   - `cost_matrix` 为任意 `N × N` 浮点矩阵，**天然支持不对称代价 `cost[i][j] != cost[j][i]`**（转整数时乘 `scale=100` 保留 0.01 m / 0.01 单位精度，避免浮点截断失真）；
   - 通过 `RoutingModel` + `AddDimension` 添加每架次累计代价维度，设置 `SetSpanUpperBoundForVehicle`（或 `CumulVar.SetMax`）严格限制单架次最大航程；通过 `SetFixedCostOfAllVehicles` 鼓励使用最少必要架次数（架次数由实例和约束自动决定，不做硬编码）。
   - **不可行预检与报告**：
     - 预检任意节点 `i` 的最小单点往返代价 `cost[depot][i] + cost[i][depot] > max_sortie_cost` 时，直接返回 `feasible=False` 与清晰 `reason`（如 `"Node 42 round-trip 642.5m exceeds max_sortie_cost 500.0m"`）；
     - 若求解器在 `max_vehicles` 或时间限制内未找到可行解，同样返回 `feasible=False` 及状态说明。
   - **结果严格自检函数 `verify_vrp_solution(result, cost_matrix, depot, max_sortie_cost)`**：校验每个非起降点恰好访问一次、每架次起止均为 `depot`、每架次实际累计浮点代价 `<= max_sortie_cost + 1e-6`。
2. **三大验收场景**：
   - **主场景（100 点对称多架次）**：`seed=42`，100 个光伏故障点（范围 `500 m × 400 m`，起降点在中心 `(250, 200)`），`max_sortie_cost = 900.0 m`，自动求得最少架次闭合巡检路线；
   - **不对称代价算例（山地顺坡/逆坡非对称能耗验证）**：
     - **数学口径说明**：在闭合回路上，纯线性高程差代价（`a·max(0, Δz) + b·max(0, -Δz)`）因总爬升恒等于总下降，整圈反转总代价相同。为真实体现山地无人机「陡坡爬升功率非线性飙升、缓坡盘旋爬升+陡坡下降更省电」的物理特性，本算例采用**坡度非线性爬升代价**：
       `cost[i][j] = dist_2d + 4.0 * max(0, dz) + 25.0 * (max(0, dz) ** 2) / max(dist_2d, 1.0) + 0.5 * max(0, -dz)`
     - 在含陡坡与缓坡环线的 12 点山地算例上验证：OR-Tools 求解出的闭合路线在方向上严格优于其反转路线（`cost(opt) < cost(reversed(opt))`），且显著优于纯二维欧氏距离最优解的能耗代价。
   - **不可行实例验证**：将 `max_sortie_cost` 设为小于最远点往返距离（如 `200.0 m`），验证返回 `feasible=False` 及原因。
3. **可视化（`vrp_100pts_sorties.png`）**：
   - 双联图：左图 = 100 点各架次彩色闭合巡检路线图（图例标出每架次点数与航程 / 上限）；右图 = 各架次航程利用率柱状图（标出 `max_sortie_cost` 红线）+ 附带斜坡不对称算例摘要。

---

## 5. 验收与验证策略

1. **单元测试**：
   - MSYS2 Python 3.12：`python -B -m unittest discover -s week03 -p "test_*.py" -v`（CPP + GA-TSP 全通过，VRP 测试在无 `ortools` 时优雅跳过）；
   - Anaconda `base`（安装 `ortools` 后）：`D:\environment\anaconda3\python.exe -B -m unittest discover -s week03 -p "test_*.py" -v`（全部 3 个子模块 100% 通过）以及全仓库 `planners` + `week01` + `week02` 回归通过。
2. **图像验收**：在 `week03/outputs/` 生成 3 份高清 PNG，并用 `read_file` 逐一人工检视排版与清晰度；将实际指标、种子、约束与运行命令记录回 `PLAN.md` 和 `README.md`。
3. **独立代码复核**：全部完成后派发独立 Pro 评审检查 `week03/` 与 `planners/` 新增接口，按 TDD 修复全部 Critical/Important 问题。
