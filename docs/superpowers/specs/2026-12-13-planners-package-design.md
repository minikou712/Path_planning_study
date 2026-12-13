# 第 1–2 周算法统一封装包（`planners/`）设计文档

## 1. 目标与范围
在**不修改 `week01/` 和 `week02/` 现有代码**的前提下，在仓库根目录新增零第三方依赖的统一封装包 `planners/`，将第 1 周和第 2 周实现的二维/三维路径规划、样条平滑与净空检测能力封装为接口一致、易于复用的标准函数，供第 3–10 周任务与外部脚本直接调用。

## 2. 核心设计（已确认方案 1）
- **目录结构**：
  - `planners/__init__.py`：扁平重导出全部公开函数、常量与结果类型；
  - `planners/types.py`：`PlanResult`、`SmoothResult`、二维/三维栅格规范化与合法性校验（兼容 `list[str]` 与 `tuple[str, ...]`）；
  - `planners/grid2d.py`：`dijkstra_2d`、`astar_2d`、`theta_star_2d`、`rrt_star_2d`、`plan_2d`，以及 `point_clearance_2d`、`segment_clearance_2d`、`segment_is_free_2d`；
  - `planners/grid3d.py`：`astar_3d`、`theta_star_3d`、`rrt_star_3d`、`plan_3d`，以及 `point_is_free_3d`、`segment_is_free_3d`；
  - `planners/smoothing.py`：`smooth_path`、`check_clearance_2d`、`simplify_path`；
  - `planners/test_planners.py`：零第三方依赖单元测试。
- **统一返回与边界契约**：
  - 所有 2D/3D 规划函数返回不可变 `PlanResult`（`method`、`dimension`、`path`、`length_m`、`climb_m`、`elapsed_ms`、`expanded_count`、`resolution_m`、`raw`、`success` 属性）；
  - 所有图搜索与采样规划函数对越界或落在障碍物内的起终点统一返回 `PlanResult(..., path=None, ...)`（`success == False`），不会抛异常或返回非法路径；
  - 支持传入 `list[str]` 或 `tuple[str, ...]` 地图；对空地图、不规则锯齿地图、`resolution_m <= 0` 或未知 `method` 抛出清晰的 `ValueError`。
