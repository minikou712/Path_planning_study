"""运行论文融合后的山地光伏故障巡检实验。

标准库环境可以用 --matrix-only 导出安全有向能耗矩阵摘要。
完整多架次求解使用 Anaconda base 中的 OR-Tools。
"""

import argparse
from dataclasses import asdict
import json
from pathlib import Path

from week04.mission import build_inspection_mission, solve_sorties, verify_sortie_result
from week04.mountain_pv_scene import build_scene


def build_report(mission, result=None, solver_error: str | None = None) -> dict:
    matrix = mission.cost_matrix_wh
    finite = [value for row in matrix for value in row if value < float("inf")]
    positive = [value for value in finite if value > 0.0]
    report = {
        "scene": mission.scene.summary(),
        "energy_model": asdict(mission.config.energy),
        "sortie_budget_wh": mission.sortie_budget_wh,
        "mission": {
            "node_count": mission.node_count,
            "directed_edge_count": len(finite),
            "min_edge_wh": min(positive) if positive else 0.0,
            "max_edge_wh": max(finite) if finite else 0.0,
            "detour_edge_count": sum(
                not route.direct
                for row in mission.routes
                for route in row
                if route.start != route.end
            ),
        },
    }
    if solver_error is not None:
        report["solver_error"] = solver_error
    if result is not None:
        sortie_reports = []
        for sortie in result.sorties:
            edges = [
                mission.routes[start][end].energy
                for start, end in zip(sortie.nodes, sortie.nodes[1:])
            ]
            valid_edges = [edge for edge in edges if edge is not None]
            sortie_reports.append({
                **asdict(sortie),
                "components_wh": {
                    "hover": sum(edge.hover_wh for edge in valid_edges),
                    "horizontal_drag": sum(edge.horizontal_drag_wh for edge in valid_edges),
                    "vertical": sum(edge.vertical_wh for edge in valid_edges),
                    "acceleration": sum(edge.acceleration_wh for edge in valid_edges),
                    "power_floor_clamp": sum(edge.clamp_wh for edge in valid_edges),
                    "turn": sum(edge.turn_wh for edge in valid_edges),
                },
            })
        report["solver"] = {
            "feasible": result.feasible,
            "reason": result.reason,
            "elapsed_ms": result.elapsed_ms,
            "total_cost_wh": result.total_cost,
            "sorties": sortie_reports,
        }
        report["sortie_verification"] = verify_sortie_result(mission, result)
    return report


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--faults", type=int, default=60)
    parser.add_argument("--time-limit", type=float, default=4.0)
    parser.add_argument("--max-vehicles", type=int)
    parser.add_argument("--matrix-only", action="store_true")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args(argv)

    scene = build_scene(seed=args.seed, n_faults=args.faults)
    mission = build_inspection_mission(scene)
    result = None
    solver_error = None
    if not args.matrix_only:
        try:
            result = solve_sorties(
                mission,
                max_vehicles=args.max_vehicles,
                time_limit_s=args.time_limit,
            )
        except ImportError as exc:
            solver_error = str(exc)

    report = build_report(mission, result, solver_error)
    payload = json.dumps(report, ensure_ascii=False, indent=2)
    if args.output is None:
        print(payload)
    else:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(payload + "\n", encoding="utf-8")
        print(f"saved {args.output}")
    if solver_error is not None and not args.matrix_only:
        return 2
    if result is not None and not result.feasible:
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

