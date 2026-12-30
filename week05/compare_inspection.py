"""同一个山地场景上，比较距离和有向能耗两种 GA 排序目标。"""

import argparse
import json
from pathlib import Path

from week03.tsp_ga.ga_tsp import solve_tsp_ga, verify_tsp_tour
from week04.energy_model import path_energy
from week04.mission import MissionConfig, build_inspection_mission, verify_mission_edges
from week04.mountain_pv_scene import build_scene


def summarize_tour(mission, tour):
    ok, reason = verify_tsp_tour(tour, mission.node_count)
    if not ok:
        raise ValueError(reason)
    waypoints = [mission.scene.depot]
    legs = []
    for i, j in zip(tour, tour[1:]):
        points = list(mission.routes[i][j].waypoints)
        if i == 0:
            points.insert(0, mission.scene.depot)
        if j == 0:
            points.append(mission.scene.depot)
        waypoints.extend(points[1:])
        energy = path_energy(points, mission.config.energy)
        legs.append(dict(start=i, end=j, distance_m=energy.distance_m,
                         climb_m=sum(s.climb_m for s in energy.segments), energy_wh=energy.total_wh))
    # 每点停拍，沿用第 4 周独立起步模型。完整航迹补计拍照点进出航向间的转弯。
    total = path_energy(waypoints, mission.config.energy)
    return dict(tour=tour, distance_m=total.distance_m, climb_m=sum(s.climb_m for s in total.segments),
                total_turn_deg=total.total_turn_deg, turn_wh=total.turn_wh,
                energy_wh=total.total_wh, junction_turn_wh=total.turn_wh - sum(
                    mission.routes[i][j].energy.turn_wh for i, j in zip(tour, tour[1:])),
                within_sortie_budget=total.total_wh <= mission.sortie_budget_wh, legs=legs)


def prepare_inspection(scene, safety=None):
    if not scene.faults:
        raise ValueError('GA 巡检至少需要一个故障点')
    safety = safety or MissionConfig(min_terrain_clearance_m=8, sample_step_m=1, cruise_extra_m=0)
    x, y, _ = scene.depot
    launch = (x, y, scene.eval_terrain_z(x, y) + scene.config.h_mount + scene.config.inspect_offset)
    if not scene.is_segment_safe(scene.depot, launch, obstacle_margin=safety.obstacle_margin_m,
                                 nfz_margin=safety.nfz_margin_m):
        raise ValueError('起降垂线被阻挡')
    return build_inspection_mission(scene, safety, depot=launch)


def compare_inspection(scene):
    mission = prepare_inspection(scene)
    options = dict(seed=scene.config.seed, pop_size=80, generations=100, local_search_2opt=True)
    report = dict(ga=options, faults=len(scene.faults), panel_ids=[f.panel_id for f in scene.faults],
                  sortie_budget_wh=mission.sortie_budget_wh, unreachable_pairs=[
                      [r.start, r.end] for row in mission.routes for r in row if not r.feasible])
    if report['unreachable_pairs']:
        return report
    ok, reason = verify_mission_edges(mission)
    if not ok:
        raise ValueError(reason)
    for objective in ('distance_m', 'total_wh'):
        matrix = [[getattr(r.energy, objective) if r.start != r.end else 0.0 for r in row]
                  for row in mission.routes]
        tour = solve_tsp_ga(matrix, **options).tour if mission.node_count > 2 else (0, 1, 0)
        report[objective] = summarize_tour(mission, tour)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seed', type=int, default=42)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    report = compare_inspection(build_scene(seed=args.seed))
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(report, indent=2, allow_nan=False) + '\n', encoding='utf-8')
    if report['unreachable_pairs']:
        print('Unreachable pairs:', report['unreachable_pairs'])
        return 1
    for key in ('distance_m', 'total_wh'):
        result = report[key]
        print(f"GA ({key})  {result['distance_m']:.2f} m  climb {result['climb_m']:.2f} m  "
              f"{result['energy_wh']:.2f} Wh  visits {len(result['tour']) - 2}")
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
