"""十个场景的配对覆盖、消融与故障巡检实验。一个进程内按顺序处理同一场景的各组。"""

import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict
import json
from math import ceil
from pathlib import Path
from platform import python_version
from statistics import pstdev
from time import perf_counter

from week03.tsp_ga.ga_tsp import solve_tsp_ga
from week04.energy_model import EnergyModelConfig, battery_budget_wh
from week04.mission import verify_mission_edges
from week04.mountain_pv_scene import SceneConfig, build_scene
from week05.compare_inspection import prepare_inspection, summarize_tour
from week05.coverage import CoverageConfig, build_capg_coverage, build_zigzag_coverage


OUTPUT = Path(__file__).parent / 'outputs'
VARIANTS = {
    'zigzag': {},
    'capg': {},
    'no_quantization': {'quantize': False},
    'no_atsp': {'greedy': True},
    'no_turn_price': {'price_turns': False},
}


def default_config():
    scene = asdict(SceneConfig())
    del scene['seed']
    return {
        'seeds': list(range(42, 52)),
        'scene': scene,
        'coverage': asdict(CoverageConfig()),
        'variants': VARIANTS,
        'weights': [0.0, 0.25, 0.5, 0.75, 1.0],
        'ga': dict(pop_size=80, generations=100, local_search_2opt=True, crossover_rate=0.9,
                   mutation_rate=0.25, mutation_mode='mixed', elite_size=4, tournament_k=4),
    }


def coverage_trial(scene, cfg, name, options):
    start = perf_counter()
    try:
        if name == 'zigzag':
            result = build_zigzag_coverage(scene, cfg)
        else:
            result = build_capg_coverage(scene, cfg, **options)
    except ValueError as exc:
        return dict(method=name, success=False, error=str(exc), elapsed_s=perf_counter() - start)
    elapsed = perf_counter() - start
    if result.waypoints[0] != scene.depot or result.waypoints[-1] != scene.depot:
        raise RuntimeError('覆盖航线未闭合')
    if name in ('capg', 'no_quantization', 'no_turn_price') and result.routing != 'OR-Tools ATSP':
        raise RuntimeError('第 6 周实验需要 OR-Tools ATSP')
    area = scene.config.width * scene.config.height
    cells = ceil(scene.config.width / cfg.coverage_grid_step_m) * ceil(scene.config.height / cfg.coverage_grid_step_m)
    covered_ha = area * result.covered_cells / cells / 10000
    meets_target = result.coverage_ratio >= cfg.target_coverage
    within_budget = result.energy_wh <= battery_budget_wh(cfg.energy)
    return {
        **result.to_dict(), 'method': name, 'elapsed_s': elapsed,
        'total_turn_deg': result.energy.total_turn_deg,
        'covered_area_ha': covered_ha,
        'wh_per_ha': result.energy_wh / covered_ha if covered_ha else None,
        'meets_target': meets_target, 'within_budget': within_budget,
        'success': result.safe and meets_target and within_budget,
    }


def level_energy_per_meter(cfg):
    """匀速平飞时每米消耗的 Wh，作为距离和能耗混合目标的换算系数。"""
    speed = cfg.horizontal_speed_mps
    return (cfg.hover_power_w + cfg.horizontal_coeff_w_s2_per_m2 * speed**2) / (3600 * speed)


def weighted_matrix(mission, weight):
    """两个端点保持第 5 周的米和 Wh，中间组按水平匀速飞行的 Wh/m 换算。"""
    if not 0 <= weight <= 1:
        raise ValueError('能耗权重应在 0 和 1 之间')
    level_rate = level_energy_per_meter(mission.config.energy)

    def cost(route):
        if route.start == route.end:
            return 0.0
        if weight == 0:
            return route.energy.distance_m
        return (1 - weight) * level_rate * route.energy.distance_m + weight * route.cost_wh

    return [[cost(route) for route in row] for row in mission.routes]


def inspection_trials(scene, cfg, weights, ga):
    start = perf_counter()
    try:
        mission = prepare_inspection(scene, cfg.mission_config)
        valid, reason = verify_mission_edges(mission)
        if not valid:
            raise ValueError(reason)
    except ValueError as exc:
        elapsed = perf_counter() - start
        return [dict(weight=w, success=False, error=str(exc), elapsed_s=elapsed) for w in weights]
    setup = perf_counter() - start
    rows = []
    for weight in weights:
        start = perf_counter()
        matrix = weighted_matrix(mission, weight)
        result = solve_tsp_ga(matrix, seed=scene.config.seed, **ga)
        summary = summarize_tour(mission, result.tour)
        elapsed = perf_counter() - start
        rows.append(dict(weight=weight, success=summary['within_sortie_budget'],
                         distance_m=summary['distance_m'], climb_m=summary['climb_m'],
                         total_turn_deg=summary['total_turn_deg'], energy_wh=summary['energy_wh'],
                         turn_wh=summary['turn_wh'], tour=result.tour, setup_s=setup,
                         elapsed_s=setup + elapsed, solve_s=result.elapsed_ms / 1000,
                         objective_unit='m' if weight == 0 else 'Wh', best_history=result.best_history))
    return rows


def run_seed(seed, config):
    scene = build_scene(seed=seed, **config['scene'])
    settings = config['coverage'].copy()
    cfg = CoverageConfig(energy=EnergyModelConfig(**settings.pop('energy')), **settings)
    coverage = [coverage_trial(scene, cfg, name, options) for name, options in config['variants'].items()]
    inspection = inspection_trials(scene, cfg, config['weights'], config['ga'])
    costs = [str(round(r['energy_wh'], 2)) if 'energy_wh' in r else r['error'] for r in coverage]
    print(f"seed {seed} | Wh {costs} | GA {sum(r['success'] for r in inspection)}/{len(inspection)}", flush=True)
    return dict(seed=seed, elevation_std_m=pstdev(z for row in scene.Z for z in row),
                depot=scene.depot, panel_ids=[f.panel_id for f in scene.faults],
                coverage=coverage, inspection=inspection)


def main():
    import ortools
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, help='从先前的 results.json 读取实验配置')
    parser.add_argument('--output', type=Path, default=OUTPUT / 'results.json')
    parser.add_argument('--workers', type=int, default=4)
    args = parser.parse_args()
    config = default_config() if args.config is None else json.loads(args.config.read_text(encoding='utf-8'))['config']
    seeds = config['seeds']
    if len(seeds) != 10 or len(set(seeds)) != 10 or args.workers < 1:
        parser.error('需要 10 个不同的种子，进程数至少为 1')
    environment = dict(python=python_version(), ortools=ortools.__version__, workers=args.workers)
    print(environment, seeds, flush=True)
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        trials = list(pool.map(run_seed, seeds, [config] * len(seeds)))
    output = dict(config=config, environment=environment, trials=trials)
    payload = json.dumps(output, indent=2, ensure_ascii=False, allow_nan=False)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(payload + '\n', encoding='utf-8')
    print(f'Saved {args.output}')


if __name__ == '__main__':
    main()
