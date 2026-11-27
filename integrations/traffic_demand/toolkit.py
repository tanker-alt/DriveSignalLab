"""Local entry point; CARLA is contacted only by load and run."""
import argparse
import json
import subprocess
import sys
from pathlib import Path
ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT/'src'))
from traffic_demand.maps import MAP_IDS

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('command', choices=['check', 'od', 'load', 'template', 'generate', 'run'])
    parser.add_argument('map', nargs='?', choices=MAP_IDS)
    parser.add_argument('--host', default='localhost')
    parser.add_argument('--port', type=int, default=2000)
    parser.add_argument('--config', type=Path, help='v1 catalog or v2 per-trip JSON demand config (generate)')
    parser.add_argument('--route-mode', choices=['catalog','random_turns'], default='catalog',
                        help='template route mode; random_turns creates a v2 per-trip configuration')
    parser.add_argument('--output', type=Path, help='template JSON file or new scenario directory')
    parser.add_argument('--scenario', type=Path, help='frozen P1 scenario directory (run)')
    parser.add_argument('--signal-plan', type=Path, help='compiled map-bound network signal plan; omit for legacy native cycles')
    parser.add_argument('--tm-port', type=int, default=8000)
    parser.add_argument('--drain-timeout-s', type=float, default=600)
    parser.add_argument('--max-active', type=int, default=100)
    parser.add_argument('--no-rendering', action='store_true')
    parser.add_argument('--reuse-world', action='store_true', help='require an idle already-loaded matching map')
    parser.add_argument('--lane-task-execution', action='store_true', help='experimental short necessary-lane PID handoff; explicit signal plan required')
    parser.add_argument('--beautify', choices=['auto', 'simple', 'complete', 'off'], default='auto')
    parser.add_argument('--native-green-s', type=float, default=3)
    parser.add_argument('--native-yellow-s', type=float, default=2)
    parser.add_argument('--native-red-s', type=float, default=1)
    parser.add_argument('--target-speed-kmh', type=float, default=None, help='omit to follow map speed limits')
    parser.add_argument('--lane-change-speed-reduction-pct', type=float, default=15, help='10 to 20 percent')
    parser.add_argument('--route-enforcement', choices=['auto', 'strict', 'observe'], default='auto',
                        help='observe records route deviations without removing vehicles; auto uses observe for random_turns')
    parser.add_argument('--coordination-mode', choices=['tm_only', 'tm_with_safety', 'tm_with_recovery'],
                        default='tm_only', help='方案一交通协调层运行模式')
    parser.epilog = ('Offline demand: deterministic uses intensity thresholds 0.5, 1.5, ...; '
                     '720 vph starts at 2.5 s, not 0 s. Rates are per logical entry, not per lane. '
                     'Poisson counts fluctuate. No CARLA server is used by template/generate.')
    args = parser.parse_args()
    if args.command != 'template' and args.route_mode != 'catalog':
        parser.error('--route-mode applies to template only; generation uses the mode in --config')
    if args.command == 'run':
        from datetime import datetime
        from traffic_demand.runtime.carla_runner import run
        if not args.scenario or args.map or args.config:
            parser.error('run requires --scenario; map/config come from the frozen scenario')
        output = args.output or ROOT/'runs'/datetime.now().strftime('%Y%m%d_%H%M%S_%f')
        try:
            result = run(args.scenario, output, ROOT, host=args.host, port=args.port,
                         tm_port=args.tm_port, drain_timeout_s=args.drain_timeout_s,
                         max_active=args.max_active, no_rendering=args.no_rendering,
                         reuse_world=args.reuse_world, beautify=args.beautify,
                         native_green_s=args.native_green_s, native_yellow_s=args.native_yellow_s,
                         native_red_s=args.native_red_s, target_speed_kmh=args.target_speed_kmh,
                         signal_plan=args.signal_plan, route_enforcement=args.route_enforcement,
                         coordination_mode=args.coordination_mode,
                         lane_change_speed_reduction_pct=args.lane_change_speed_reduction_pct,
                         lane_task_execution=args.lane_task_execution)
        except (ValueError, OSError) as exc:
            parser.error(str(exc))
        print(json.dumps(result, indent=2))
        if not result['passed']:
            raise SystemExit(1)
        return
    if args.command in ('template', 'generate'):
        from traffic_demand.demand.config import read_config
        from traffic_demand.demand.generator import generate, write_template
        if not args.output:
            parser.error('template/generate requires --output')
        try:
            if args.command == 'template':
                if not args.map or args.config:
                    parser.error('template requires a map and does not accept --config')
                print(write_template(ROOT/'maps/baselines', args.map, args.output, args.route_mode))
            else:
                if not args.config or args.map:
                    parser.error('generate requires --config; map comes from config')
                result = generate(read_config(args.config), ROOT/'maps/baselines', args.output)
                print(json.dumps(result, ensure_ascii=False, indent=2))
        except (ValueError, OSError) as exc:
            parser.error(str(exc))
        return
    if args.command == 'check':
        subprocess.run([sys.executable, '-B', '-m', 'unittest', 'discover', '-s', str(ROOT/'unit')], check=True)
        return
    if not args.map:
        parser.error('od/load requires a map')
    folder = ROOT/'maps/baselines'/args.map
    if args.command == 'od':
        from traffic_demand.route_adapter import build_od_catalog
        result = build_od_catalog(folder)
        out = ROOT/'outputs/map_adapter'/(args.map+'.json')
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(json.dumps(result, indent=2), encoding='utf-8')
        print(str(out))
    else:
        subprocess.run([sys.executable, '-B', str(ROOT/'tools/load_map.py'),
                        str(folder), str(args.port), args.host], check=True)

if __name__ == '__main__':
    main()
