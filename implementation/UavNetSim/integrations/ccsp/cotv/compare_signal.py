"""Pair a fixed-signal IDM run with PPO under identical demand and safety."""
import argparse
import json
from pathlib import Path

from .audit_training import audit


def compare(fixed_dir, ppo_dir):
    fixed_dir, ppo_dir = Path(fixed_dir), Path(ppo_dir)
    manifests = [json.loads((directory/'manifest.json').read_text())
                 for directory in (fixed_dir, ppo_dir)]
    fixed, ppo = manifests
    conditions = dict(
        control_modes=(fixed['signal_control'], ppo['signal_control']) == ('fixed', 'ppo_actions'),
        identical_demand=fixed['demand_sha256'] == ppo['demand_sha256'],
        idm_only=fixed['policy'] == ppo['policy'] == 'idm',
        all_hdv=all(row['kind'] == 'HDV' for manifest in manifests
                    for row in manifest['demand']),
        same_seed_flow=(fixed['seed'], fixed['flow_veh_h_lane']) ==
                       (ppo['seed'], ppo['flow_veh_h_lane']),
        same_phase_order=fixed['fixed_phase_order'] == ppo['fixed_phase_order'],
        same_camera=(fixed['camera_resolution_px'], fixed['detector_imgsz'],
                     fixed['detector_device'], fixed['weights'], fixed['camera_altitude_m'],
                     fixed['camera_fov_deg'], fixed['speed_estimator']) ==
                    (ppo['camera_resolution_px'], ppo['detector_imgsz'],
                     ppo['detector_device'], ppo['weights'], ppo['camera_altitude_m'],
                     ppo['camera_fov_deg'], ppo['speed_estimator'])
                    and fixed['camera_resolution_px'] == fixed['detector_imgsz'] == 1920,
        same_horizon=fixed['seconds'] == ppo['seconds'],
        same_geometry=(fixed['observation_m'], fixed['selection_m']) ==
                      (ppo['observation_m'], ppo['selection_m']) == (45, 40),
        same_safety=(fixed['phase_constraints_s']['yellow'], fixed['phase_constraints_s']['all_red'],
                     fixed['merge_release_offsets_s'], fixed['merge_time_slot_s'],
                     fixed['continuous_spawn_clearance_m']) ==
                    (ppo['phase_constraints_s']['yellow'], ppo['phase_constraints_s']['all_red'],
                     ppo['merge_release_offsets_s'], ppo['merge_time_slot_s'],
                     ppo['continuous_spawn_clearance_m'])
                    and fixed['phase_constraints_s']['yellow'] == 3
                    and fixed['phase_constraints_s']['all_red'] == 29
                    and fixed['merge_release_offsets_s'] == {"(26, 5, 'straight')": 8.0}
                    and fixed['merge_time_slot_s'] == {'primary_cutoff': 8.0,
                         'secondary_release': 13.0}
                    and fixed['continuous_spawn_clearance_m'] == 8.0
                    and ppo['phase_constraints_s']['min_green'] <=
                    fixed['phase_constraints_s']['min_green'] <=
                    ppo['phase_constraints_s']['max_green'])
    if not all(conditions.values()):
        return dict(passed=False, conditions=conditions)
    fixed_audit, ppo_audit = audit(fixed_dir), audit(ppo_dir)
    fixed_metrics, ppo_metrics = fixed_audit['metrics'], ppo_audit['metrics']
    return dict(passed=fixed_audit['passed'] and ppo_audit['passed'], conditions=conditions,
        fixed=fixed_metrics, ppo=ppo_metrics,
        delta_ppo_minus_fixed={key:ppo_metrics[key]-fixed_metrics[key]
            for key in ('completed','waiting_total_vehicle_s','pending_waiting_vehicle_s',
                        'pending_peak','unspawned_count','unfinished_count',
                        'terminal_unresolved','collision_count',
                        'unique_collision_pairs','red_crossing_count',
                        'reward')},
        interpretation='Paired diagnostic only; use multiple full cycles and held-out seeds for performance claims.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('fixed_dir', type=Path)
    parser.add_argument('ppo_dir', type=Path)
    args = parser.parse_args()
    result = compare(args.fixed_dir, args.ppo_dir)
    (args.ppo_dir/'fixed_comparison.json').write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps(result, indent=2))
    if not result['passed']:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
