#!/usr/bin/env bash
# Workspace-local launcher; forwards training/validation arguments unchanged.
set -euo pipefail
project=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd -P)
runner="$project/experiments/tshub_uav_1x1/pure_uav_front80_route_repair_20261119/run_online.py"
output="$project/outputs/cav_ppo/run_$(date +%Y%m%d_%H%M%S)_$$"
args=()
resume_r0=false
while (($#)); do
    case "$1" in
        --evaluation-entry)
            if (($# < 2)); then echo "--evaluation-entry requires a path" >&2; exit 2; fi
            runner=$(realpath -- "$2"); shift 2
            case "$runner" in
                "$project"/outputs/cav_ppo/cotv_1x6_author_reproduction_20261211_01/entry.py) ;;
                "$project"/outputs/cav_ppo/cotv_r80_rgb_uavnetsim_turn20_20261211_01/implementation/entry.py) ;;
                "$project"/outputs/cav_ppo/cotv_r80_real_rgb_uavnetsim_20261210_01/implementation/entry.py) ;;
                "$project"/outputs/cav_ppo/cotv_r80_real_rgb_30ms_20261210_01/implementation/entry.py) ;;
                "$project"/outputs/cav_ppo/cotv_r80_real_rgb_30ms_20261210_01/identity_fix_01/implementation/entry.py) ;;
                "$project"/outputs/cav_ppo/cotv_r80_real_rgb_30ms_20261210_01/identity_fix_01/identity_fix_02/implementation/entry.py) ;;
                "$project"/outputs/cav_ppo/cotv_r80_uav_integration_20261210_01/execution_01/implementation/entry.py) ;;
                "$project"/outputs/cav_ppo/cotv_2lane_turn_poisson_r80_20261210_01/implementation/entry.py) ;;
                "$project"/outputs/cav_ppo/cotv_2lane_turn_density_r80_20261210_01/implementation/entry.py) ;;
                "$project"/outputs/cav_ppo/cotv_2lane70_turn_transfer_r80_20261210_01/implementation/entry.py) ;;
                "$project"/outputs/cav_ppo/cotv_2lane70_joint_resume_r80_20261210_01/implementation/entry.py) ;;
                "$project"/outputs/cav_ppo/cotv_2lane70_joint_resume_r50_20261210_01/implementation/entry.py) ;;
                "$project"/outputs/cav_ppo/cotv_2lane70_joint_training_20261209_01/implementation/entry.py) ;;
                "$project"/outputs/cav_ppo/cotv_2lane70_implementation_20261209_01/entry.py) ;;
                "$project"/tools/cav_ppo/traffic_redesign_20261208_entry.py) ;;
                "$project"/tools/cav_ppo/traffic_truth_pretrain_20261208_entry.py) ;;
                "$project"/tools/cav_ppo/traffic_sparse_tl_20261208_entry.py) ;;
                "$project"/tools/cav_ppo/junction_3in2out_1hz_entry.py|"$project"/tools/cav_ppo/junction_3in2out_entry.py|"$project"/tools/cav_ppo/hybrid_isolation30_eval_entry.py|"$project"/tools/cav_ppo/hybrid_r19_r30_entry.py|"$project"/tools/cav_ppo/hybrid_r18_recovery_entry.py|"$project"/tools/cav_ppo/hybrid_safety_resume_entry.py|"$project"/tools/cav_ppo/hybrid_isolation30_resume_entry.py|"$project"/tools/cav_ppo/hybrid_isolation30_entry.py|"$project"/tools/cav_ppo/hybrid_isolation_entry.py|"$project"/tools/cav_ppo/hybrid_multi_entry.py|"$project"/tools/cav_ppo/hybrid_learner_entry.py|"$project"/tools/cav_ppo/hybrid_gate_entry.py|"$project"/tools/cav_ppo/stage_m2_entry.py|"$project"/tools/cav_ppo/stage_m_entry.py|"$project"/tools/cav_ppo/penetration_ii_entry.py|"$project"/tools/cav_ppo/stage_s_continue_entry.py|"$project"/tools/cav_ppo/stage_root_entry.py|"$project"/tools/cav_ppo/newjunction_g2_signal_entry.py|"$project"/tools/cav_ppo/newjunction_g2_entry.py|"$project"/tools/cav_ppo/newjunction_g1_entry.py|"$project"/tools/cav_ppo/newjunction_s_followup_entry.py|"$project"/tools/cav_ppo/newjunction_s_entry.py|"$project"/tools/cav_ppo/newjunction_h8_entry.py|"$project"/tools/cav_ppo/newjunction_h7_entry.py|"$project"/tools/cav_ppo/newjunction_h6_entry.py|"$project"/tools/cav_ppo/newjunction_h5_entry.py|"$project"/tools/cav_ppo/newjunction_resume60_entry.py|"$project"/tools/cav_ppo/newjunction_resume30_entry.py|"$project"/tools/cav_ppo/newjunction_r60_diagnosis_entry.py|"$project"/tools/cav_ppo/newjunction_stage1a_entry.py|"$project"/tools/cav_ppo/newjunction_stage1_entry.py|"$project"/tools/cav_ppo/carla_air_entry.py|"$project"/tools/cav_ppo/ablation_D_entry.py|"$project"/tools/cav_ppo/ablation_sensor_entry.py|"$project"/tools/cav_ppo/ablation_sampling_entry.py|"$project"/tools/cav_ppo/ablation_E_entry.py|"$project"/tools/cav_ppo/checkpoint_sample_TL_entry.py|"$project"/tools/cav_ppo/historical20_entry.py|"$project"/tools/cav_ppo/historical20_gui_entry.py|"$project"/tools/cav_ppo/poisson_entry.py|"$project"/tools/cav_ppo/p1_poisson_fixed_entry.py|"$project"/tools/cav_ppo/platoon_entry.py|"$project"/tools/cav_ppo/refresh_entry.py|"$project"/tools/cav_ppo/cav_refresh_entry.py|"$project"/tools/cav_ppo/dual_ppo_entry.py|"$project"/tools/cav_ppo/nb_platoon_entry.py|"$project"/tools/cav_ppo/d10_accel_entry.py|"$project"/tools/cav_ppo/accel_fix_entry.py|"$project"/tools/cav_ppo/accel_fix_retry_entry.py|"$project"/tools/cav_ppo/hangzhou_fixed120_entry.py|"$project"/tools/cav_ppo/hangzhou_fixed120_b10_entry.py|"$project"/tools/cav_ppo/hangzhou_fixed120_tl_only_entry.py|"$project"/tools/cav_ppo/hangzhou_fixed120_tl_only_entry_v2.py|"$project"/tools/cav_ppo/hangzhou_full3600_entry.py|"$project"/tools/cav_ppo/hangzhou_light_episode.py) ;;
                "$project"/outputs/cav_ppo/m_r5_green_coast_ablation_20261208_01/evaluate.py) ;;
                "$project"/outputs/cav_ppo/dublin_zero_shot_2in2out_20261208_01/entry.py) ;;
                "$project"/outputs/cav_ppo/dublin_r150_four_group_original_20261208_01/entry.py) ;;
                "$project"/outputs/cav_ppo/dublin_r150_am_peak_generalization_20261209_01/entry.py) ;;
                "$project"/outputs/cav_ppo/dublin_a40_transfer_comparison_20261209_01/entry.py) ;;
                "$project"/outputs/cav_ppo/dublin_fixed_green_scan_20261209_01/entry.py) ;;
                "$project"/outputs/cav_ppo/dublin_timing_and_density_20261209_01/entry.py) ;;
                "$project"/outputs/cav_ppo/dublin_asymmetric_density_20261209_01/entry.py) ;;
                "$project"/outputs/cav_ppo/dublin_asymmetric_high_density_20261209_01/entry.py) ;;
                "$project"/outputs/cav_ppo/cotv_grid_r150_density_20261209_01/entry.py) ;;
                "$project"/outputs/cav_ppo/dublin_high_density_gridparams_20261209_01/entry.py) ;;
                "$project"/outputs/cav_ppo/dublin_low_density_gridparams_20261209_01/entry.py) ;;
                "$project"/outputs/cav_ppo/dublin_poisson_density_20261209_01/entry.py) ;;
                "$project"/outputs/cav_ppo/dublin_collected246_20261209_01/entry.py) ;;
                "$project"/outputs/cav_ppo/dublin_collected120_20261209_01/entry.py) ;;
                "$project"/outputs/cav_ppo/dublin_collected70_100_20261209_01/entry.py) ;;
                "$project"/outputs/cav_ppo/dublin_3in2out_asymmetric140_20261209_01/entry.py) ;;
                "$project"/outputs/cav_ppo/dublin_asymmetric_a30_completion_20261209_01/entry.py) ;;
                "$project"/outputs/cav_ppo/cotv_2lane_collected246_r80_20261210_01/implementation/entry.py) ;;
                *) echo "Unsupported evaluation entry: $runner" >&2; exit 2 ;;
            esac ;;
        --resume-r0) resume_r0=true; args+=("$1"); shift ;;
        --output)
            if (($# < 2)); then echo '--output requires a directory' >&2; exit 2; fi
            output=$2; shift 2 ;;
        --output=*) output=${1#--output=}; shift ;;
        *) args+=("$1"); shift ;;
    esac
done
output=$(realpath -m -- "$output")
case "$output" in
    "$project"/*) ;;
    *) echo "Output must be under $project: $output" >&2; exit 2 ;;
esac
if [[ -e "$output" && ( "$resume_r0" != true || "$runner" != "$project/tools/cav_ppo/junction_3in2out_entry.py" ) ]]; then
    echo "Output already exists; choose a new directory: $output" >&2
    exit 2
fi
mkdir -p -- "$(dirname -- "$output")" "$project/outputs/cav_ppo/runtime"
export TMPDIR="$project/outputs/cav_ppo/runtime"
if [[ "$runner" == "$project/tools/cav_ppo/dual_ppo_entry.py" || "$runner" == "$project/tools/cav_ppo/nb_platoon_entry.py" || "$runner" == "$project/tools/cav_ppo/d10_accel_entry.py" || "$runner" == "$project/tools/cav_ppo/carla_air_entry.py" || "$runner" == "$project/tools/cav_ppo/historical20_entry.py" || "$runner" == "$project/tools/cav_ppo/poisson_entry.py" || "$runner" == "$project/tools/cav_ppo/platoon_entry.py" || "$runner" == "$project/tools/cav_ppo/refresh_entry.py" || "$runner" == "$project/tools/cav_ppo/cav_refresh_entry.py" || "$runner" == "$project/tools/cav_ppo/accel_fix_entry.py" || "$runner" == "$project/tools/cav_ppo/accel_fix_retry_entry.py" || "$runner" == "$project/tools/cav_ppo/hangzhou_fixed120_entry.py" || "$runner" == "$project/tools/cav_ppo/hangzhou_fixed120_b10_entry.py" || "$runner" == "$project/tools/cav_ppo/hangzhou_fixed120_tl_only_entry.py" || "$runner" == "$project/tools/cav_ppo/hangzhou_fixed120_tl_only_entry_v2.py" || "$runner" == "$project/tools/cav_ppo/hangzhou_full3600_entry.py" || "$runner" == "$project/tools/cav_ppo/hangzhou_light_episode.py" ]]; then
    export TMPDIR="$project/outputs/cav_ppo/runtime/$(basename -- "$output")_$$"
    mkdir -p -- "$TMPDIR"
fi
export SUMO_HOME=/usr/share/sumo
export PYTHONPATH="/usr/share/sumo/tools:$project/CoTV/flow:$project/experiments/tshub_uav_1x1:$(dirname -- "$runner")${PYTHONPATH:+:$PYTHONPATH}"
cd -- "$project"
exec "$project/envs/cotv/bin/python" -B "$runner" "${args[@]}" --output "$output"
