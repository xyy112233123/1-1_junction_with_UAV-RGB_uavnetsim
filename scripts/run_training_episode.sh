#!/usr/bin/env bash
set -euo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)
args=()
while (($#)); do
 case "$1" in
 --evaluation-entry) [[ $(realpath "$2") == "$root/training/entry.py" ]] || exit 2; shift 2 ;;
 *) args+=("$1"); shift ;;
 esac
done
export TMPDIR="$root/outputs/runtime"
mkdir -p "$TMPDIR"
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 CUDA_VISIBLE_DEVICES='' PYTHONDONTWRITEBYTECODE=1
export SUMO_HOME="$root/native" PYTHONPATH="$root/training"
exec "${COTV_POLICY_PYTHON:-$root/.runtime/policy/bin/python}" -B "$root/training/entry.py" "${args[@]}"
