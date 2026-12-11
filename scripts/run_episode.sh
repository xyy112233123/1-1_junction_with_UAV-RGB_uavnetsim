#!/usr/bin/env bash
set -euo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)
export TMPDIR="$root/outputs/runtime"
mkdir -p "$TMPDIR"
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 LP_NUM_THREADS=2 CUDA_VISIBLE_DEVICES='' PYTHONDONTWRITEBYTECODE=1
export SUMO_HOME="$root/native" PYTHONPATH="$root/implementation:$root/implementation/TransSimHub"
exec "${COTV_POLICY_PYTHON:-$root/.runtime/policy/bin/python}" -B "$root/implementation/entry.py" "$@"
