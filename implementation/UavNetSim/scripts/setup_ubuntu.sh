#!/usr/bin/env bash
set -euo pipefail
project_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
venv_dir="${UAVNETSIM_VENV:-$project_dir/../.venv}"
cd "$project_dir"
"${PYTHON_BOOTSTRAP:-python3}" -c 'import sys; assert sys.version_info[:2] == (3, 12), "Use Python 3.12 for the Ubuntu deployment lock"'
if [[ ! -x "$venv_dir/bin/python" ]]; then
    "${PYTHON_BOOTSTRAP:-python3}" -m venv "$venv_dir"
fi
"$venv_dir/bin/python" -c 'import sys; assert sys.version_info[:2] == (3, 12), "Existing environment must use Python 3.12"'
"$venv_dir/bin/python" -m pip install -r requirements-ubuntu24.lock
"$venv_dir/bin/python" -m pip install --no-build-isolation --no-deps -e .
"$venv_dir/bin/python" -m pip check
npm --prefix frontend ci --no-audit --no-fund
npm --prefix frontend run build
UAVNETSIM_PYTHON="$venv_dir/bin/python" ./scripts/local.sh compile
