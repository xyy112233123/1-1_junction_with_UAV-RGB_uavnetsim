#!/usr/bin/env bash
set -euo pipefail
project_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
python_bin="${UAVNETSIM_PYTHON:-$project_dir/../.venv/bin/python}"
cd "$project_dir"
if [[ ! -x "$python_bin" ]]; then
    echo "Python environment missing. Run ./scripts/setup_ubuntu.sh first." >&2
    exit 1
fi
command="${1:-serve}"
if [[ $# -gt 0 ]]; then shift; fi
case "$command" in
    start)
        exec systemd-run --user --unit=uavnetsim-local --collect \
            --working-directory="$project_dir" --property=Type=exec \
            --setenv=MPLBACKEND=Agg --setenv="UAVNETSIM_PYTHON=$python_bin" \
            "$project_dir/scripts/local.sh" serve "$@"
        ;;
    stop)
        exec systemctl --user stop uavnetsim-local.service
        ;;
    status)
        exec systemctl --user status uavnetsim-local.service --no-pager
        ;;
    logs)
        exec journalctl --user -u uavnetsim-local.service -n 80 --no-pager
        ;;
    compile)
        exec "$python_bin" main.py compile-scene scenarios/default_scene.json --output artifacts/scene --no-osm2world "$@"
        ;;
    serve|run)
        if [[ ! -f artifacts/scene/scene.xml ]]; then
            "$python_bin" main.py compile-scene scenarios/default_scene.json --output artifacts/scene --no-osm2world
        fi
        if [[ "$command" == serve ]]; then
            if [[ ! -f frontend/dist/index.html ]]; then
                echo "Web console missing. Run: cd frontend && npm ci && npm run build" >&2
                exit 1
            fi
            exec "$python_bin" main.py serve --host 127.0.0.1 --port 8000 "$@"
        fi
        exec "$python_bin" main.py run "$@"
        ;;
    test)
        exec "$python_bin" -m pytest "$@"
        ;;
    *)
        echo "Usage: $0 {start|stop|status|logs|serve|compile|run|test} [arguments]" >&2
        exit 2
        ;;
esac
