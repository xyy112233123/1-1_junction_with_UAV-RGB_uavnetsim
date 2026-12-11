#!/usr/bin/env python3
"""Resume an interrupted CCSP benchmark with its original request and sources."""
import argparse
from datetime import datetime
import hashlib
import json
from pathlib import Path

from audit_benchmark import audit
from run_benchmark import run_case, summarize


def resume(directory, check_only=False):
    directory = directory.resolve(strict=True)
    request = json.loads((directory / 'request.json').read_text())
    for name, expected in request['source_sha256'].items():
        path = Path(name)
        if not path.is_file() or hashlib.sha256(path.read_bytes()).hexdigest() != expected:
            raise RuntimeError(f'Benchmark source changed since initial run: {name}')
    args = argparse.Namespace(**{key: value for key, value in request.items() if key != 'source_sha256'})
    args.ccsp = Path(args.ccsp)
    args.scene = Path(args.scene)
    args.output = directory
    if not args.scene.is_file():
        raise RuntimeError(f'Missing radio scene: {args.scene}')
    checks = audit(directory)
    passed = {case['case'] for case in checks['cases'] if case['passed']}
    planned = [(cars, seed, backend) for cars in args.cars for seed in args.seeds for backend in args.backends]
    remaining = [f'{cars}cars-seed{seed}-{backend}' for cars, seed, backend in planned
                 if f'{cars}cars-seed{seed}-{backend}' not in passed]
    print(json.dumps({'passed_cases': sorted(passed), 'remaining_cases': remaining}, ensure_ascii=False), flush=True)
    if check_only:
        return checks
    if not remaining:
        if not checks['paired_comparison_ready']:
            raise RuntimeError('All cases exist, but the paired audit failed; inspect audit.json')
        return checks
    import sys
    sys.path[:0] = [str(args.ccsp / 'python_api'), str(args.ccsp / 'scripts')]
    archive = directory / '_interrupted'
    for cars, seed, backend in planned:
        name = f'{cars}cars-seed{seed}-{backend}'
        if name in passed:
            continue
        case_dir = directory / name
        if case_dir.exists():
            archive.mkdir(exist_ok=True)
            stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
            destination = archive / f'{name}-{stamp}'
            suffix = 1
            while destination.exists():
                destination = archive / f'{name}-{stamp}-{suffix}'
                suffix += 1
            case_dir.rename(destination)
            print(f'Archived incomplete case: {destination}', flush=True)
        try:
            result = run_case(args, case_dir, backend, cars, seed)
        except Exception as exc:
            (directory / 'failure.json').write_text(json.dumps(
                {'backend': backend, 'cars': cars, 'seed': seed, 'error': repr(exc)}, indent=2))
            summarize(directory)
            raise
        summarize(directory)
        if result['status'] != 'passed':
            raise RuntimeError(f'{name} failed; inspect its result.json')
    checks = audit(directory)
    if not checks['paired_comparison_ready']:
        raise RuntimeError('Resumed cases failed the paired audit; inspect audit.json')
    return checks


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    parser.add_argument('--check', action='store_true', help='Show completed and remaining cases without running CARLA')
    options = parser.parse_args()
    print(json.dumps(resume(options.directory, options.check), ensure_ascii=False, indent=2))
