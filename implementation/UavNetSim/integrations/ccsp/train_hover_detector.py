#!/usr/bin/env python3
"""Adapt the user's detector using a separate synthetic hover training capture."""
import argparse
import json
import os
from pathlib import Path
import shutil
import sys

from run_hover_speed import ROOT, PYTHON, dump


def main():
    if Path(sys.executable).resolve() != PYTHON.resolve() and '--help' not in sys.argv:
        os.execv(str(PYTHON), [str(PYTHON), str(Path(__file__).resolve()), *sys.argv[1:]])
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--capture', required=True, type=Path)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--weights', type=Path, default=ROOT / 'artifacts/vision-models/carla_drone_yolo26s_best.pt')
    parser.add_argument('--epochs', type=int, default=35)
    parser.add_argument('--stride', type=int, default=2)
    parser.add_argument('--batch', type=int, default=4)
    parser.add_argument('--degrees', type=float, default=180, help='rotation augmentation for turning vehicles')
    parser.add_argument('--export-weights', type=Path, help='optional new export path; existing weights are never overwritten')
    args = parser.parse_args()
    if not 0 <= args.degrees <= 180:
        parser.error('degrees must be 0..180')
    if args.stride < 1 or args.epochs < 1 or args.batch < 1:
        parser.error('stride, epochs and batch must be positive')
    import numpy as np
    from hover_speed import RoadProjector
    from ultralytics import YOLO
    capture = args.capture.resolve()
    output = args.output.resolve()
    manifest = json.loads((capture / 'capture.json').read_text())
    if manifest['status'] != 'complete':
        raise ValueError('Training capture is incomplete')
    output.mkdir(parents=True, exist_ok=False)
    frames = list(map(json.loads, (capture / 'frames.jsonl').read_text().splitlines()))[::args.stride]
    truth = {f['frame']: f for f in map(json.loads, (capture / 'truth.jsonl').read_text().splitlines())}
    counts = {'train': 0, 'val': 0}
    labels_count = 0
    for index, frame in enumerate(frames):
        # Validation is a later temporal segment, for training diagnostics only.
        # Final speed validation MUST use a new capture with a different seed.
        split = 'train' if index < int(len(frames) * .8) else 'val'
        image_dir, label_dir = output / 'images' / split, output / 'labels' / split
        image_dir.mkdir(parents=True, exist_ok=True)
        label_dir.mkdir(parents=True, exist_ok=True)
        width, height = manifest['width'], manifest['height']
        projector = RoadProjector(width, height, manifest['fov_deg'], frame['camera_to_world'], manifest['road_plane'])
        labels = []
        for vehicle in truth[frame['frame']]['vehicles']:
            pixels = [projector.world_to_pixel(p) for p in vehicle['bbox_world']]
            if any(p is None for p in pixels):
                continue
            x1, y1 = np.maximum(np.min(pixels, axis=0), [0, 0])
            x2, y2 = np.minimum(np.max(pixels, axis=0), [width, height])
            if x2-x1 < 4 or y2-y1 < 4:
                continue
            labels.append(f'0 {(x1+x2)/2/width:.8f} {(y1+y2)/2/height:.8f} {(x2-x1)/width:.8f} {(y2-y1)/height:.8f}')
        stem = Path(frame['image']).stem
        (image_dir / (stem + '.jpg')).symlink_to(capture / frame['image'])
        (label_dir / (stem + '.txt')).write_text('\n'.join(labels) + '\n')
        counts[split] += 1
        labels_count += len(labels)
    data = output / 'data.yaml'
    data.write_text(f'path: {output}\ntrain: images/train\nval: images/val\nnames:\n  0: vehicle\n')
    dump(output / 'provenance.json', {'training_capture': str(capture), 'seed': manifest['seed'],
        'initial_weights': str(args.weights.resolve()), 'rotation_degrees': args.degrees, 'images': counts, 'labels': labels_count,
        'label_source': 'CARLA projected bounding boxes: training supervision only',
        'validation_scope': 'same-map temporal training diagnostic; use an independent seed/capture for final evaluation'})
    model = YOLO(str(args.weights))
    model.train(data=str(data), epochs=args.epochs, imgsz=1280, batch=args.batch,
        device=0, workers=2, project=str(output), name='fit', exist_ok=False,
        seed=541, deterministic=True, amp=False, cache=False, patience=12,
        mosaic=.5, close_mosaic=5, degrees=args.degrees, flipud=.5, fliplr=.5,
        plots=True, verbose=False)
    best = output / 'fit/weights/best.pt'
    shutil.copy2(output / 'provenance.json', best.with_suffix('.json'))
    target = args.export_weights or ROOT / 'artifacts/vision-models/ccsp_hover_yolo26s.pt'
    if target.exists():
        raise FileExistsError(f'Refusing to replace existing adapted weights: {target}; trained weights are at {best}')
    target.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(best, target)
    shutil.copy2(output / 'provenance.json', target.with_suffix('.json'))
    print(f'适配权重：{target}', flush=True)


if __name__ == '__main__':
    main()
