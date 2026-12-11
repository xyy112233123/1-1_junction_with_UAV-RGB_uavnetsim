"""Deterministic RGB-only CoTV placeholder-vehicle detector and tracker.

This process reads PNGs and the public image/time/camera manifest only.  It
never opens evaluation truth or instance labels.  No SUMO, TraCI or renderer.
"""
import argparse
import json
import math
import time
from pathlib import Path

import cv2
import numpy as np
from scipy.optimize import linear_sum_assignment


ROOT = Path(__file__).resolve().parent
DATASET = ROOT / "perception_150m_60deg_1080p"
MAX_MATCH_PX = 110.0
MIN_AREA_PX = 4
ASSUMED_TARGET_Z_M = 0.8
NOMINAL_CAR_LENGTH_M = 5.0


def incoming_lane(xy):
    x, y = xy
    # Fixed public map geometry; no vehicle truth or selected CAV IDs.
    if abs(y-298.4) <= 2.0 and x < 290.6:
        return "bot0_0", x
    if abs(x-301.6) <= 2.0 and y < 290.6:
        return "right0_0", y
    if abs(y-301.6) <= 2.0 and x > 309.4:
        return "top0_1", -x
    if abs(x-298.4) <= 2.0 and y > 309.4:
        return "left1_0", -y
    return None, None


def assign_front_state(detections):
    for det in detections:
        lane, progress = incoming_lane(det["world_xy_m"])
        det["incoming_lane"] = lane
        det["front_state"] = None
    # The Flow leader can already be on the junction or exit edge.  Search
    # the visible continuation of the same physical lane, not only the
    # incoming edge segment.  A turning vehicle may leave this corridor.
    lane_axis = {"bot0_0": (0, 298.4, 1), "right0_0": (1, 301.6, 1),
                 "top0_1": (0, 301.6, -1), "left1_0": (1, 298.4, -1)}
    for ego in detections:
        lane = ego["incoming_lane"]
        if lane is None:
            continue
        axis, lateral_center, direction = lane_axis[lane]
        lateral_axis = 1-axis
        ego_progress = direction*ego["world_xy_m"][axis]
        candidates = []
        for front in detections:
            if front is ego:
                continue
            if abs(front["world_xy_m"][lateral_axis]-lateral_center) > 2.0:
                continue
            delta = direction*front["world_xy_m"][axis]-ego_progress
            if delta > 0:
                candidates.append((delta, front))
        if not candidates:
            continue
        front = min(candidates, key=lambda item: item[0])[1]
        gap = math.dist(ego["world_xy_m"], front["world_xy_m"])-NOMINAL_CAR_LENGTH_M
        ego["front_state"] = {
            "front_track_id": front["track_id"],
            "gap_m": max(0.0, gap),
            "relative_speed_mps": front["speed_mps"]-ego["speed_mps"]
            if front["speed_mps"] is not None and ego["speed_mps"] is not None else None,
            "front_acceleration_mps2": front["acceleration_mps2"]}


def detect(image):
    # Color key for the *current TransSimHub placeholder* red/yellow models.
    # These constants were fixed from the rendered RGB palette, not SUMO truth.
    b = image[:, :, 0].astype(np.int16)
    g = image[:, :, 1].astype(np.int16)
    r = image[:, :, 2].astype(np.int16)
    mask = (((r > 150) & (g < 110) & (b < 120)) |
            ((r > 245) & (g > 210) & (b < 100)) |
            ((r < 140) & (g > 40) & (g < 190) & (b > 90) & (b > 1.35*r) & (b > 1.15*g))).astype(np.uint8)
    n, _, stats, _ = cv2.connectedComponentsWithStats(mask, 8)
    detections = []
    for x, y, w, h, area in stats[1:n]:
        if area < MIN_AREA_PX or w < 2 or h < 2:
            continue
        detections.append({"bbox_px": [int(x), int(y), int(x+w-1), int(y+h-1)],
                           "center_px": [float(x+(w-1)/2), float(y+(h-1)/2)],
                           "segmented_area_px": int(area)})
    return detections


def world_xy(center_px, row):
    w, h = 1920, 1080
    hfov = math.radians(row["hfov_deg"])
    vfov = math.radians(row["vfov_deg"])
    fx = w/(2*math.tan(hfov/2))
    fy = h/(2*math.tan(vfov/2))
    depth = row["camera_position_m"][2]-ASSUMED_TARGET_Z_M
    return [row["camera_position_m"][0]+(center_px[0]-w/2)*depth/fx,
            row["camera_position_m"][1]-(center_px[1]-h/2)*depth/fy]


class Tracker:
    def __init__(self):
        self.tracks = {}
        self.next_id = 1
        self.last_step = None

    def update(self, detections, step, timestamp):
        if self.last_step is not None and step != self.last_step+1:
            self.tracks.clear()
        self.last_step = step
        ids = list(self.tracks)
        if ids and detections:
            cost = np.empty((len(ids), len(detections)), dtype=np.float64)
            for i, track_id in enumerate(ids):
                tr = self.tracks[track_id]
                dt = timestamp-tr["time"]
                predicted = np.asarray(tr["center_px"]) + np.asarray(tr["velocity_px_s"])*dt
                for j, det in enumerate(detections):
                    cost[i, j] = np.linalg.norm(predicted-np.asarray(det["center_px"]))
                    # Public lane direction prevents an exiting track jumping to a
                    # newly entering car travelling in the opposite direction.
                    old_dir, new_dir = tr.get("direction"), det.get("direction")
                    if old_dir is not None and new_dir is not None and np.dot(old_dir,new_dir) < .5:
                        cost[i, j] = 1e9
            row_ix, col_ix = linear_sum_assignment(cost)
            matches = [(ids[i], j) for i, j in zip(row_ix, col_ix) if cost[i, j] <= MAX_MATCH_PX]
        else:
            matches = []
        used = {j for _, j in matches}
        assigned = {j: track_id for track_id, j in matches}
        for j in range(len(detections)):
            if j not in used:
                assigned[j] = self.next_id
                self.next_id += 1
        new_tracks = {}
        for j, det in enumerate(detections):
            tid = assigned[j]
            xy = np.asarray(det["world_xy_m"])
            previous = self.tracks.get(tid)
            if previous:
                dt = timestamp-previous["time"]
                dxy = (xy-np.asarray(previous["world_xy_m"]))/dt
                speed = float(np.linalg.norm(dxy))
                # Signed speed change over one second.  This is a scalar
                # acceleration estimate, not a full vector acceleration.
                accel = speed-previous["speed_mps"] if previous["speed_mps"] is not None else None
                vel_px = (np.asarray(det["center_px"])-np.asarray(previous["center_px"]))/dt
                age = previous["age"]+1
            else:
                speed, accel, vel_px, age = None, None, np.zeros(2), 1
            det.update({"track_id": tid, "speed_mps": speed,
                        "acceleration_mps2": accel, "track_age_frames": age})
            new_tracks[tid] = {"center_px": det["center_px"], "world_xy_m": det["world_xy_m"],
                               "velocity_px_s": vel_px.tolist(), "time": timestamp,
                               "speed_mps": speed, "age": age, "direction": det.get("direction")}
        self.tracks = new_tracks


def run(episode, dataset_root=DATASET):
    ep_dir = dataset_root / ("episode_%d" % episode)
    manifest = [json.loads(s) for s in (ep_dir / "images.jsonl").open()]
    tracker = Tracker()
    output = []
    for row in manifest:
        t0 = time.perf_counter()
        image = cv2.imread(row["image_path"], cv2.IMREAD_COLOR)
        assert image is not None and image.shape == (1080, 1920, 3)
        decoded = time.perf_counter()
        detections = detect(image)
        for det in detections:
            det["world_xy_m"] = world_xy(det["center_px"], row)
        tracker.update(detections, row["step"], row["sumo_time_s"])
        assign_front_state(detections)
        end = time.perf_counter()
        output.append({"episode": episode, "step": row["step"], "sumo_time_s": row["sumo_time_s"],
                       "image_sha256": row["image_sha256"], "detections": detections,
                       "decode_ms": 1000*(decoded-t0), "infer_ms": 1000*(end-decoded),
                       "total_ms": 1000*(end-t0)})
    path = ep_dir / "perception_predictions.jsonl"
    path.write_text("".join(json.dumps(x)+"\n" for x in output))
    print("episode", episode, "frames", len(output), "predictions", sum(len(x["detections"]) for x in output),
          "output", path)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--episode", type=int, choices=(0, 1), required=True)
    parser.add_argument("--dataset-root", type=Path, default=DATASET)
    args = parser.parse_args()
    run(args.episode, args.dataset_root)
