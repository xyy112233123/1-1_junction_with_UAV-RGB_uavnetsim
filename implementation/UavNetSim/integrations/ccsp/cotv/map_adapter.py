"""Fixed 353 approach geometry, kept separate from vehicle truth."""
import json
import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path


@dataclass(frozen=True)
class Lane:
    road: int
    section: int
    lane: int
    movement: str
    stop_xy: tuple[float, float]
    forward: tuple[float, float]
    width_m: float
    signal_id: str
    obs_m: float = 45.0
    control_m: float = 40.0
    lock_m: float = 8.0

    @property
    def key(self):
        return (self.road, self.section, self.lane, self.movement)

    def coordinates(self, xy):
        dx, dy = xy[0] - self.stop_xy[0], xy[1] - self.stop_xy[1]
        fx, fy = self.forward
        return -(dx * fx + dy * fy), -dx * fy + dy * fx


def _section_for(road, s):
    sections = road.findall('./lanes/laneSection')
    indices = [i for i, section in enumerate(sections) if float(section.attrib['s']) <= s + 1e-5]
    if not indices:
        raise ValueError(f'No lane section for road {road.attrib["id"]} at s={s}')
    return indices[-1]


def load_lanes(config_path, xodr_path, obs_m=45.0, control_m=40.0, lock_m=8.0):
    if not 0 < lock_m < control_m <= obs_m:
        raise ValueError('Require 0 < lock < control <= observation range')
    config = json.loads(Path(config_path).read_text())
    roads = {int(r.attrib['id']): r for r in ET.parse(xodr_path).getroot().findall('road')}
    lanes = []
    for approach in config['approaches']:
        road_id = approach['road']
        section = _section_for(roads[road_id], float(approach['s']))
        physical = {entry['lane']: entry for entry in approach['lanes']}
        for movement, group in approach['movements'].items():
            for lane_id in group['lanes']:
                entry = physical[lane_id]
                lane_xml = roads[road_id].findall('./lanes/laneSection')[section].find(
                    f"./left/lane[@id='{lane_id}']")
                if lane_xml is None:
                    lane_xml = roads[road_id].findall('./lanes/laneSection')[section].find(
                        f"./right/lane[@id='{lane_id}']")
                if lane_xml is None or lane_xml.attrib.get('type') != 'driving':
                    raise ValueError(f'Configured lane absent from OpenDRIVE: {road_id}:{section}:{lane_id}')
                yaw = math.radians(entry['yaw'])
                lanes.append(Lane(road_id, section, lane_id, movement,
                                  tuple(entry['xyz'][:2]), (math.cos(yaw), math.sin(yaw)),
                                  entry['width'], group['signal_id'], obs_m, control_m, lock_m))
    if len(lanes) != 16 or len({lane.key for lane in lanes}) != 16:
        raise ValueError('Expected 16 unique CCSP353 incoming lanes')
    return tuple(lanes)


def match_lane(lanes, xy, lateral_extra_m=0.5):
    matches = []
    for lane in lanes:
        distance, lateral = lane.coordinates(xy)
        if -6.0 <= distance <= lane.obs_m and abs(lateral) <= lane.width_m / 2 + lateral_extra_m:
            matches.append((abs(lateral) / lane.width_m, lane, distance))
    if not matches:
        return None
    matches.sort(key=lambda item: item[0])
    if len(matches) > 1 and matches[1][0] - matches[0][0] < 0.12:
        return None
    return matches[0][1], matches[0][2]
