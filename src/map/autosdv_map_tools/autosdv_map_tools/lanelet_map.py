"""A lanelet2 loop map as Python: read the road lanelets, chain them, walk the loop.

Shared by the lanelet check (lanelet_check) and the speed-limit tool (lanelet_speed).
Pure Python: the lanelet2 file is read the way Autoware's Local projector reads it
(local_x / local_y / ele node tags), and the road lanelets are ordered into one chain
by their shared end points (lanelet2's own `follows` test: the next lanelet's bounds
start on the very nodes the previous one's end on).
"""

import math
import os
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from typing import Dict, List, Tuple

import numpy as np

from autosdv_map_tools import mapdir

RESAMPLE = 0.1       # m between centreline samples


class MapError(ValueError):
    """The lanelet2 file cannot be read as a loop map."""


Pose2D = Tuple[float, float, float]   # x, y, yaw


# ------------------------------------------------------------------ geometry

def polyline_length(p: np.ndarray) -> float:
    return float(np.sum(np.hypot(*np.diff(p[:, :2], axis=0).T))) if len(p) > 1 else 0.0


def resample(p: np.ndarray, n: int) -> np.ndarray:
    """n points evenly spaced by arc length along polyline p."""
    seg = np.hypot(*np.diff(p[:, :2], axis=0).T)
    s = np.concatenate([[0.0], np.cumsum(seg)])
    if s[-1] <= 0.0:
        return np.repeat(p[:1], n, axis=0)
    t = np.linspace(0.0, s[-1], n)
    return np.column_stack([np.interp(t, s, p[:, k]) for k in range(p.shape[1])])


def nearest_on_polyline(q: np.ndarray, p: np.ndarray) -> np.ndarray:
    """The point of polyline p (N,2+) nearest each point in q (M,2+), xy only."""
    a, b = p[:-1, :2], p[1:, :2]
    ab = b - a
    denom = np.maximum(np.sum(ab * ab, axis=1), 1e-12)
    out = np.empty((len(q), 2))
    for i in range(0, len(q), 2048):   # chunked: M x N can be large for a long loop
        qq = q[i:i + 2048, None, :2]
        t = np.clip(np.sum((qq - a) * ab, axis=2) / denom, 0.0, 1.0)
        proj = a + t[..., None] * ab
        k = np.argmin(np.linalg.norm(qq - proj, axis=2), axis=1)
        out[i:i + 2048] = proj[np.arange(len(k)), k]
    return out


def point_polyline_distance(q: np.ndarray, p: np.ndarray) -> np.ndarray:
    """Distance (xy) from each point in q (M,2) to polyline p (N,2)."""
    return np.linalg.norm(q[:, :2] - nearest_on_polyline(q, p), axis=1)


def centreline(left: np.ndarray, right: np.ndarray) -> np.ndarray:
    """The line midway between two bounds, evenly resampled.

    Pairing the bounds by arc-length fraction drifts on a lanelet that mixes a
    straight and a curve (the inner bound is shorter only along the curve), so start
    there and pull each point to the midpoint of its nearest points on the two bounds."""
    n = max(2, int(math.ceil(max(polyline_length(left), polyline_length(right)) / RESAMPLE)) + 1)
    c = 0.5 * (resample(left[:, :2], n) + resample(right[:, :2], n))
    for _ in range(3):
        inner = 0.5 * (nearest_on_polyline(c[1:-1], left) + nearest_on_polyline(c[1:-1], right))
        c = np.vstack([c[:1], inner, c[-1:]])
        c = resample(c, n)
    return c


def signed_area(xy: np.ndarray) -> float:
    """Shoelace area of the closed polygon xy, positive counter-clockwise (z up)."""
    x, y = xy[:, 0], xy[:, 1]
    return 0.5 * float(np.sum(x * np.roll(y, -1) - np.roll(x, -1) * y))


def point_in_polygon(x: float, y: float, poly: np.ndarray) -> bool:
    px, py = poly[:, 0], poly[:, 1]
    qx, qy = np.roll(px, -1), np.roll(py, -1)
    crosses = ((py > y) != (qy > y)) & (x < (qx - px) * (y - py) / np.where(qy != py, qy - py, 1e-12) + px)
    return bool(np.count_nonzero(crosses) % 2)


# ------------------------------------------------------------------ the map

@dataclass
class Lanelet:
    id: int
    left: np.ndarray            # (N, 3) map-frame points
    right: np.ndarray
    left_ends: Tuple[str, str]  # node ids at the bound's front and back
    right_ends: Tuple[str, str]
    tags: Dict[str, str]
    centre: np.ndarray = field(default=None)

    def __post_init__(self):
        self.centre = centreline(self.left, self.right)

    @property
    def polygon(self) -> np.ndarray:
        return np.vstack([self.left[:, :2], self.right[::-1, :2]])

    def follows(self, prev: 'Lanelet') -> bool:
        return (prev.left_ends[1] == self.left_ends[0]
                and prev.right_ends[1] == self.right_ends[0])


def read_lanelets(osm_path: str) -> Dict[int, Lanelet]:
    """Road lanelets of a Local-projector lanelet2 file, in map-frame metres."""
    try:
        root = ET.parse(osm_path).getroot()
    except (ET.ParseError, OSError) as e:
        raise MapError(f'cannot read {osm_path}: {e}') from e
    return _lanelets(root, osm_path)


def lanelets_from_text(text: str, name: str = 'the lanelet2 map') -> Dict[int, Lanelet]:
    """read_lanelets for the file's contents (as a run bag carries them)."""
    try:
        root = ET.fromstring(text)
    except ET.ParseError as e:
        raise MapError(f'cannot read {name}: {e}') from e
    return _lanelets(root, name)


def loop_from_lanelets(lanelets: Dict[int, Lanelet]) -> 'Loop':
    order, problem = find_chain(lanelets)
    if problem:
        raise MapError(problem)
    return Loop.from_chain(lanelets, order)


def _lanelets(root, osm_path: str) -> Dict[int, Lanelet]:
    nodes = {}
    for n in root.findall('node'):
        tags = {t.get('k'): t.get('v') for t in n.findall('tag')}
        if 'local_x' not in tags or 'local_y' not in tags:
            continue
        nodes[n.get('id')] = (float(tags['local_x']), float(tags['local_y']),
                              float(tags.get('ele', 0.0) or 0.0))
    ways = {w.get('id'): [nd.get('ref') for nd in w.findall('nd')] for w in root.findall('way')}
    out = {}
    for rel in root.findall('relation'):
        tags = {t.get('k'): t.get('v') for t in rel.findall('tag')}
        if tags.get('type') != 'lanelet' or tags.get('subtype', 'road') != 'road':
            continue
        roles = {m.get('role'): m.get('ref') for m in rel.findall('member') if m.get('type') == 'way'}
        bounds = []
        for role in ('left', 'right'):
            refs = ways.get(roles.get(role))
            if not refs or len(refs) < 2:
                raise MapError(f'lanelet {rel.get("id")}: no {role} bound with two or more nodes')
            missing = [r for r in refs if r not in nodes]
            if missing:
                raise MapError(f'lanelet {rel.get("id")}: nodes {missing[:3]} carry no '
                               'local_x/local_y (projector_type: Local needs them)')
            bounds.append((np.array([nodes[r] for r in refs]), (refs[0], refs[-1])))
        lid = int(rel.get('id'))
        out[lid] = Lanelet(lid, bounds[0][0], bounds[1][0], bounds[0][1], bounds[1][1], tags)
    if not out:
        raise MapError(f'{osm_path}: no road lanelets')
    return out


def find_chain(lanelets: Dict[int, Lanelet]) -> Tuple[List[int], str]:
    """The road lanelets as one closed successor chain, from the lowest id.

    Returns (order, problem); problem is '' when the chain is closed and covers
    every road lanelet."""
    succ = {a: [b for b in lanelets if lanelets[b].follows(lanelets[a])] for a in lanelets}
    order = [min(lanelets)]
    while True:
        cur = order[-1]
        nxt = succ[cur]
        if not nxt:
            x, y = lanelets[cur].centre[-1, :2]
            return order, (f'lanelet {cur} has no successor (ends at x {x:.2f}, y {y:.2f}): '
                           'the next lanelet must start on the same two nodes')
        if len(nxt) > 1:
            return order, f'lanelet {cur} branches to {nxt}: one lane, no forks'
        if nxt[0] == order[0]:
            break
        if nxt[0] in order:
            return order, f'the chain from {order[0]} runs into a loop at {nxt[0]} without returning'
        order.append(nxt[0])
    extra = sorted(set(lanelets) - set(order))
    if extra:
        return order, f'road lanelets {extra} are not on the loop'
    return order, ''


@dataclass
class Loop:
    lanelets: Dict[int, Lanelet]
    order: List[int]
    xy: np.ndarray        # (N, 2) centreline around the loop, not repeating the first point
    lane: np.ndarray      # (N,) lanelet id of each sample
    s: np.ndarray         # (N,) arc length of each sample from the start of order[0]
    length: float
    starts: Dict[int, float]   # arc length where each lanelet begins

    @classmethod
    def from_chain(cls, lanelets, order):
        xy, lane, starts, s0 = [], [], {}, 0.0
        for lid in order:
            c = lanelets[lid].centre[:, :2]
            starts[lid] = s0
            xy.append(c[:-1])     # the next lanelet starts where this one ends
            lane.append(np.full(len(c) - 1, lid))
            s0 += polyline_length(c)
        xy, lane = np.vstack(xy), np.concatenate(lane)
        closed = np.vstack([xy, xy[:1]])
        seg = np.hypot(*np.diff(closed, axis=0).T)
        s = np.concatenate([[0.0], np.cumsum(seg)[:-1]])
        return cls(lanelets, order, xy, lane, s, float(np.sum(seg)), starts)

    def signed_area(self) -> float:
        return signed_area(self.xy)

    def wrap(self, s: float) -> float:
        return s % self.length

    def pose_at(self, s: float) -> Pose2D:
        s = self.wrap(s)
        closed = np.vstack([self.xy, self.xy[:1]])
        ss = np.append(self.s, self.length)
        i = min(int(np.searchsorted(ss, s, side='right')) - 1, len(self.xy) - 1)
        a, b = closed[i], closed[i + 1]
        t = (s - ss[i]) / max(ss[i + 1] - ss[i], 1e-9)
        p = a + t * (b - a)
        return float(p[0]), float(p[1]), math.atan2(b[1] - a[1], b[0] - a[0])

    def lane_at(self, s: float) -> int:
        s = self.wrap(s)
        i = int(np.searchsorted(self.s, s, side='right')) - 1
        return int(self.lane[max(i, 0)])

    def project(self, x: float, y: float) -> float:
        """Arc length of the centreline point nearest (x, y)."""
        closed = np.vstack([self.xy, self.xy[:1]])
        a, b = closed[:-1], closed[1:]
        ab = b - a
        t = np.clip(np.sum((np.array([x, y]) - a) * ab, axis=1)
                    / np.maximum(np.sum(ab * ab, axis=1), 1e-12), 0.0, 1.0)
        d = np.linalg.norm(a + t[:, None] * ab - np.array([x, y]), axis=1)
        i = int(np.argmin(d))
        return float(self.s[i] + t[i] * np.hypot(*ab[i]))

    def contains(self, x: float, y: float, tol: float = 0.0) -> bool:
        """(x, y) inside some lanelet, or within tol of the centreline band's edge."""
        for ll in self.lanelets.values():
            if point_in_polygon(x, y, ll.polygon):
                return True
        if tol > 0.0:
            return any(point_polyline_distance(np.array([[x, y]]), np.vstack([ll.polygon, ll.polygon[:1]]))[0] <= tol
                       for ll in self.lanelets.values())
        return False


def load_loop(map_dir: str) -> Loop:
    return loop_from_lanelets(read_lanelets(os.path.join(map_dir, mapdir.LANELET)))

