"""`just map check-lanelet MAP_DIR`: is the lanelet2 loop drivable?

    check_lanelet MAP_DIR [--direction any|cw|ccw] [--start-boundary [MIN,MAX]]
                  [--goal-behind 1.0]

The requirements, each PASS or FAIL:

  loop          the road lanelets form one closed chain by successor relations
                (the next lanelet starts on the same two nodes the previous ends on)
  direction     the loop's turning sense seen from above (z up): reported always,
                required only with --direction cw or ccw (default any)
  speed limits  every lanelet has speed_limit set, above 0 and at most 10 km/h
  start boundary  opt-in (--start-boundary, default 0.4,0.6 when given without a
                value): a lanelet boundary MIN..MAX m behind the map origin (where the
                mapping recording began), along the loop

Without --start-boundary the same measurement is printed as a hint. The single-goal
lap it is about: the goal, about 1.0 m behind the start, must fall in the lanelet BEFORE the
start's: with goal and start in one lanelet Autoware routes the 1 m behind the car, and
with the boundary too close behind the car the planner's look-behind finds the goal and
cuts the path there (the operator simulation: 0.14 and 0.25 m past did not move, 0.62 m did).
So the boundary goes 0.4-0.6 m behind the start mark and the goal about 1.0 m behind
it, 0.4-0.6 m into the previous lanelet. A hint below the table says where the
boundary and the goal fall, and which way the loop leaves the start mark (the direction
to drag for 2D Pose Estimate).

Exit 0 only when every requirement passes. The result is recorded in the map folder's
map_tools.yaml (lanelet_check). To drive the loop in simulation, run the RC simulator
on the map (it runs the RC car's planning files):
`just sim rc map:=MAP_DIR`.
"""

import argparse
import math
import os
import sys
from dataclasses import asdict, dataclass
from typing import List, Optional

from autosdv_map_tools import lanelet_speed, mapdir
from autosdv_map_tools.lanelet_map import Loop, MapError, find_chain, read_lanelets

GOAL_BEHIND = 1.0     # m: the run's 2D Goal Pose behind the start (0.7 m was unreliable)
# m: the goal this far before the boundary, at least (measured: 1.0 m behind a start
# 0.5 m past it drove; 0.2 m before it did not move)
GOAL_CLEAR = 0.4  # the spec: a 0.4-0.6 m boundary with the goal 1.0 m behind
ORIGIN_OFF_LOOP = 1.0  # m from the centreline: the recording did not start on the loop
# m behind the origin: the start boundary. Below 0.4 the operator simulation did not move (0.14,
# 0.25 m); above 0.6 the 1.0 m goal falls within 0.4 m of the boundary, the failing class
# (0.2 m before it did not move).
BOUNDARY_MIN, BOUNDARY_MAX = 0.4, 0.6


@dataclass
class Result:
    requirement: str
    ok: Optional[bool]    # None: not run (an earlier failure leaves nothing to measure)
    value: str = ''
    reason: str = ''


# ------------------------------------------------------------------ the checks

DIRECTIONS = ('any', 'cw', 'ccw')
DEFAULT_BOUNDARY = (BOUNDARY_MIN, BOUNDARY_MAX)


def checks(map_dir: str, direction: str = 'any', boundary=None):
    """([Result], Loop or None). boundary: (min, max) m to require a start boundary."""
    if direction not in DIRECTIONS:
        raise ValueError(f'direction {direction!r}: one of {", ".join(DIRECTIONS)}')
    try:
        lanelets = read_lanelets(os.path.join(map_dir, mapdir.LANELET))
    except MapError as e:
        msg = str(e)
        others = sorted(f for f in os.listdir(map_dir) if f.endswith('.osm') and f != mapdir.LANELET) \
            if not os.path.isfile(os.path.join(map_dir, mapdir.LANELET)) else []
        if others:   # a map editor's export under another name (lanelet2_maps.osm, seen)
            msg = (f'no {mapdir.LANELET}, but {", ".join(others)}: rename it to {mapdir.LANELET} '
                   '(Autoware loads that name only)')
        return [Result('loop', False, '', msg),
                Result('direction', None, '', 'needs a readable map'),
                Result('speed limits', None, '', 'needs a readable map')], None
    if not lanelets:
        return [Result('loop', False, '', 'no road lanelets in the file'),
                Result('direction', None, '', 'needs the closed loop'),
                Result('speed limits', None, '', 'needs lanelets')], None
    res = []
    order, problem = find_chain(lanelets)
    loop = None
    if problem:
        res.append(Result('loop', False, f'{len(order)} of {len(lanelets)} chained', problem))
        res.append(Result('direction', None, '', 'needs the closed loop'))
    else:
        loop = Loop.from_chain(lanelets, order)
        res.append(Result('loop', True, f'{len(order)} lanelets, {loop.length:.1f} m'))
        area = loop.signed_area()
        sense = 'cw' if area < 0 else 'ccw'
        ok = direction in ('any', sense)
        res.append(Result('direction', ok, f'{sense}, signed area {area:+.1f} m^2',
                          '' if ok else f'the loop runs {sense} seen from above, {direction} '
                          'required: redraw it the other way round (lanelets point the way the '
                          'car drives)'))
    ok, value, reason = lanelet_speed.check(lanelets)
    res.append(Result('speed limits', ok, value,
                      reason + ('; set each lanelet\'s speed limit in Vector Map Builder'
                                if reason else '')))
    if boundary is not None:
        res.append(boundary_check(loop, window=boundary))
    return res, loop


def boundary_check(loop: Optional[Loop], origin=(0.0, 0.0), window=DEFAULT_BOUNDARY) -> Result:
    """The start boundary: a lanelet boundary window[0]..window[1] m behind the origin."""
    lo, hi = window
    if loop is None:
        return Result('start boundary', None, '', 'needs the closed loop')
    h = start_hint(loop, origin, window=window)
    if h.off_loop > ORIGIN_OFF_LOOP:
        return Result('start boundary', False, f'origin {h.off_loop:.1f} m off the loop',
                      'the map origin is the start mark: the mapping recording must start with '
                      'the car on the start mark, on the loop')
    ok = lo <= h.behind <= hi
    return Result('start boundary', ok, f'{h.behind:.2f} m behind the origin',
                  '' if ok else f'split the lanelet so that one begins {lo:g}-{hi:g} m behind '
                  'the start mark (the map origin)')


def static_checks(map_dir: str, direction: str = 'any', boundary=None) -> List[Result]:
    return checks(map_dir, direction, boundary)[0]


@dataclass
class StartHint:
    s_origin: float          # the origin projected onto the loop, arc length
    off_loop: float          # m from the origin to the centreline
    lanelet: int             # the lanelet the origin projects into
    behind: float            # m from the nearest boundary behind the origin, along the loop
    previous: int            # the lanelet before it
    near: bool               # window[0] <= behind <= window[1]
    goal_lanelet: int        # where a goal goal_behind m behind the start falls
    goal_behind: float
    heading_deg: float = 0.0  # the loop's direction at the origin, from +x, counter-clockwise
    axis: str = '+x'         # the map axis nearest that direction
    window: tuple = DEFAULT_BOUNDARY   # the start-boundary window the hint judges against

    @property
    def goal_in_previous(self) -> bool:
        return self.goal_lanelet != self.lanelet

    def text(self) -> str:
        lines = [f'the map origin (the start mark) projects onto lanelet {self.lanelet}, '
                 f'{self.behind:.2f} m past its start (lanelet {self.previous} ends there)']
        if self.off_loop > ORIGIN_OFF_LOOP:
            lines.append(f'the origin is {self.off_loop:.1f} m off the loop: did the mapping '
                         'recording start on the start mark?')
        lines.append(f'the loop leaves the start mark towards the map\'s {self.axis} '
                     f'(heading {self.heading_deg:.0f} deg): drag that way for 2D Pose Estimate')
        lines.append(('good, the start lanelet begins ' if self.near else
                      'NOT good: split the lanelet so that one begins ')
                     + f'{self.window[0]:g}-{self.window[1]:g} m behind the start mark')
        least = self.behind + GOAL_CLEAR
        if self.goal_in_previous and self.goal_behind >= least:
            lines.append(f'a goal {self.goal_behind:g} m behind the start falls in lanelet '
                         f'{self.goal_lanelet}, the previous one: good')
        elif self.goal_in_previous:
            lines.append(f'a goal {self.goal_behind:g} m behind the start falls in lanelet '
                         f'{self.goal_lanelet}, only {self.goal_behind - self.behind:.2f} m '
                         f'before the boundary: put it at least {least:.1f} m behind the start')
        else:
            lines.append(f'a goal {self.goal_behind:g} m behind the start falls in lanelet '
                         f'{self.goal_lanelet}, the start\'s own: put it at least {least:.1f} m '
                         'behind the start, or split the lanelet')
        return '\n'.join('  hint: ' + ln for ln in lines)

    def as_dict(self) -> dict:
        d = asdict(self)
        d['window'] = list(self.window)
        return {k: (round(v, 3) if isinstance(v, float) else v) for k, v in d.items()}


def start_hint(loop: Loop, origin=(0.0, 0.0), goal_behind: float = GOAL_BEHIND,
               window=DEFAULT_BOUNDARY) -> StartHint:
    s0 = loop.project(*origin)
    x, y, _ = loop.pose_at(s0)
    lid = loop.lane_at(s0)
    behind = loop.wrap(s0 - loop.starts[lid])
    previous = loop.order[loop.order.index(lid) - 1]
    x1, y1, _ = loop.pose_at(s0 + 0.5)
    dx, dy = x1 - x, y1 - y
    heading = math.degrees(math.atan2(dy, dx))
    axis = ('+x' if dx > 0 else '-x') if abs(dx) >= abs(dy) else ('+y' if dy > 0 else '-y')
    return StartHint(s_origin=s0, off_loop=float(((x - origin[0]) ** 2 + (y - origin[1]) ** 2) ** 0.5),
                     lanelet=lid, behind=behind, previous=previous, near=window[0] <= behind <= window[1],
                     goal_lanelet=loop.lane_at(s0 - goal_behind), goal_behind=goal_behind,
                     heading_deg=heading, axis=axis, window=tuple(window))


def table(results: List[Result]) -> str:
    rows = [('requirement', 'result', 'measured', 'reason')]
    for r in results:
        rows.append((r.requirement, {True: 'PASS', False: 'FAIL', None: '-'}[r.ok], r.value, r.reason))
    w = [max(len(row[k]) for row in rows) for k in range(3)]
    return '\n'.join(f'  {a:<{w[0]}}  {b:<{w[1]}}  {c:<{w[2]}}  {d}'.rstrip() for a, b, c, d in rows)


def _window(text: str):
    try:
        lo, hi = (float(v) for v in text.split(','))
    except ValueError:
        raise argparse.ArgumentTypeError(f'{text!r}: MIN,MAX in metres, e.g. 0.4,0.6')
    if not 0 <= lo <= hi:
        raise argparse.ArgumentTypeError(f'{text!r}: needs 0 <= MIN <= MAX')
    return (lo, hi)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog='check_lanelet', description='Check a lanelet2 loop.')
    ap.add_argument('map_dir')
    ap.add_argument('--direction', choices=DIRECTIONS, default='any',
                    help='require a clockwise (cw) or counter-clockwise (ccw) loop (default any)')
    ap.add_argument('--start-boundary', nargs='?', type=_window, const=DEFAULT_BOUNDARY,
                    default=None, metavar='MIN,MAX',
                    help='require a lanelet boundary MIN..MAX m behind the map origin '
                    f'(default {BOUNDARY_MIN:g},{BOUNDARY_MAX:g} when given without a value)')
    ap.add_argument('--goal-behind', type=float, default=GOAL_BEHIND,
                    help=f'm from the start back to the one goal (default {GOAL_BEHIND:g})')
    args = ap.parse_args(argv)
    if not os.path.isdir(args.map_dir):
        print(f'error: {args.map_dir} is not a directory', file=sys.stderr)
        return 2

    results, loop = checks(args.map_dir, args.direction, args.start_boundary)
    window = args.start_boundary or DEFAULT_BOUNDARY
    hint = start_hint(loop, goal_behind=args.goal_behind, window=window) if loop is not None else None
    print(table(results))
    if hint is not None:
        print(hint.text())
    passed = all(r.ok for r in results)
    data = {
        'passed': bool(passed),
        'goal_behind': args.goal_behind,
        'direction': args.direction,
        'start_boundary': list(args.start_boundary) if args.start_boundary else None,
        'lanelet_sha256': mapdir.sha256(os.path.join(args.map_dir, mapdir.LANELET))
        if os.path.isfile(os.path.join(args.map_dir, mapdir.LANELET)) else None,
        'results': [asdict(r) for r in results],
        'start_hint': hint.as_dict() if hint is not None else None,
    }
    mapdir.record_step(args.map_dir, 'lanelet_check', data)
    print('\nPASS' if passed else '\nFAIL')
    return 0 if passed else 1


if __name__ == '__main__':
    sys.exit(main())
