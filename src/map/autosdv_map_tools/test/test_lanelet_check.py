"""The lanelet loop check and its start hint."""

import os
import re

import pytest

import synthetic_map as fixtures
from autosdv_map_tools import lanelet_check, mapdir
from autosdv_map_tools.lanelet_map import MapError, find_chain, load_loop, read_lanelets
from synthetic_map import make_map


def rows(map_dir, direction='cw', boundary=lanelet_check.DEFAULT_BOUNDARY):
    """The loop-strict checks (cw, start boundary) unless told otherwise."""
    return {r.requirement: r for r in lanelet_check.static_checks(map_dir, direction, boundary)}


@pytest.fixture(scope='module')
def maps(tmp_path_factory):
    base = tmp_path_factory.mktemp('maps')
    return {v: make_map(base, v) for v in fixtures.VARIANTS}


def test_exactly_four_requirements(maps):
    assert list(rows(maps['good'])) == ['loop', 'direction', 'speed limits', 'start boundary']


def test_defaults_are_loop_direction_and_speed_only(maps):
    r = rows(maps['good'], 'any', None)
    assert list(r) == ['loop', 'direction', 'speed limits']
    # either sense passes by default, and the sense is reported
    ccw = rows(maps['ccw'], 'any', None)
    assert ccw['direction'].ok and ccw['direction'].value.startswith('ccw')
    assert r['direction'].value.startswith('cw')
    # the far origin fails only when the start boundary is asked for
    assert all(x.ok for x in rows(maps['far'], 'any', None).values())


def test_direction_option(maps):
    assert rows(maps['ccw'], 'ccw', None)['direction'].ok
    assert rows(maps['good'], 'ccw', None)['direction'].ok is False
    with pytest.raises(ValueError):
        lanelet_check.static_checks(maps['good'], 'up')


def test_good_passes_every_check(maps):
    r = rows(maps['good'])
    assert all(x.ok for x in r.values()), lanelet_check.table(list(r.values()))


@pytest.mark.parametrize('variant, failing', [('ccw', 'direction'), ('gap', 'loop')])
def test_each_variant_fails_its_requirement_only(maps, variant, failing):
    r = rows(maps[variant])
    assert r[failing].ok is False, lanelet_check.table(list(r.values()))
    assert r[failing].reason
    # reversing the loop moves the origin relative to the boundaries, so the start
    # boundary of the counter-clockwise variant is not this test's concern
    others = [x for k, x in r.items() if k != failing and k != 'start boundary']
    # after a broken chain the direction cannot be measured (None), but nothing else fails
    assert all(x.ok in (True, None) for x in others), lanelet_check.table(list(r.values()))


@pytest.mark.parametrize('bad', ['12', '0', None])
def test_speed_limit_row(tmp_path, bad):
    d = make_map(tmp_path, 'good')
    p = os.path.join(d, mapdir.LANELET)
    text = open(p).read()
    tag = re.search(r'\s*<tag k="speed_limit" v="[^"]*"/>', text)
    new = '' if bad is None else f'\n    <tag k="speed_limit" v="{bad}"/>'
    open(p, 'w').write(text[:tag.start()] + new + text[tag.end():])
    r = rows(d)
    assert r['speed limits'].ok is False and r['loop'].ok and r['direction'].ok


def test_width_corners_and_clearance_are_not_checked(tmp_path):
    # a 0.4 m lane with 0.4 m corners used to fail; it is the map author's choice now
    d = os.path.join(str(tmp_path), 'narrow')
    fixtures.write_map(d)
    with open(os.path.join(d, mapdir.LANELET), 'w') as f:
        f.write(fixtures.lanelet_osm(width=0.4, radius=0.4))
    # the tight corners move the origin's projection; the start boundary is not the point
    assert all(x.ok for k, x in rows(d).items() if k != 'start boundary')


def test_main_records_and_exits(maps):
    assert lanelet_check.main([maps['good'], '--direction', 'cw', '--start-boundary']) == 0
    meta = mapdir.load_meta(maps['good'])['lanelet_check']
    assert meta['passed'] is True
    assert meta['start_hint']['near'] is True
    assert lanelet_check.main([maps['ccw'], '--direction', 'cw']) == 1
    meta = mapdir.load_meta(maps['ccw'])['lanelet_check']
    assert meta['passed'] is False and meta['direction'] == 'cw'
    assert lanelet_check.main([maps['ccw']]) == 0      # any direction by default
    assert mapdir.load_meta(maps['ccw'])['lanelet_check']['start_boundary'] is None


def test_start_boundary_too_far_fails(maps, capsys):
    r = rows(maps['far'])
    assert r['start boundary'].ok is False and '2.00 m behind' in r['start boundary'].value
    assert all(x.ok for k, x in r.items() if k != 'start boundary')
    assert lanelet_check.main([maps['far'], '--start-boundary']) == 1
    assert lanelet_check.main([maps['far']]) == 0      # off by default: a hint only
    assert "the start's own" in capsys.readouterr().out


@pytest.mark.parametrize('into, ok', [(0.2, False), (0.35, False), (0.45, True), (0.55, True), (0.7, False), (1.0, False)])
def test_start_boundary_window(into, ok):
    from autosdv_map_tools.lanelet_map import lanelets_from_text, loop_from_lanelets
    loop = loop_from_lanelets(lanelets_from_text(fixtures.lanelet_osm()))
    first = loop.order[0]
    x, y, _ = loop.pose_at(loop.starts[first] + into)
    assert lanelet_check.boundary_check(loop, (x, y)).ok is ok


def test_start_hint_numbers(maps):
    near = lanelet_check.start_hint(load_loop(maps['good']))
    assert near.behind == pytest.approx(fixtures.ORIGIN_INTO, abs=0.03)
    assert near.near and near.goal_in_previous and near.off_loop < 0.02
    assert near.goal_lanelet == near.previous
    far = lanelet_check.start_hint(load_loop(maps['far']))
    assert far.behind == pytest.approx(2.0, abs=0.03)
    assert not far.near and not far.goal_in_previous
    # the loop leaves the origin along +x in the fixture, and the hint says so
    assert near.axis in ('+x', '-x', '+y', '-y')
    assert near.axis in near.text()
    # a goal far enough back reaches the previous lanelet
    assert lanelet_check.start_hint(load_loop(maps['far']), goal_behind=2.5).goal_in_previous


def test_chain_order_and_gap(maps):
    lanelets = read_lanelets(os.path.join(maps['good'], mapdir.LANELET))
    order, problem = find_chain(lanelets)
    assert problem == '' and len(order) == 4 and order[0] == min(lanelets)
    with pytest.raises(MapError, match='no successor'):
        load_loop(maps['gap'])


def test_start_hint_heading_axis():
    from autosdv_map_tools.lanelet_map import lanelets_from_text, loop_from_lanelets
    loop = loop_from_lanelets(lanelets_from_text(fixtures.lanelet_osm()))
    s0 = loop.starts[loop.order[0]] + 0.5
    x, y, _ = loop.pose_at(s0)
    x1, y1, _ = loop.pose_at(s0 + 0.5)
    expect = ('+x' if x1 > x else '-x') if abs(x1 - x) >= abs(y1 - y) else ('+y' if y1 > y else '-y')
    assert lanelet_check.start_hint(loop, (x, y)).axis == expect


def test_boundary_outside_window_is_not_called_good(maps):
    far = lanelet_check.start_hint(load_loop(maps['far']))
    assert 'good, the start lanelet' not in far.text()


def test_misnamed_lanelet_file_names_the_rename(maps, tmp_path):
    """A zip from the map editor shipped lanelet2_maps.osm: say which file to rename."""
    import shutil
    d = tmp_path / 'misnamed'
    shutil.copytree(maps['good'], d)
    os.rename(d / mapdir.LANELET, d / 'lanelet2_maps.osm')
    results, loop = lanelet_check.checks(str(d))
    assert loop is None
    assert results[0].ok is False
    assert 'lanelet2_maps.osm' in results[0].reason and mapdir.LANELET in results[0].reason


def test_start_boundary_custom_window(maps):
    r = rows(maps['far'], 'any', (1.5, 2.5))
    assert r['start boundary'].ok
    assert lanelet_check.main([maps['far'], '--start-boundary', '1.5,2.5']) == 0
    with pytest.raises(SystemExit):
        lanelet_check.main([maps['far'], '--start-boundary', '2,1'])
