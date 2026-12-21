"""The drive preflight's ladder and verdicts, without a running stack:
python3 -m pytest scripts/testing/drive/test_preflight.py"""
import sys
from pathlib import Path
from types import SimpleNamespace as NS

sys.path.insert(0, str(Path(__file__).resolve().parent))
import preflight as pf  # noqa: E402
from preflight import FAIL, PASS, SKIP, WARN  # noqa: E402

SIM_NODES = pf.COMMON_NODES + ['/rc_sim_plant']


def engaged():
    return {
        'nodes': SIM_NODES, 'sim': True, 'init_state': 3,
        'pose_rates': {'/localization/kinematic_state': 50.0},
        'pose_pubs': {'/localization/kinematic_state': 1},
        'route_state': 2,
        'opmode': {'mode': 2, 'available': True, 'in_transition': False, 'control_enabled': True},
        'mrm': {'state': 1, 'behavior': 1}, 'autoware_state': 5,
        'traj_hz': 10.0, 'traj_vmax': 6.0, 'vlimit_current': 11.5,
        'cmd_hz': 33.0, 'cmd_v': 1.9,
        'diags': {'autonomous_emergency_braking: aeb_emergency_stop': (0, 'No Collision'),
                  'control_validator: control_validation_latency': (0, 'validated.'),
                  'planning_validator: trajectory_validation_size': (0, 'validated.')},
    }


def levels(results, check):
    return [lv for lv, name, _ in results if name == check]


def test_engaged_stack_passes():
    r = pf.evaluate(engaged())
    assert FAIL not in [x[0] for x in r]
    assert pf.verdict(r) == (0, None)


def test_no_nodes_stops_the_ladder():
    r = pf.evaluate({'nodes': []})
    assert len(r) == 1 and r[0][0] == FAIL
    assert pf.verdict(r)[0] == 1


def test_before_init_the_first_fail_is_localization():
    s = engaged()
    s.update(init_state=1, route_state=1, traj_hz=0.0, cmd_hz=0.0, autoware_state=1,
             opmode={'mode': 1, 'available': False, 'in_transition': False,
                     'control_enabled': False})
    r = pf.evaluate(s)
    status, first = pf.verdict(r)
    assert status == 1 and first[1] == 'localization'
    # no route: the missing trajectory and command are its consequences, not new failures
    assert levels(r, 'trajectory') == [WARN] and levels(r, 'control') == [WARN]
    # not engaged, so manual control is not a failure yet
    assert levels(r, 'mode') == [FAIL]


def test_route_set_mode_available_passes_not_engaged():
    s = engaged()
    s['opmode'] = {'mode': 1, 'available': True, 'in_transition': False, 'control_enabled': False}
    s['cmd_v'] = 0.0
    r = pf.evaluate(s)
    assert levels(r, 'mode') == [PASS] and pf.verdict(r)[0] == 0


def test_mode_unavailable_lists_blockers():
    s = engaged()
    s['opmode'] = {'mode': 1, 'available': False, 'in_transition': False, 'control_enabled': True}
    s['blockers'] = [('ERROR', '/adapi/node/routing: state', '2')]
    r = pf.evaluate(s)
    i = next(i for i, x in enumerate(r) if x[1] == 'mode')
    assert r[i][0] == FAIL and r[i + 1][0] == SKIP and 'routing' in r[i + 1][2]


def test_route_set_but_no_trajectory_fails():
    s = engaged()
    s['traj_hz'] = 0.0
    assert levels(pf.evaluate(s), 'trajectory') == [FAIL]


def test_zero_speed_limit_fails_where_it_applies():
    s = engaged()
    s.update(vlimit_default=0.0, vlimit_current=0.0)
    lv = levels(pf.evaluate(s), 'speed limit')
    assert lv == [WARN, SKIP, FAIL]   # default (a source), max_velocity unheard, the smoother's
    s.pop('vlimit_current')
    assert levels(pf.evaluate(s), 'speed limit')[0] == FAIL


def test_engaged_but_plan_says_stop_warns():
    s = engaged()
    s.update(traj_vmax=0.0, cmd_v=0.0)
    assert levels(pf.evaluate(s), 'trajectory') == [WARN]


def test_mrm_and_aeb_errors_fail():
    s = engaged()
    s['mrm'] = {'state': 2, 'behavior': 2}
    s['diags']['autonomous_emergency_braking: aeb_emergency_stop'] = (2, 'collision')
    r = pf.evaluate(s)
    assert levels(r, 'mrm') == [FAIL]
    assert FAIL in levels(r, 'validators')
    assert pf.verdict(r)[1][1] == 'mrm'


def test_car_requires_ekf_and_a_pose_estimator():
    _, miss = pf.missing_nodes(pf.COMMON_NODES, sim=False)
    assert miss == ['/localization/pose_twist_fusion_filter/ekf_localizer',
                    '^/localization/pose_estimator/']
    names = pf.COMMON_NODES + ['/localization/pose_twist_fusion_filter/ekf_localizer',
                               '/localization/pose_estimator/ndt_scan_matcher']
    assert pf.missing_nodes(names, sim=False)[1] == []


def test_ndt_poor_match_warns():
    s = engaged()
    s['ndt'] = {'nvtl': 1.5, 'iterations': 30, 'exe_time_ms': 20}
    assert levels(pf.evaluate(s), 'pose') == [PASS, WARN]


def test_graph_blockers_finds_deepest_non_ok_units():
    struct = NS(
        nodes=[NS(path='/autoware/modes/autonomous'), NS(path='/autoware/routing')],
        diags=[NS(name='routing: state', parent=1)],
        links=[NS(parent=0, child=1)])
    status = NS(nodes=[NS(level=b'\x02'), NS(level=b'\x02')],
                diags=[NS(level=b'\x02', message='unset')])
    assert pf.graph_blockers(struct, status) == [('ERROR', 'routing: state', 'unset')]
    status.nodes[0].level = b'\x00'
    assert pf.graph_blockers(struct, status) == []
    assert pf.graph_blockers(struct, NS(nodes=[], diags=[])) is None


EKF_POSE, KINEMATIC = pf.POSE_TOPICS


def test_pose_falls_back_when_the_ekf_topic_has_no_publisher():
    # a planning simulator on a map: the EKF pose topic is in the graph (subscribers only), silent
    rates = {EKF_POSE: 0.0, KINEMATIC: 50.0}
    pubs = {EKF_POSE: 0, KINEMATIC: 1}
    assert pf.pick_pose(rates, pubs) == KINEMATIC
    s = engaged()
    s.update(pose_rates=rates, pose_pubs=pubs)
    r = pf.evaluate(s)
    assert levels(r, 'pose') == [PASS] and KINEMATIC in r[2][2]


def test_pose_prefers_the_ekf_when_it_publishes():
    assert pf.pick_pose({EKF_POSE: 50.0, KINEMATIC: 50.0}, {EKF_POSE: 1, KINEMATIC: 1}) == EKF_POSE
    # published but silent: judge the EKF (a stalled EKF on the car is the failure to report)
    assert pf.pick_pose({EKF_POSE: 0.0}, {EKF_POSE: 1}) == EKF_POSE
    assert pf.pick_pose({EKF_POSE: 0.0}, {EKF_POSE: 0}) is None


def test_mrm_from_planning_validator_is_the_first_fail_and_names_it():
    s = engaged()
    s['mrm'] = {'state': 3, 'behavior': 2}
    s['diags']['planning_validator: trajectory_validation_relative_angle'] = (
        2, 'relative angle is too large')
    r = pf.evaluate(s)
    status, first = pf.verdict(r)
    assert status == 1 and first[1] == 'mrm'
    assert 'trajectory_validation_relative_angle' in first[2]
    assert 'relative angle is too large' in first[2]
