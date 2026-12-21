#!/usr/bin/env python3
"""Drive preflight: why won't the car engage, or why won't it move?

Run it beside a running autosdv.launch.yaml stack (or `just sim rc`, the indoor
planning sim, a logging simulation), in another terminal:

    just tool preflight
    just tool preflight --window 5          sample rates for 5 s instead of 3

It only reads: no service calls, no publishing. One line per check, PASS /
WARN / FAIL with a hint, in the order Autoware needs them to hold -- the
"won't engage" ladder -- and exit status 1 if any FAIL. The first FAIL is the
rung to fix first; the ones below it are usually its consequences.

  nodes        the nodes engage depends on are alive (localization ones only
               when no simulator stands in for them)
  localization /api/localization/initialization_state is INITIALIZED
  pose         the EKF's pose rate (kinematic_state in a simulator) and, when
               an NDT runs, its NVTL, iterations and time
  route        /api/routing/state is SET
  mode         /api/operation_mode/state: autonomous available, current mode;
               when unavailable, the diagnostic graph units that block it
  mrm          /system/fail_safe/mrm_state is NORMAL
  autoware     /autoware/state, if published
  trajectory   /planning/scenario_planning/trajectory rate and its top speed
  speed limit  max_velocity_default (autosdv_speed_limit, RViz), max_velocity
               (the selector's pick, on change only) and current_max_velocity
               (what the velocity smoother obeys)
  control      /control/command/control_cmd rate and the commanded speed
  validators   AEB, control_validator and planning_validator on /diagnostics

The verdict logic (evaluate()) is pure, tested by test_preflight.py without ROS.
"""

import argparse
import re
import sys
import time

PASS, WARN, FAIL, SKIP = 'PASS', 'WARN', 'FAIL', 'SKIP'

# ------------------------------------------------------------------ names and numbers

INIT_STATES = {0: 'UNKNOWN', 1: 'UNINITIALIZED', 2: 'INITIALIZING', 3: 'INITIALIZED'}
ROUTE_STATES = {0: 'UNKNOWN', 1: 'UNSET', 2: 'SET', 3: 'ARRIVED', 4: 'CHANGING'}
MODES = {0: 'UNKNOWN', 1: 'STOP', 2: 'AUTONOMOUS', 3: 'LOCAL', 4: 'REMOTE'}
MRM_STATES = {0: 'UNKNOWN', 1: 'NORMAL', 2: 'MRM_OPERATING', 3: 'MRM_SUCCEEDED', 4: 'MRM_FAILED'}
MRM_BEHAVIORS = {0: 'UNKNOWN', 1: 'NONE', 2: 'EMERGENCY_STOP', 3: 'COMFORTABLE_STOP', 4: 'PULL_OVER'}
AUTOWARE_STATES = {1: 'INITIALIZING', 2: 'WAITING_FOR_ROUTE', 3: 'PLANNING',
                   4: 'WAITING_FOR_ENGAGE', 5: 'DRIVING', 6: 'ARRIVED_GOAL', 7: 'FINALIZING'}
DIAG_LEVELS = {0: 'OK', 1: 'WARN', 2: 'ERROR', 3: 'STALE'}
INITIALIZED, ROUTE_SET, ROUTE_ARRIVED = 3, 2, 3
STOP, AUTONOMOUS = 1, 2
MRM_NORMAL = 1

# a node is required if listed; 're:' entries match any node by regex
COMMON_NODES = [
    '/control/vehicle_cmd_gate', '/control/trajectory_follower/controller_node_exe',
    '/control/autoware_operation_mode_transition_manager',
    '/planning/mission_planning/mission_planner',
    '/planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner',
    '/planning/scenario_planning/scenario_selector', '/planning/scenario_planning/velocity_smoother',
    '/system/mrm_handler', '/system/aggregator', '/system/converter',
    '/adapi/node/localization', '/adapi/node/routing', '/adapi/node/operation_mode',
    '/autosdv/actuator_node', '/robot_state_publisher',
]
# a simulator replaces these (rc_sim_plant / simple_planning_simulator publish the pose)
CAR_NODES = ['/localization/pose_twist_fusion_filter/ekf_localizer',
             're:^/localization/pose_estimator/']
SIM_MARKERS = ('rc_sim_plant', 'simple_planning_simulator')

POSE_TOPICS = ['/localization/pose_twist_fusion_filter/pose', '/localization/kinematic_state']
NDT = {  # topic suffix under /localization/pose_estimator/ -> label
    'nearest_voxel_transformation_likelihood': 'nvtl',
    'iteration_num': 'iterations',
    'exe_time_ms': 'exe_time_ms',
}
TRAJECTORY = '/planning/scenario_planning/trajectory'
CONTROL_CMD = '/control/command/control_cmd'
VLIMIT_DEFAULT = '/planning/scenario_planning/max_velocity_default'
VLIMIT = '/planning/scenario_planning/max_velocity'
VLIMIT_CURRENT = '/planning/scenario_planning/current_max_velocity'
VALIDATORS = ('autonomous_emergency_braking', 'control_validator', 'planning_validator')

# (fail below, warn below) [Hz]
POSE_HZ = (10.0, 30.0)        # the EKF publishes at 50 Hz
TRAJ_HZ = (2.0, 5.0)          # planning ~10 Hz
CMD_HZ = (10.0, 25.0)         # the controller 30 Hz
NVTL_MIN = 2.3                # Autoware's converged_param_nearest_voxel_transformation_likelihood
ITER_MAX = 30                 # ndt max_iterations: hitting it every scan means not converging
EXE_MS_MAX = 100.0


# ------------------------------------------------------------------ verdicts (pure)

def missing_nodes(names, sim):
    want = COMMON_NODES + ([] if sim else CAR_NODES)
    out = []
    for w in want:
        if w.startswith('re:'):
            if not any(re.search(w[3:], n) for n in names):
                out.append(w[3:])
        elif w not in names:
            out.append(w)
    return want, out


def is_sim(names):
    return any(m in n for n in names for m in SIM_MARKERS)


def rate_level(hz, limits):
    fail, warn = limits
    return FAIL if hz < fail else WARN if hz < warn else PASS


def pick_pose(rates, pubs):
    """Which pose topic to judge: the first of POSE_TOPICS (EKF first) that actually
    delivered messages, else the first with a publisher, else None. A topic can be in the
    graph with subscribers only (the EKF's pose in a simulator that replaces the EKF), so
    presence alone says nothing."""
    for t in POSE_TOPICS:
        if rates.get(t, 0.0) > 0.0:
            return t
    return next((t for t in POSE_TOPICS if pubs.get(t, 0) > 0), None)


def validator_errors(diags):
    """[(name, message)] of the validator diagnostics at ERROR, sorted."""
    return sorted((k, m) for k, (lv, m) in diags.items() if lv == 2)


def graph_blockers(struct, status):
    """The deepest non-OK units under /autoware/modes/autonomous of a diagnostic graph
    (DiagGraphStruct, DiagGraphStatus, or anything shaped like them): [(level, name, msg)].
    None if the graph has no such unit or the two messages disagree."""
    def byte(v):
        return v[0] if isinstance(v, (bytes, bytearray)) else int(v)
    if struct is None or status is None or len(status.nodes) != len(struct.nodes) \
            or len(status.diags) != len(struct.diags):
        return None
    n = len(struct.nodes)
    names = [x.path for x in struct.nodes] + [x.name for x in struct.diags]
    level = [byte(x.level) for x in status.nodes] + [byte(x.level) for x in status.diags]
    msgs = [''] * n + [x.message for x in status.diags]
    children = {}
    for link in struct.links:
        children.setdefault(link.parent, []).append(link.child)
    for i, d in enumerate(struct.diags):
        if n + i not in children.get(d.parent, []):
            children.setdefault(d.parent, []).append(n + i)
    root = next((i for i, x in enumerate(struct.nodes) if x.path == '/autoware/modes/autonomous'),
                None)
    if root is None:
        return None
    if level[root] == 0:
        return []
    blockers, seen, stack = [], set(), [root]
    while stack:
        u = stack.pop()
        if u in seen:
            continue
        seen.add(u)
        bad = [c for c in children.get(u, []) if level[c] != 0]
        if bad:
            stack.extend(bad)
        elif level[u] != 0:
            blockers.append((DIAG_LEVELS.get(level[u], level[u]), names[u], msgs[u]))
    return sorted(blockers, key=lambda b: b[1])


def evaluate(s):
    """The ladder. `s` is a plain dict snapshot (see collect()); returns
    [(level, check, detail)] in ladder order. Missing keys mean 'not heard'."""
    r = []

    def add(level, name, detail):
        r.append((level, name, detail))

    names = s.get('nodes', [])
    sim = s.get('sim', False)
    if len(names) <= 1:
        add(FAIL, 'nodes', 'no ROS nodes visible: is the stack up, on this ROS_DOMAIN_ID and RMW '
            '(source scripts/env.sh)?')
        return r
    want, miss = missing_nodes(names, sim)
    add(FAIL if miss else PASS, 'nodes',
        f'{len(want) - len(miss)}/{len(want)} required nodes alive'
        + (' (simulator: localization nodes not required)' if sim else '')
        + (f'; missing {miss} -- see play_log/latest/node/<name>/err or the web UI :8081'
           if miss else ''))

    # ---- localization
    init = s.get('init_state')
    if init is None:
        add(FAIL, 'localization', 'no /api/localization/initialization_state (ADAPI down?)')
    elif init == INITIALIZED:
        add(PASS, 'localization', 'INITIALIZED')
    else:
        add(FAIL, 'localization', f'{INIT_STATES.get(init, init)}: give an initial pose '
            '(RViz 2D Pose Estimate, just tool tui I+n, or /api/localization/initialize)')

    # ---- pose
    rates = s.get('pose_rates') or {}
    pose_topic = pick_pose(rates, s.get('pose_pubs') or {})
    hz = rates.get(pose_topic, 0.0)
    if pose_topic is None:
        add(FAIL, 'pose', f'none of {POSE_TOPICS} has a publisher: the EKF is not running')
    else:
        lv = rate_level(hz, POSE_HZ)
        hint = ''
        if lv != PASS and sim:
            hint = ' -- the simulator runs slow (lockstep waiting, or the machine loaded)'
        elif lv != PASS:
            hint = (' -- EKF pose timeout raises MRM (docs/guides/mrm_troubleshooting.md); '
                    'is the NDT getting its cloud and the twist its IMU?')
        add(lv, 'pose', f'{pose_topic} {hz:.1f} Hz (fail < {POSE_HZ[0]:g}, '
            f'warn < {POSE_HZ[1]:g}){hint}')
    ndt = s.get('ndt') or {}
    if ndt:
        parts, lv = [], PASS
        if 'nvtl' in ndt:
            parts.append(f'NVTL {ndt["nvtl"]:.2f}')
            if ndt['nvtl'] < NVTL_MIN:
                lv = WARN
        if 'iterations' in ndt:
            parts.append(f'{ndt["iterations"]:.0f} iterations')
            if ndt['iterations'] >= ITER_MAX:
                lv = WARN
        if 'exe_time_ms' in ndt:
            parts.append(f'{ndt["exe_time_ms"]:.0f} ms')
            if ndt['exe_time_ms'] > EXE_MS_MAX:
                lv = WARN
        add(lv, 'pose', 'NDT ' + ', '.join(parts)
            + ('' if lv == PASS else f' -- poor match (NVTL < {NVTL_MIN:g}, iterations >= '
               f'{ITER_MAX}, or > {EXE_MS_MAX:g} ms): wrong initial pose or map? '
               'scripts/testing/localization/ndt_quality_report.py'))

    # ---- route
    route = s.get('route_state')
    if route is None:
        add(FAIL, 'route', 'no /api/routing/state (ADAPI down?)')
    elif route == ROUTE_SET:
        add(PASS, 'route', 'SET')
    elif route == ROUTE_ARRIVED:
        add(FAIL, 'route', 'ARRIVED: the goal is reached; clear it and set a new route')
    else:
        add(FAIL, 'route', f'{ROUTE_STATES.get(route, route)}: set a goal (RViz 2D Goal Pose, '
            'just tool tui R+n, /api/routing/set_route_points); a goal off the lanelets or '
            'unreachable without reversing is refused -- read the mission_planner log')

    # ---- operation mode
    om = s.get('opmode')
    if om is None:
        add(FAIL, 'mode', 'no /api/operation_mode/state (ADAPI down?)')
    else:
        mode = MODES.get(om['mode'], om['mode'])
        tr = ' (in transition)' if om.get('in_transition') else ''
        if om['mode'] == AUTONOMOUS:
            add(WARN if tr else PASS, 'mode', f'AUTONOMOUS{tr}: engaged')
        elif not om['available']:
            add(FAIL, 'mode', f'{mode}{tr}; autonomous NOT available -- blocked by the '
                'diagnostic graph (units below), usually the rungs above')
            for lvl, name, msg in s.get('blockers') or []:
                add(SKIP, '', f'  {lvl:5s} {name}' + (f' -- {msg}' if msg else ''))
        else:
            add(PASS, 'mode', f'{mode}{tr}; autonomous available: engage '
                '(RViz Auto, just tool tui A, /api/operation_mode/change_to_autonomous)')
        if not om.get('control_enabled', True) and om['mode'] == AUTONOMOUS:
            add(FAIL, 'mode', 'Autoware control disabled (the vehicle reports manual): '
                'control_mode_manager / the RC transmitter switch')

    # ---- MRM
    mrm = s.get('mrm')
    if mrm is None:
        add(FAIL, 'mrm', 'no /system/fail_safe/mrm_state (mrm_handler down?)')
    elif mrm['state'] == MRM_NORMAL:
        add(PASS, 'mrm', 'NORMAL')
    else:
        errs = validator_errors(s.get('diags') or {})
        if errs:
            # a validator at ERROR is the usual trigger once localization and route hold
            cause = ('cause: ' + '; '.join(f'{k} ({m})' if m else k for k, m in errs[:3])
                     + ' -- see the validators lines')
            if any(k.startswith('planning_validator') for k, _ in errs):
                cause += ('; planning_validator rejects the trajectory (relative_angle: a '
                          'sharp lanelet corner or a bad pose); thresholds in autosdv_vehicle_description/'
                          'config/planning/.../trajectory_checker.param.yaml')
        else:
            cause = ('cause in docs/guides/mrm_troubleshooting.md (pose timeout, no route, '
                     'no control_cmd); graph units below')
        add(FAIL, 'mrm', f'{MRM_STATES.get(mrm["state"], mrm["state"])}, behavior '
            f'{MRM_BEHAVIORS.get(mrm["behavior"], mrm["behavior"])}: the car is being stopped; '
            + cause)
        if not errs and om is not None and om['available']:
            for lvl, name, msg in s.get('blockers') or []:
                add(SKIP, '', f'  {lvl:5s} {name}' + (f' -- {msg}' if msg else ''))

    # ---- /autoware/state (informational: it follows the ones above)
    aw = s.get('autoware_state')
    if aw is not None:
        name = AUTOWARE_STATES.get(aw, aw)
        add(PASS if aw in (4, 5) else WARN, 'autoware', f'{name}'
            + ('' if aw in (4, 5) else ' (follows localization/route/mode above)'))

    # ---- trajectory
    thz = s.get('traj_hz')
    engaged = om is not None and om['mode'] == AUTONOMOUS
    route_set = route == ROUTE_SET
    if thz is None:
        add(FAIL if route_set else WARN, 'trajectory', f'{TRAJECTORY} has no publisher')
    else:
        lv = rate_level(thz, TRAJ_HZ)
        if lv == FAIL and not route_set:
            lv = WARN   # no route, no trajectory: the route rung already says so
        vmax = s.get('traj_vmax')
        detail = f'{thz:.1f} Hz (fail < {TRAJ_HZ[0]:g})'
        if vmax is not None:
            detail += f', top speed {vmax:.2f} m/s'
        if not route_set and thz < TRAJ_HZ[0]:
            detail += ' (no route yet)'
        if lv == FAIL:
            detail += ' -- route set but no plan: behavior_path_planner / velocity_smoother logs'
        if lv == PASS and engaged and vmax is not None and vmax < 0.01:
            lv = WARN
            detail += (' -- the plan says stop: an obstacle (obstacle_stop), a stop line, the goal, '
                       'or a zero speed limit below')
        add(lv, 'trajectory', detail)

    # ---- speed limits
    for key, topic in (('vlimit_default', VLIMIT_DEFAULT), ('vlimit', VLIMIT),
                       ('vlimit_current', VLIMIT_CURRENT)):
        v = s.get(key)
        if v is None:
            add(WARN if key == 'vlimit_current' else SKIP, 'speed limit', f'{topic}: nothing heard'
                + {'vlimit_default': ' (use_speed_limit:=false? no RViz limit?)',
                   'vlimit': ' (published on change only: the line below is what applies)',
                   'vlimit_current': ' (velocity_smoother down?)'}[key])
        elif v < 0.01:
            # the sources are WARN when the smoother's own value is known: it alone decides
            add(FAIL if key == 'vlimit_current' or s.get('vlimit_current') is None else WARN,
                'speed limit', f'{topic} {v:.2f} m/s: the car is capped at zero -- '
                'max_speed_kmh in the speed_limit_config, or an RViz limit')
        elif v < 0.3:
            add(WARN, 'speed limit', f'{topic} {v:.2f} m/s ({v * 3.6:.1f} km/h): too slow to '
                'overcome the ESC deadband?')
        else:
            add(PASS, 'speed limit', f'{topic} {v:.2f} m/s ({v * 3.6:.1f} km/h)')

    # ---- control command
    chz = s.get('cmd_hz')
    if chz is None:
        add(FAIL, 'control', f'{CONTROL_CMD} has no publisher: vehicle_cmd_gate down')
    else:
        lv = rate_level(chz, CMD_HZ)
        if lv == FAIL and not route_set:
            lv = WARN   # the controller waits for a trajectory, which waits for the route
        detail = f'{CONTROL_CMD} {chz:.1f} Hz (fail < {CMD_HZ[0]:g})'
        cv = s.get('cmd_v')
        if cv is not None:
            detail += f', commanded {cv:.2f} m/s'
        if lv == WARN and chz < CMD_HZ[0]:
            detail += ' (no route yet: the controller waits for a trajectory)'
        elif lv != PASS:
            detail += ' -- a missing command raises MRM: controller / vehicle_cmd_gate logs'
        elif engaged and cv is not None and abs(cv) < 0.01 and (s.get('traj_vmax') or 0) > 0.01:
            lv = WARN
            detail += (' -- plan moves, command does not: vehicle_cmd_gate filter or an '
                       'emergency (see validators)')
        add(lv, 'control', detail)

    # ---- validators on /diagnostics
    diags = s.get('diags') or {}
    for prefix in VALIDATORS:
        mine = {k: v for k, v in diags.items() if k.startswith(prefix)}
        if not mine:
            add(SKIP, 'validators', f'{prefix}: no diagnostics heard')
            continue
        bad = sorted((k, lv, m) for k, (lv, m) in mine.items() if lv != 0)
        worst = max((lv for _, lv, _ in bad), default=0)
        level = PASS if worst == 0 else FAIL if worst == 2 else WARN
        detail = f'{prefix}: {len(mine) - len(bad)}/{len(mine)} OK'
        if bad:
            detail += '; ' + '; '.join(f'{DIAG_LEVELS.get(lv, lv)} {k.split(": ", 1)[-1]}'
                                       + (f' ({m})' if m else '') for k, lv, m in bad[:4])
            if prefix == 'autonomous_emergency_braking':
                detail += ' -- AEB sees an obstacle in the path (or the self cloud)'
        add(level, 'validators', detail)
    return r


def verdict(results):
    """(exit status, the first FAIL or None)."""
    first = next((x for x in results if x[0] == FAIL), None)
    return (1 if first else 0), first


# ------------------------------------------------------------------ collection (ROS)

def _byte(v):
    return v[0] if isinstance(v, (bytes, bytearray)) else int(v)


def collect(window):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy,
                           qos_profile_sensor_data)

    rclpy.init()
    node = Node('drive_preflight')
    s = {}
    latest = {}

    def spin_for(sec):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)

    def state_qos(topic):
        """Transient-local if every publisher offers it (a latched state), else volatile:
        a transient-local subscription never matches a volatile publisher."""
        pubs = node.get_publishers_info_by_topic(topic)
        tl = bool(pubs) and all(p.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL
                                for p in pubs)
        return QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                          durability=DurabilityPolicy.TRANSIENT_LOCAL if tl
                          else DurabilityPolicy.VOLATILE)

    def keep(topic, msg_type, key=None):
        node.create_subscription(msg_type, topic,
                                 lambda m: latest.__setitem__(key or topic, m), state_qos(topic))

    counts = {}

    def count(topic, msg_type, key, qos=qos_profile_sensor_data):
        counts[key] = 0

        def cb(m):
            counts[key] += 1
            latest[key] = m
        node.create_subscription(msg_type, topic, cb, qos)

    spin_for(1.5)   # discovery
    names = sorted({(ns.rstrip('/') + '/' + n) for n, ns in node.get_node_names_and_namespaces()})
    names = [n for n in names if n != '/drive_preflight']
    s['nodes'], s['sim'] = names, is_sim(names)
    types = dict(node.get_topic_names_and_types())

    from autoware_adapi_v1_msgs.msg import (LocalizationInitializationState, MrmState,
                                            OperationModeState, RouteState)
    from autoware_control_msgs.msg import Control
    from autoware_planning_msgs.msg import Trajectory
    from diagnostic_msgs.msg import DiagnosticArray
    from rosidl_runtime_py.utilities import get_message
    from tier4_system_msgs.msg import DiagGraphStatus, DiagGraphStruct

    keep('/api/localization/initialization_state', LocalizationInitializationState, 'init')
    keep('/api/routing/state', RouteState, 'route')
    keep('/api/operation_mode/state', OperationModeState, 'opmode')
    keep('/system/fail_safe/mrm_state', MrmState, 'mrm')
    keep('/diagnostics_graph/struct', DiagGraphStruct, 'gstruct')
    node.create_subscription(DiagGraphStatus, '/diagnostics_graph/status',
                             lambda m: latest.__setitem__('gstatus', m), 10)
    if '/autoware/state' in types:
        keep('/autoware/state', get_message(types['/autoware/state'][0]), 'aw')
    # VelocityLimit moved package between Autoware releases: take the type from the graph
    for topic, key in ((VLIMIT_DEFAULT, 'vlimit_default'), (VLIMIT, 'vlimit'),
                       (VLIMIT_CURRENT, 'vlimit_current')):
        if topic in types:
            keep(topic, get_message(types[topic][0]), key)
    pose_present = [t for t in POSE_TOPICS if t in types]
    for t in pose_present:
        count(t, get_message(types[t][0]), t)
    for suffix, label in NDT.items():
        t = '/localization/pose_estimator/' + suffix
        if t in types:
            node.create_subscription(get_message(types[t][0]), t,
                                     lambda m, label=label: latest.__setitem__('ndt_' + label, m),
                                     10)
    if TRAJECTORY in types:
        count(TRAJECTORY, Trajectory, 'traj', 10)
    if CONTROL_CMD in types:
        count(CONTROL_CMD, Control, 'cmd', 10)
    diags = {}

    def on_diag(m):
        for st in m.status:
            if st.name.startswith(VALIDATORS):
                diags[st.name] = (_byte(st.level), st.message)
    node.create_subscription(DiagnosticArray, '/diagnostics', on_diag, 100)

    t0 = time.monotonic()
    spin_for(window)
    elapsed = time.monotonic() - t0
    end = time.monotonic() + 1.5   # a little longer for states not yet heard
    while any(k not in latest for k in ('init', 'route', 'opmode', 'mrm')) \
            and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)

    if 'init' in latest:
        s['init_state'] = latest['init'].state
    if 'route' in latest:
        s['route_state'] = latest['route'].state
    if 'opmode' in latest:
        m = latest['opmode']
        s['opmode'] = {'mode': m.mode, 'available': m.is_autonomous_mode_available,
                       'in_transition': m.is_in_transition,
                       'control_enabled': m.is_autoware_control_enabled}
        s['blockers'] = graph_blockers(latest.get('gstruct'), latest.get('gstatus'))
    if 'mrm' in latest:
        s['mrm'] = {'state': latest['mrm'].state, 'behavior': latest['mrm'].behavior}
    if 'aw' in latest:
        s['autoware_state'] = latest['aw'].state
    for key in ('vlimit_default', 'vlimit', 'vlimit_current'):
        if key in latest:
            s[key] = latest[key].max_velocity
    s['pose_rates'] = {t: counts[t] / elapsed for t in pose_present}
    s['pose_pubs'] = {t: node.count_publishers(t) for t in pose_present}
    s['ndt'] = {label: float(latest['ndt_' + label].data) for label in NDT.values()
                if 'ndt_' + label in latest}
    if 'traj' in counts:
        s['traj_hz'] = counts['traj'] / elapsed
        if 'traj' in latest:
            s['traj_vmax'] = max((p.longitudinal_velocity_mps for p in latest['traj'].points),
                                 default=0.0)
    if 'cmd' in counts:
        s['cmd_hz'] = counts['cmd'] / elapsed
        if 'cmd' in latest:
            s['cmd_v'] = latest['cmd'].longitudinal.velocity
    s['diags'] = diags
    node.destroy_node()
    rclpy.try_shutdown()
    return s


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--window', type=float, default=3.0, help='rate sampling window [s]')
    args = ap.parse_args()

    s = collect(args.window)
    print(f'Drive preflight, {len(s["nodes"])} nodes'
          f'{", simulator detected" if s["sim"] else ""}', flush=True)
    results = evaluate(s)
    for level, name, detail in results:
        if name:
            print(f'{level}  {name}: {detail}')
        else:
            print(f'        {detail}')
    status, first = verdict(results)
    counted = [x[0] for x in results]
    print(f'--- {counted.count(PASS)} passed, {counted.count(WARN)} warnings, '
          f'{counted.count(FAIL)} failed'
          + (f'; fix first: {first[1]} (the first FAIL)' if first else ''), flush=True)
    return status


if __name__ == '__main__':
    sys.exit(main())
