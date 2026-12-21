#!/usr/bin/env python3
"""Shared preflight checks for waypoint_preflight.py: the PASS/WARN/FAIL printer, a
node that counts topic messages, spinning, the node list, and the diagnostic-graph
check (what blocks /autoware/modes/autonomous). No command of its own.
"""

import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data  # noqa: F401  (re-exported: pf.qos_profile_sensor_data)

PASS, WARN, FAIL = 'PASS', 'WARN', 'FAIL'
lines = []


def out(level, name, detail):
    lines.append(level)
    print(f'{level}  {name}: {detail}', flush=True)


class Preflight(Node):
    def __init__(self):
        super().__init__('waypoint_preflight')
        self.counts = {}
        self.first = {}
        self.mrm = None
        self.opmode = None
        self.graph_struct = None
        self.graph_status = None

    def count(self, topic, msg_type):
        self.counts[topic] = 0

        def cb(raw, topic=topic):
            self.counts[topic] += 1
            if topic not in self.first:
                self.first[topic] = raw
        self.create_subscription(msg_type, topic, cb, qos_profile_sensor_data, raw=True)


def spin_for(node, seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)


def node_names(node):
    return sorted({(ns.rstrip('/') + '/' + n) for n, ns in node.get_node_names_and_namespaces()})


LEVELS = {0: 'OK', 1: 'WARN', 2: 'ERROR', 3: 'STALE'}


def _byte(v):
    """A msg `byte` field arrives as bytes of length 1 in rclpy."""
    return v[0] if isinstance(v, (bytes, bytearray)) else int(v)


def check_graph(node):
    st, ss = node.graph_struct, node.graph_status
    if st is None or ss is None:
        out(FAIL, 'graph', 'no /diagnostics_graph/struct or status (aggregator not running?)')
        return
    if st.id != ss.id or len(ss.nodes) != len(st.nodes) or len(ss.diags) != len(st.diags):
        out(WARN, 'graph', 'struct and status disagree (graph restarted?); rerun')
        return
    n = len(st.nodes)
    names = [x.path for x in st.nodes] + [x.name for x in st.diags]
    level = [_byte(x.level) for x in ss.nodes] + [_byte(x.level) for x in ss.diags]
    msgs = [''] * n + [x.message for x in ss.diags]
    children = {}
    for link in st.links:
        children.setdefault(link.parent, []).append(link.child)
    for i, d in enumerate(st.diags):
        if n + i not in children.get(d.parent, []):
            children.setdefault(d.parent, []).append(n + i)
    root = next((i for i, x in enumerate(st.nodes) if x.path == '/autoware/modes/autonomous'), None)
    if root is None:
        out(FAIL, 'graph', 'no /autoware/modes/autonomous unit in the graph')
        return
    if level[root] == 0:
        out(PASS, 'graph', '/autoware/modes/autonomous OK: nothing blocks autonomous')
        return
    # the deepest non-OK units under autonomous: those whose children are all OK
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
            blockers.append(u)
    out(FAIL, 'graph', f'/autoware/modes/autonomous is {LEVELS.get(level[root], level[root])}; '
        f'blocked by {len(blockers)} unit(s):')
    for u in sorted(blockers, key=lambda i: names[i]):
        extra = f' -- {msgs[u]}' if msgs[u] else ''
        print(f'        {LEVELS.get(level[u], level[u]):5s} {names[u]}{extra}', flush=True)

