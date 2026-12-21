"""`ros2 run autosdv_map_tools localization_report BAG`: how well the stack localized.

For a recording of a replay (`just map replay`: a mapping bag played back against the
map built from it) or of any run. BAG must hold the localization output and what the
scan-to-map measure needs, which config/record/localization_topics.txt lists: the pose
estimate, NDT's NVTL, NDT's input cloud (/localization/util/downsample/pointcloud: the
scan NDT matched, deskewed and downsampled, so a replay recording stays small),
/tf_static and the map. A raw LiDAR topic is used when the input cloud was not recorded.

Over the time NDT was publishing (first to last NVTL message) it reports:

- localized share: the share of 0.5 s bins in which NDT scored at or above the NVTL
  gate (--nvtl-gate, default the indoor preset's converged NVTL, 2.0); a bin with no
  NDT output counts as not localized;
- NVTL median and minimum;
- scan-to-map: one LiDAR scan every 0.5 s placed in the map at the estimated pose, each
  point's distance to the nearest map point; the median over the scans, and the share of
  points that lie on the map at all (scan_to_map.py).

Written to localization.yaml in the bag folder.
"""

import argparse
import math
import os
import sys
from typing import Optional, Tuple

import numpy as np
import yaml

from autosdv_map_tools import scan_to_map

REPORT = 'localization.yaml'
ODOM = '/localization/kinematic_state'
NVTL = '/localization/pose_estimator/nearest_voxel_transformation_likelihood'
NDT_INPUT = '/localization/util/downsample/pointcloud'
LIDAR_TOPICS = (NDT_INPUT, '/sensing/lidar/iv_points', '/sensing/lidar/velodyne_points')
# config/localization/indoor/ndt_scan_matcher_builtin.param.yaml's
# converged_param_nearest_voxel_transformation_likelihood (the indoor preset's file)
NVTL_GATE = 2.0
NVTL_BIN = 0.5           # s: bins; a bin is localized when NDT scored >= the gate


def read_nvtl(path: str) -> Tuple[np.ndarray, Optional[str]]:
    """(the bag's NVTL as rows of t, value; the LiDAR topic to score, or None)."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id=''),
                rosbag2_py.ConverterOptions('', ''))
    topics = {t.name: t.type for t in reader.get_all_topics_and_types()}
    # NDT's own input (deskewed, cropped, downsampled, in base_link) when recorded: the
    # scan NDT matched, and small; else the raw LiDAR
    lidar_topic = next((t for t in LIDAR_TOPICS if t in topics), None)
    rows = []
    if NVTL in topics:
        msg_type = get_message(topics[NVTL])
        reader.set_filter(rosbag2_py.StorageFilter(topics=[NVTL]))
        while reader.has_next():
            _, raw, stamp = reader.read_next()
            rows.append((stamp * 1e-9, deserialize_message(raw, msg_type).data))
    return np.array(rows, float).reshape(-1, 2), lidar_topic


def localized_share(nvtl: np.ndarray, t0: float, t1: float, gate: float = NVTL_GATE) -> float:
    """Share of NVTL_BIN bins of [t0, t1] in which NDT scored at or above the gate. A bin
    with no NDT output at all counts as not localized."""
    n = max(1, int(math.ceil((t1 - t0) / NVTL_BIN)))
    ok = np.zeros(n, bool)
    if len(nvtl):
        sel = (nvtl[:, 0] >= t0) & (nvtl[:, 0] < t0 + n * NVTL_BIN) & (nvtl[:, 1] >= gate)
        ok[((nvtl[sel, 0] - t0) // NVTL_BIN).astype(int)] = True
    return round(float(ok.mean()), 4)


def report(bag: str, map_pcd=None, gate: float = NVTL_GATE) -> dict:
    nvtl, lidar_topic = read_nvtl(bag)
    rep = {'bag': os.path.abspath(bag)}
    if not len(nvtl):
        rep['error'] = f'the bag has no {NVTL}: was the stack running and localized?'
        return rep
    t0, t1 = float(nvtl[0, 0]), float(nvtl[-1, 0])
    rep['duration_s'] = round(t1 - t0, 1)
    rep['localized_share'] = localized_share(nvtl, t0, t1, gate)
    rep['nvtl_median'] = round(float(np.median(nvtl[:, 1])), 3)
    rep['nvtl_min'] = round(float(nvtl[:, 1].min()), 3)
    rep['nvtl_gate'] = gate
    if lidar_topic:
        rep['scan_to_map'] = scan_to_map.read_alignment(bag, lidar_topic, t0, t1, ODOM, map_pcd)
    else:
        rep['scan_to_map'] = {'scans': 0, 'why': 'the bag holds no LiDAR topic'}
    return rep


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog='localization_report',
                                 description='Localization measures of a recorded run or replay.')
    ap.add_argument('bag')
    ap.add_argument('--map', help='the map PCD, when the bag was recorded without /map/pointcloud_map')
    ap.add_argument('--nvtl-gate', type=float, default=NVTL_GATE,
                    help=f'NVTL at or above which a bin counts as localized (default {NVTL_GATE:g})')
    ap.add_argument('-o', '--out', help=f'report path (default BAG/{REPORT})')
    args = ap.parse_args(argv)
    if not os.path.isdir(args.bag):
        print(f'localization_report: {args.bag} is not a bag folder', file=sys.stderr)
        return 2
    rep = report(args.bag, args.map, args.nvtl_gate)
    print(f'\nLocalization: {args.bag}')
    for k, v in rep.items():
        if k != 'bag':
            print(f'  {k:18s} {v}')
    out = args.out or os.path.join(args.bag, REPORT)
    with open(out, 'w') as f:
        yaml.safe_dump(rep, f, sort_keys=False)
    print(f'  report: {out}')
    return 0 if 'error' not in rep else 1


if __name__ == '__main__':
    sys.exit(main())
