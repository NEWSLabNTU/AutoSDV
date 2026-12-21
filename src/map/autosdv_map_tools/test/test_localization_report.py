"""localization_report's bins and its NVTL reader, at the edges."""

import numpy as np
import pytest

from autosdv_map_tools import localization_report as lr


def nvtl(*rows):
    return np.array(rows, float).reshape(-1, 2)


def test_empty_nvtl_is_not_localized():
    assert lr.localized_share(nvtl(), 0.0, 10.0) == 0.0


def test_zero_length_window_is_one_bin():
    assert lr.localized_share(nvtl((5.0, 3.0)), 5.0, 5.0) == 1.0
    assert lr.localized_share(nvtl((5.0, 1.0)), 5.0, 5.0) == 0.0


def test_sample_on_a_bin_edge_counts_for_the_bin_it_opens():
    # [0, 1) is two bins; a sample at exactly 0.5 s belongs to the second
    share = lr.localized_share(nvtl((0.5, 3.0)), 0.0, 1.0)
    assert share == 0.5
    # the window's end: t1 = 1.0 makes 2 bins, so a sample at 1.0 lies outside them
    assert lr.localized_share(nvtl((1.0, 3.0)), 0.0, 1.0) == 0.0


def test_gate_is_inclusive_and_configurable():
    rows = nvtl((0.0, 2.0), (0.5, 1.9))
    assert lr.localized_share(rows, 0.0, 1.0) == 0.5            # 2.0 >= default gate
    assert lr.localized_share(rows, 0.0, 1.0, gate=1.9) == 1.0
    assert lr.localized_share(rows, 0.0, 1.0, gate=2.1) == 0.0


def _bag(tmp_path, with_nvtl):
    rosbag2_py = pytest.importorskip('rosbag2_py')
    from rclpy.serialization import serialize_message
    from tier4_debug_msgs.msg import Float32Stamped
    path = str(tmp_path / 'bag')
    w = rosbag2_py.SequentialWriter()
    w.open(rosbag2_py.StorageOptions(uri=path, storage_id='sqlite3'),
           rosbag2_py.ConverterOptions('', ''))
    w.create_topic(rosbag2_py.TopicMetadata(name='/sensing/lidar/iv_points',
                                            type='sensor_msgs/msg/PointCloud2',
                                            serialization_format='cdr'))
    if with_nvtl:
        w.create_topic(rosbag2_py.TopicMetadata(name=lr.NVTL,
                                                type='tier4_debug_msgs/msg/Float32Stamped',
                                                serialization_format='cdr'))
        for i, v in enumerate((2.5, 1.0)):
            w.write(lr.NVTL, serialize_message(Float32Stamped(data=v)), int((10 + i) * 1e9))
    del w
    return path


def test_read_nvtl_rows_and_lidar(tmp_path):
    pytest.importorskip('tier4_debug_msgs')
    rows, lidar = lr.read_nvtl(_bag(tmp_path, True))
    assert lidar == '/sensing/lidar/iv_points'
    assert rows.shape == (2, 2)
    assert rows[:, 0].tolist() == [10.0, 11.0] and rows[:, 1].tolist() == pytest.approx([2.5, 1.0])


def test_read_nvtl_without_the_topic_and_the_report_error(tmp_path):
    pytest.importorskip('tier4_debug_msgs')
    bag = _bag(tmp_path, False)
    rows, _ = lr.read_nvtl(bag)
    assert rows.shape == (0, 2)
    assert 'error' in lr.report(bag)
