"""Localization pipeline diagnostics without ROS, hardware or a running stack."""

from pathlib import Path
import struct
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import localization_check as lc  # noqa: E402


@pytest.mark.parametrize('order,frame', [('<', 'map'), ('>', 'base_link'), ('<', 'robin_w')])
def test_cloud_header(order, frame):
    name = frame.encode() + b'\0'
    encoding = b'\0\1\0\0' if order == '<' else bytes(4)
    data = encoding + struct.pack(order + 'iII', 12, 500000000, len(name)) + name
    data += bytes(-len(data) % 4) + struct.pack(order + 'II', 7, 8)
    assert lc.cloud_header(data) == (12.5, frame, 56)


@pytest.mark.parametrize('buf', [b'', bytes(16), b'\0\7' + bytes(20)])
def test_bad_cloud(buf):
    with pytest.raises((ValueError, struct.error)):
        lc.cloud_header(buf)


def test_raw_selection():
    assert lc.raw_topic('auto', lc.INPUT, [lc.RAW[0]]) == lc.RAW[0]
    assert lc.raw_topic('auto', lc.INPUT, lc.RAW) is None
    assert lc.raw_topic('auto', '/bag', [lc.RAW[0]]) is None
    assert lc.raw_topic(None, lc.INPUT, [lc.RAW[0]]) is None
    assert lc.raw_topic('/required', lc.INPUT, []) == '/required'


def sample():
    streams = {label: lc.Stream('/' + label) for label in lc.STAGES}
    for stream in streams.values():
        for i in range(100):
            stream.sample(10 + i / 50, 9.95 + i / 50, 'base_link')
    state = {'map': (lc.PASS, 'Map', '1 point'), 'init': 'INITIALIZED',
             'missing_tf': set(), 'map_tf': True}
    return streams, dict.fromkeys(streams, 1), 10, 12, 1., state


def test_healthy():
    assert all(level == lc.PASS for level, *_ in lc.evaluate(*sample()))


@pytest.mark.parametrize('pubs,reason', [(0, 'no publisher'), (1, 'publisher present, no samples')])
def test_filter_before_ndt(pubs, reason):
    args = sample()
    args[0]['Filtered cloud'].times.clear()
    args[0]['NDT'].times.clear()
    args[1]['Filtered cloud'] = pubs
    faults = [r for r in lc.evaluate(*args) if r[0] == lc.FAIL]
    assert [r[1] for r in faults] == ['Filtered cloud', 'NDT']
    assert reason in faults[0][2]


def test_initialization_blocks_downstream_checks():
    args = sample()
    args[-1].update(init='UNINITIALIZED', map_tf=False)
    args[0]['NDT'].times.clear()
    args[0]['EKF'].times.clear()
    rows = {name: level for level, name, *_ in lc.evaluate(*args)}
    assert rows['Initialization'] == lc.FAIL
    assert rows['NDT'] == rows['EKF'] == lc.SKIP
    assert 'Vehicle TF' not in rows


def test_missing_static_inputs():
    args = sample()
    args[-1].update(map=(lc.FAIL, 'Map', 'missing'), missing_tf={'IMU'}, map_tf=False)
    assert [r[1] for r in lc.evaluate(*args) if r[0] == lc.FAIL] == [
        'Sensor TF', 'Map', 'Vehicle TF']


@pytest.mark.parametrize('bad', ['empty', 'future', 'frozen', 'silence', 'late_start'])
def test_detect_bad_stream(bad):
    stream = lc.Stream('/cloud')
    for i in range(100):
        if (bad == 'silence' and i > 30) or (bad == 'late_start' and i < 70):
            continue
        now = 10 + i / 50
        stamp = {'future': now + 2, 'frozen': 10}.get(bad, now)
        stream.sample(now, stamp, 'base_link', 0 if bad == 'empty' else 10)
    assert stream.check(10, 12, 1, (1, 5), 1)[0] == lc.FAIL


def test_host_counters(monkeypatch):
    monkeypatch.setattr(lc, 'oc_counters', lambda: {})
    monkeypatch.setattr(lc, 'read', lambda _: None)
    assert lc.counters() == {}
    monkeypatch.setattr(lc, 'read', lambda _: 'Udp: InErrors RcvbufErrors\nUdp: 5 3')
    assert lc.counters() == {'UDP RcvbufErrors': 3}


def test_exit_status_and_first_failure(monkeypatch, capsys):
    streams, pubs, start, end, _, state = sample()

    def collect(args):
        assert args.raw_topic == 'auto'
        return streams, pubs, start, end, state, {}, {}

    monkeypatch.setattr(lc, 'collect', collect)
    assert lc.main([]) == 0
    streams['IMU'].times.clear()
    streams['Twist'].times.clear()
    assert lc.main([]) == 1
    assert 'First failed check: IMU' in capsys.readouterr().out
    end = start
    assert lc.main(['--use-sim-time']) == 1
    assert 'Clock' in capsys.readouterr().out


def test_replay_clock_reset(monkeypatch, capsys):
    streams, pubs, start, end, _, state = sample()
    state['clock_reset'] = True
    monkeypatch.setattr(lc, 'collect', lambda args: (streams, pubs, start, end, state, {}, {}))
    assert lc.main(['--use-sim-time']) == 1
    assert 'Clock' in capsys.readouterr().out


def test_optional_raw_and_host_warnings(monkeypatch, capsys):
    streams, pubs, start, end, _, state = sample()
    del streams['Raw LiDAR']

    def collect(args):
        assert args.raw_topic is None
        return streams, pubs, start, end, state, {'drops': 5}, {'drops': 8}

    monkeypatch.setattr(lc, 'collect', collect)
    assert lc.main(['--no-raw']) == 0
    out = capsys.readouterr().out
    assert 'SKIP  Raw LiDAR' in out
    assert 'WARN  Host counter drops increased by 3' in out


@pytest.mark.parametrize('flags', [['--window', 'nan'], ['--timeout', '0'],
                                   ['--no-raw', '--raw-topic', '/x']])
def test_invalid_options(flags):
    with pytest.raises(SystemExit) as exc:
        lc.main(flags)
    assert exc.value.code == 2
