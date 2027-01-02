"""Exercise ZED recovery offline. No camera, systemd or privileges required."""

import subprocess
import sys

import pytest

import zed_recovery as zed


def camera(sn, state='Camera Available', link='GMSL2'):
    return f'''## Cam  0  ##
     Model :  "ZED-X Mini"
     S/N :  {sn}
     State :  "{state}"
     Type :  "{link}"
     ********************
'''


@pytest.fixture
def host(monkeypatch):
    """Replace all process launches and waits, including failure paths."""
    class Host:
        frames = [camera(101)]
        processes = ''
        load = 'loaded'
        inactive = set()
        restarts = []
        fail = None
        clock = 0
        probes = 0

    h = Host()

    def run(command, **kwargs):
        assert kwargs['timeout'] > 0
        if command[0] == sys.executable:
            assert command[1:] == ['--all']
            h.probes += 1
            text = h.frames.pop(0) if len(h.frames) > 1 else h.frames[0]
            if text is None:
                raise subprocess.TimeoutExpired(command, 8)
        elif command[0] == 'ps':
            text = h.processes
        elif command[:2] == ['systemctl', 'show']:
            text = h.load
        elif command[:2] == ['systemctl', 'is-active']:
            text = 'inactive' if command[-1] in h.inactive else 'active'
            if text == 'inactive':
                return subprocess.CompletedProcess(command, 3, text)
        else:
            assert command[:3] == ['sudo', 'systemctl', 'restart']
            h.restarts.append(command[-1])
            if h.fail == command[-1]:
                raise subprocess.CalledProcessError(1, command)
            h.inactive.discard(command[-1])
            text = ''
        return subprocess.CompletedProcess(command, 0, text)

    monkeypatch.setattr(zed.shutil, 'which', lambda name: sys.executable)
    monkeypatch.setattr(zed.subprocess, 'run', run)
    monkeypatch.setattr(zed.time, 'sleep', lambda s: setattr(h, 'clock', h.clock + s))
    monkeypatch.setattr(zed.time, 'monotonic', lambda: h.clock)
    return h


def cli(*args):
    return zed.main(args)


def test_check_only_never_restarts(host):
    assert cli('--check-only', '--serial', '101') == 0
    assert cli('--check-only', '--serial', '202') == 1
    host.inactive.add(zed.ZED)
    assert cli('--check-only') == 1
    assert host.restarts == []


@pytest.mark.parametrize('frame', ['', 'unrecognized', camera(101, link='USB'),
                                   camera(101, 'Camera Not Available'), camera(0), None])
def test_missing_or_unavailable_device(host, frame):
    host.frames = [frame]
    assert cli('--check-only') == 1
    assert host.restarts == []


def test_wait_for_all_serials_after_restart(host):
    both = camera(101) + camera(202)
    host.frames = [both, None, camera(101), both]
    assert cli() == 0
    assert host.restarts == [zed.ZED]
    assert host.probes == 4


def test_unresponsive_before_restart(host):
    host.frames = [None, camera(101, 'AVAILABLE')]
    host.inactive.add(zed.ZED)
    assert cli('--serial', '101') == 0
    assert host.restarts == [zed.ZED]


def test_missing_serial_times_out_without_restarting_again(host):
    assert cli('--serial', '202') == 1
    assert host.clock == 30
    assert host.restarts == [zed.ZED]


def test_other_camera_cannot_mask_missing_device(host, capsys):
    host.frames = [camera(101), camera(202) + camera(101, link='USB')]
    assert cli() == 1
    assert 'Missing GMSL2 serials: 101' in capsys.readouterr().err


def test_missing_sdk_never_restarts(host, monkeypatch, tmp_path):
    monkeypatch.setattr(zed.shutil, 'which', lambda name: None)
    monkeypatch.setattr(zed, 'EXPLORER', str(tmp_path / 'missing'))
    assert cli() == 1
    assert host.restarts == []


def test_inactive_argus(host):
    host.inactive.add(zed.ARGUS)
    assert cli() == 1
    assert host.restarts == [zed.ZED]


def test_argus_is_opt_in(host):
    assert cli('--with-argus') == 0
    assert host.restarts == [zed.ARGUS, zed.ZED]


def test_restart_error_stops_sequence(host):
    host.fail = zed.ARGUS
    assert cli('--with-argus') == 1
    assert host.restarts == [zed.ARGUS]


def test_missing_driver_leaves_argus_alone(host):
    host.load = 'not-found'
    assert cli('--with-argus') == 1
    assert host.restarts == []


@pytest.mark.parametrize('client', ['component_container --ros-args -r __node:=zed_container',
                                    '/usr/local/zed/tools/ZED_Explorer', 'ros2 launch zed_wrapper zed_camera.launch.py'])
def test_active_client(host, client):
    host.processes = '1234 ' + client
    assert cli() == 1
    assert host.restarts == []


def test_busy_camera(host):
    host.frames = [camera(101, 'Camera in use')]
    assert cli() == 1
    assert host.restarts == []


@pytest.mark.parametrize('args', [('--serial', 'abc'), ('--check-only', '--with-argus')])
def test_invalid_options(host, args):
    with pytest.raises(SystemExit) as error:
        cli(*args)
    assert error.value.code == 2
    assert host.restarts == []
