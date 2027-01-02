"""Inspect and recover ZED X cameras on a physical vehicle without opening a stream."""

import argparse
from pathlib import Path
import re
import shutil
import subprocess
import sys
import time

ZED = 'zed_x_daemon.service'
ARGUS = 'nvargus-daemon.service'
EXPLORER = '/usr/local/zed/tools/ZED_Explorer'


def devices(output):
    """Parse ZED_Explorer --all, ignoring unrelated USB cameras and SDK messages."""
    for block in re.split(r'##\s*Cam\s*\d+\s*##', output, flags=re.I)[1:]:
        fields = {}
        for line in block.splitlines():
            key, _, value = line.partition(':')
            fields[key.strip().lower()] = value.strip().strip('"')
        if fields.get('type', '').upper() == 'GMSL2':
            yield (fields.get('model', '?'), fields.get('s/n', '?'),
                   fields.get('state', 'unknown').lower())


def inventory(explorer, timeout=8):
    # The daemon may be unresponsive before recovery or still starting afterwards.
    try:
        result = subprocess.run([explorer, '--all'], stdout=subprocess.PIPE,
                                stderr=subprocess.STDOUT, text=True, timeout=timeout)
    except subprocess.TimeoutExpired:
        print('ZED_Explorer timed out.', file=sys.stderr)
        return []
    if result.returncode:
        print(f'ZED_Explorer failed ({result.returncode}). {result.stdout[-300:]}', file=sys.stderr)
        return []
    rows = list(devices(result.stdout))
    for model, serial, state in rows:
        print(f'{model}  S/N {serial}  {state}')
    if not rows:
        print('No GMSL2 devices recognized in ZED_Explorer --all.')
    return rows


def available(rows, expected):
    """Require all listed cameras and any expected serials to be available."""
    ready = {sn for _, sn, state in rows
             if valid_serial(sn) and state in ('available', 'camera available')}
    return bool(rows) and len(ready) == len(rows) and expected <= ready


def valid_serial(value):
    return re.fullmatch('[1-9][0-9]*', value)


def camera_clients():
    """Best-effort guard for common ROS containers and other ZED clients."""
    lines = subprocess.check_output(['ps', '-ww', '-eo', 'pid=,args='], text=True, timeout=5)
    for line in lines.splitlines():
        words = line.split()
        if len(words) < 2:
            continue
        exe = Path(words[1]).name
        if (exe in {'ZED_Explorer', 'ZED_Depth_Viewer', 'ZED_Diagnostic', 'zed_wrapper',
                    'zed_camera', 'zed_container'} or
                any(re.search(r'__(?:node|name):=zed(?:xm)?_container$', w) for w in words) or
                any(w.endswith('zed_camera.launch.py') for w in words)):
            print(f'Camera client detected (PID {words[0]}, {exe}).', file=sys.stderr)
            return True
    return False


def active(unit):
    result = subprocess.run(['systemctl', 'is-active', unit], text=True,
                            stdout=subprocess.PIPE, timeout=5)
    print(f'{unit}  {result.stdout.strip() or "unknown"}')
    return result.returncode == 0 and result.stdout.strip() == 'active'


def recover(args):
    explorer = shutil.which('ZED_Explorer') or EXPLORER
    if not Path(explorer).is_file():
        raise RuntimeError('ZED_Explorer is missing. Check the ZED SDK installation.')
    if not args.check_only:
        # Avoid touching the shared Argus service on a host without the ZED X driver.
        load = subprocess.check_output(
            ['systemctl', 'show', '--property=LoadState', '--value', ZED], text=True, timeout=5)
        if load.strip() != 'loaded':
            raise RuntimeError(f'{ZED} is {load.strip()}. Check the ZED Link driver.')
        if camera_clients():
            raise RuntimeError('Stop the camera stack before restarting.')
    argus, zed = active(ARGUS), active(ZED)
    rows = inventory(explorer)
    expected = {args.serial} if args.serial else set()
    if args.check_only:
        return argus and zed and available(rows, expected)

    if any('in use' in state or 'busy' in state for _, _, state in rows):
        raise RuntimeError('Close camera clients and stop the stack before restarting.')
    # A different camera on the same vehicle must not mask a missing one.
    expected.update(sn for _, sn, _ in rows if valid_serial(sn))
    for unit in ([ARGUS, ZED] if args.with_argus else [ZED]):
        print(f'Restarting {unit}', flush=True)
        subprocess.run(['sudo', 'systemctl', 'restart', unit], check=True, timeout=60)

    deadline = time.monotonic() + 30
    snapshot = []
    while (remaining := deadline - time.monotonic()) > 0:
        snapshot = inventory(explorer, min(8, remaining))
        if available(snapshot, expected) and active(ARGUS) and active(ZED):
            return True
        time.sleep(min(2, max(0, deadline - time.monotonic())))
    missing = expected.difference(sn for _, sn, _ in snapshot)
    if missing:
        print('Missing GMSL2 serials: ' + ', '.join(sorted(missing)), file=sys.stderr)
    return False


def main(argv=None):
    parser = argparse.ArgumentParser(
        prog='restart-zed-daemons.sh',
        description='Restart the ZED X service on a physical vehicle and check GMSL2 devices. '
                    'Park the vehicle and stop all camera clients first.')
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--check-only', action='store_true', help='inspect without sudo or restarts')
    mode.add_argument('--with-argus', action='store_true', help='restart NVIDIA Argus first')
    parser.add_argument('--serial', help='require this serial after enumeration (restart affects all)')
    args = parser.parse_args(argv)
    if args.serial is not None and not valid_serial(args.serial):
        parser.error('--serial needs a positive decimal serial number')
    try:
        if recover(args):
            print('Services active and cameras enumerated. Streaming has not been tested.')
            return 0
        print('Could not verify services and GMSL2 availability'
              + (f' including S/N {args.serial}' if args.serial else '') + '.', file=sys.stderr)
    except (OSError, RuntimeError, subprocess.SubprocessError) as error:
        print(error, file=sys.stderr)
    print('Check journalctl -u zed_x_daemon -u nvargus-daemon -n 50. '
          'Power down before handling GMSL2 cables.', file=sys.stderr)
    return 1


if __name__ == '__main__':
    sys.exit(main())
