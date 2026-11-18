#!/usr/bin/env python3
"""
Check autosdv_launch's overlays (autoware/<version>/) against that Autoware's own files.

Called by diff-autoware-launch.sh for each overlay whose Autoware is installed:

    diff_autoware_overlay.py AUTOSDV_LAUNCH_DIR VERSION SHARE_DIR [--check-headers]

Sections: IDENTICAL (the version's stock file), MODIFIED (AutoSDV's change applied to it),
AUTOSDV-ONLY (no upstream counterpart), NO EFFECT (same text as the base file, so it can go)
and NO OVERLAY: base YAML files whose keys or values differ in this version and which have
none, so a build for it would load 1.5.0's. Exits 1 on NO EFFECT or NO OVERLAY, and with
--check-headers when a MODIFIED file's first line does not name the upstream file:

    # <package> <path in its share> (<version>), AutoSDV: <what changed>
"""
from pathlib import Path
import sys

import yaml

# Base files a build for another version never loads: perception there reads
# autoware_perception_config (tier4_perception_component.launch.xml's header), and nothing
# here runs the CARLA graphs.
NOT_LOADED = ('config/perception/', 'config/simulator/carla/',
              'config/system/diagnostics/autoware-carla.yaml')
# AutoSDV paths whose upstream is another package's file
G = 'config/perception/obstacle_segmentation/ground_segmentation/'
ELSEWHERE = {'config/system/adapi/default_adapi.param.yaml':
             ('autoware_default_adapi_universe', 'config/default_adapi.param.yaml'),
             G + 'cuda_scan_ground_segmentation_filter.param.yaml':
             ('autoware_ground_segmentation_cuda',
              'config/cuda_scan_ground_segmentation_filter.param.yaml')}


def upstream(share: Path, rel: str):
    """Return (package, path) of the upstream file for `rel`, or None."""
    candidates = []
    if rel in ELSEWHERE:
        candidates.append(ELSEWHERE[rel])
    parts = rel.split('/', 2)
    if parts[0] == 'config' and len(parts) == 3:
        candidates.append((f'autoware_{parts[1]}_config', f'config/{parts[2]}'))
    candidates.append(('autoware_launch', rel))
    # Autoware 2.1.0 renamed most of the components
    if rel.startswith('launch/components/tier4_'):
        candidates.append(('autoware_launch', rel.replace('/tier4_', '/component_')
                           .replace('_component.launch', '.launch')))
    for package, path in candidates:
        if (share / package / path).is_file():
            return package, path
    return None


def section(title, items):
    print(f'== {title} ({len(items)})')
    for item in items:
        print(item)
    print()


def main(argv):
    check_headers = '--check-headers' in argv
    ours, version, share = [a for a in argv if a != '--check-headers']
    ours, share = Path(ours), Path(share)
    overlay = ours / 'autoware' / version
    identical, modified, only, no_effect, bad = [], [], [], [], []
    files = sorted(str(p.relative_to(overlay)) for p in overlay.rglob('*') if p.is_file())
    for rel in files:
        text = (overlay / rel).read_text()
        if (ours / rel).is_file() and (ours / rel).read_text() == text:
            no_effect.append(rel)
        found = upstream(share, rel)
        if found is None:
            only.append(rel)
        elif (share / found[0] / found[1]).read_text() == text:
            identical.append(rel)
        else:
            modified.append(rel)
            lead = '<!-- ' if rel.endswith('.xml') else '# '
            want = f'{lead}{found[0]} {found[1]} ({version}), AutoSDV: '
            if not text.startswith(want):
                bad.append(rel)
    missing = []
    for path in sorted((ours / 'config').rglob('*.yaml')):
        rel = str(path.relative_to(ours))
        found = upstream(share, rel)
        base = Path('/opt/autoware/1.5.0/share/autoware_launch') / rel
        if rel in files or rel.startswith(NOT_LOADED) or found is None or not base.is_file():
            continue
        if yaml.safe_load(base.read_text()) != yaml.safe_load(
                (share / found[0] / found[1]).read_text()):
            missing.append(rel)
    print(f'overlay: {overlay}\nupstream: {share}')
    section('IDENTICAL', identical)
    section('MODIFIED', modified)
    section('AUTOSDV-ONLY', only)
    section('NO EFFECT', no_effect)
    section('NO OVERLAY', missing)
    if check_headers:
        section('MODIFIED WITHOUT HEADER', bad)
    return 1 if no_effect or missing or (check_headers and bad) else 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
