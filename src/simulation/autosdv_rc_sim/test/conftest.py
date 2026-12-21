"""Put the source trees first on sys.path, so the tests run on the code in this checkout.

Temporary directories go under ./tmp, not the system /tmp (the repository's rule).
"""
from pathlib import Path
import sys

import pytest

REPO = Path(__file__).resolve().parents[4]
PKG = REPO / 'src/simulation/autosdv_rc_sim'
VEHICLE_INTERFACE = REPO / 'src/vehicle/autosdv_vehicle_launch/autosdv_vehicle_interface'
VEHICLE_BENCH = REPO / 'src/simulation/autosdv_vehicle_bench'
for path in (str(VEHICLE_INTERFACE), str(VEHICLE_BENCH), str(PKG)):
    if path in sys.path:
        sys.path.remove(path)
    sys.path.insert(0, path)


# A spread of plausible cars around the nominal one, for the physics checks that must hold on
# every car: each must reach 11.4 m/s, launch at 2.5 m/s^2 and brake at 2.5 m/s^2
# (test_drivetrain.py), and the ESC's full brake must stay under its rear grip: light and low_mu
# are as light and as slippery as the brake torque (sized to the nominal grip) allows, and
# deadband_wide as wide as the resume-from-rest check allows.
SPREAD = {
    'nominal': {},
    'heavy': {'mass': 3.6},
    'light': {'mass': 3.3},
    'low_mu': {'mu': 0.75},
    'high_mu': {'mu': 1.0},
    'low_batt': {'battery_voltage': 10.8},
    'kv_low': {'motor_kv': 2850.0},
    'deadband_wide': {'forward_start_pwm': 378, 'forward_hold_pwm': 377, 'reverse_stop_pwm': 363},
}


@pytest.hookimpl(tryfirst=True)
def pytest_configure(config):
    if config.option.basetemp is None:
        parent = REPO / 'tmp' / 'pytest'
        parent.mkdir(parents=True, exist_ok=True)
        config.option.basetemp = parent / 'autosdv_rc_sim'
