"""A car's LiDAR family comes from its individual_params preset."""

from pathlib import Path

import pytest

from autosdv_map_tools import sensors

PRESETS = (Path(__file__).resolve().parents[3] / 'param' / 'autoware_individual_params'
           / 'individual_params' / 'config')


@pytest.mark.parametrize('suite, sensor', [('vlp16_zed', 'vlp16'), ('robin_zed', 'robin_w'),
                                           ('robin_zed_mpu', 'robin_w')])
def test_suite_to_sensor(suite, sensor):
    assert sensors.sensor_of_suite(suite) == sensor


def test_unsupported_suite_is_refused():
    with pytest.raises(ValueError, match='cube1_usb'):
        sensors.sensor_of_suite('cube1_usb')


@pytest.mark.skipif(not PRESETS.is_dir(), reason='needs the individual_params source tree')
@pytest.mark.parametrize('vid, sensor', [('car_a', 'vlp16'), ('car_b', 'robin_w')])
def test_vehicle_preset(vid, sensor):
    path = PRESETS / vid / 'autosdv.preset.yaml'
    assert sensors.sensor_of_vehicle(vid, str(path)) == sensor


def test_missing_preset(tmp_path):
    with pytest.raises(ValueError, match='no preset'):
        sensors.sensor_of_vehicle('nope', str(tmp_path / 'autosdv.preset.yaml'))
