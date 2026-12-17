"""Tests of configuration loading/validation and DDS namespace detection."""

import pytest

from drone_navigation.mission.ap_namespace import detect_ap_prefix
from drone_navigation.mission.config import MissionConfig


def test_defaults_match_variant6():
    config = MissionConfig()
    config.validate()
    assert config.algorithm == 'B'
    assert config.safety_margin == 0.5 and config.max_speed == 0.7
    assert config.waypoint_tolerance == 0.2
    assert config.smoothing_mode == 'until_stable'
    settings = config.planning_settings()
    assert settings.smoothing.value == 'until_stable'
    assert config.follower_settings().max_speed == 0.7


def test_from_getter_casts_types():
    values = MissionConfig.defaults()
    values.update(route_dx=[1, 2, 3, 4], route_dy=[0, 0, 0, 0], max_speed=1,
                  connectivity=8.0, allow_unknown=1)
    config = MissionConfig.from_getter(values.__getitem__)
    assert config.route_dx == [1.0, 2.0, 3.0, 4.0]
    assert isinstance(config.max_speed, float)
    assert config.allow_unknown is True


@pytest.mark.parametrize('field,value', [
    ('safety_margin', 0.2), ('max_speed', 1.2), ('max_speed', 0.2),
    ('waypoint_tolerance', 0.0), ('smoothing_mode', 'twice'),
    ('check_margin', 0.9), ('takeoff_altitude', 0.3),
])
def test_invalid_values_rejected(field, value):
    with pytest.raises(ValueError):
        MissionConfig(**{field: value}).validate()


def test_route_length_mismatch():
    with pytest.raises(ValueError):
        MissionConfig(route_dx=[1, 2, 3, 4], route_dy=[1, 2, 3]).validate()


def test_detect_prefix():
    assert detect_ap_prefix(['/ap/v1/status', '/scan']) == '/ap/v1'
    assert detect_ap_prefix(['/ap/pose/filtered']) == '/ap'
    assert detect_ap_prefix(['/scan']) is None
