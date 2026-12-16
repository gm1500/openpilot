from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.car.slc_settings import SLCSettings


@pytest.mark.parametrize('settings,metric,limit,expected', [
  (SLCSettings(), True, 50, 50),
  (SLCSettings(offset_value=5), True, 50, 55),
  (SLCSettings(offset_value=5), False, 50, 58.047),
  (SLCSettings(offset_type=1, offset_value=10), True, 50, 55),
  (SLCSettings(offset_type=1, offset_value=-10), False, 100, 90),
  (SLCSettings(offset_value=30), True, 140, 145),
  (SLCSettings(offset_value=-30), True, 30, 8),
])
def test_offset_units_percent_and_cruise_bounds(settings, metric, limit, expected):
  assert settings.target(limit, metric) == expected


def test_preferences_reject_invalid_values():
  assert SLCSettings.read(NS(get=lambda key, **kw: None)) == SLCSettings()
  assert SLCSettings.read(NS(get=lambda key, **kw: 'bad')) == SLCSettings()
  assert SLCSettings.read(NS(get=lambda key, **kw: 100)).offset_value == 30
