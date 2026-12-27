"""The weather sensor: few reports, on the characters' own clock, none repeated by a restart."""
import importlib.util
from datetime import datetime, timedelta
from pathlib import Path

import pytest
import requests

_SPEC = importlib.util.spec_from_file_location(
    'weather_sensor', Path(__file__).resolve().parents[1] / 'src/sensors/weather/sensor.py')
CTX = {'character_name': 'Potter', 'parameters': {'place': 'London', 'latitude': 51.5, 'longitude': -0.1}}
DAY = datetime(2026, 12, 27)


@pytest.fixture
def sensor(monkeypatch, tmp_path):
    module = importlib.util.module_from_spec(_SPEC)
    _SPEC.loader.exec_module(module)
    monkeypatch.setattr(module, '_STATE_DIR', tmp_path)
    return module


def weather(monkeypatch, sensor, codes=None, gusts=None):
    times = [DAY + timedelta(hours=i) for i in range(-24, 72)]
    monkeypatch.setattr(sensor, '_fetch', lambda *_: {
        'hourly': {'time': [t.strftime('%Y-%m-%dT%H:00') for t in times],
                   'temperature_2m': [5.0] * 96,
                   'weather_code': [(codes or {}).get((t.day, t.hour), 3) for t in times],
                   'wind_gusts_10m': [(gusts or {}).get((t.day, t.hour), 10) for t in times]},
        'daily': {'sunset': ['2026-12-27T15:57'], 'sunrise': ['2026-12-27T08:05']}})


def test_two_reports_on_a_dull_day_even_across_a_restart(sensor, monkeypatch):
    weather(monkeypatch, sensor)
    said = [h for h in range(24) for m in (0, 15, 30, 45)
            if sensor.run(CTX, DAY.replace(hour=h, minute=m))['status'] == 'ok']
    assert said == [8, 18]


def test_snow_is_told_when_it_comes_and_once(sensor, monkeypatch):
    weather(monkeypatch, sensor, codes={(27, 14): 73, (27, 15): 73, (27, 17): 73})
    morning = sensor.run(CTX, DAY.replace(hour=8))['content']
    assert 'Expected: snow, from about 14:00' in morning and 'Dark by 15:57' in morning
    first = sensor.run(CTX, DAY.replace(hour=14))
    assert first['status'] == 'ok' and 'come on outside: snow' in first['content']
    assert sensor.run(CTX, DAY.replace(hour=15))['status'] == 'nothing'
    assert sensor.run(CTX, DAY.replace(hour=17))['status'] == 'nothing'


def test_a_gale_counts_and_plain_rain_does_not(sensor, monkeypatch):
    weather(monkeypatch, sensor, codes={(27, 13): 61}, gusts={(27, 15): 50})
    assert sensor.run(CTX, DAY.replace(hour=13))['status'] == 'nothing'
    assert 'a gale' in sensor.run(CTX, DAY.replace(hour=15))['content']


def test_no_answer_is_tried_again(sensor, monkeypatch):
    def down(*_):
        raise requests.ConnectionError('down')
    monkeypatch.setattr(sensor, '_fetch', down)
    assert sensor.run(CTX, DAY.replace(hour=8))['status'] == 'nothing'
    weather(monkeypatch, sensor)
    assert sensor.run(CTX, DAY.replace(hour=8, minute=15))['status'] == 'ok'
