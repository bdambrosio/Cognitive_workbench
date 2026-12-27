"""weather: what it is like outside, where a character lives. See SKILL.md."""
import json
import logging
import re
from datetime import datetime, timedelta
from pathlib import Path

import requests

logger = logging.getLogger(__name__)

_URL = 'https://api.open-meteo.com/v1/forecast'
_STATE_DIR = Path(__file__).resolve().parents[3] / 'data' / 'weather'
_NOTHING = {'status': 'nothing', 'content': '', 'metadata': {}}
_MORNING = range(8, 12)
_EVENING = range(18, 22)
_GALE_MPH = 45

# WMO weather codes, as Open-Meteo gives them.
_SKY = {0: 'clear', 1: 'mostly clear', 2: 'partly cloudy', 3: 'overcast',
        45: 'foggy', 48: 'freezing fog',
        51: 'light drizzle', 53: 'drizzle', 55: 'heavy drizzle',
        56: 'freezing drizzle', 57: 'freezing drizzle',
        61: 'light rain', 63: 'rain', 65: 'heavy rain',
        66: 'freezing rain', 67: 'freezing rain',
        71: 'light snow', 73: 'snow', 75: 'heavy snow', 77: 'snow grains',
        80: 'showers', 81: 'heavy showers', 82: 'violent showers',
        85: 'snow showers', 86: 'heavy snow showers',
        95: 'a thunderstorm', 96: 'a thunderstorm with hail', 99: 'a thunderstorm with hail'}
_UNUSUAL = {45: 'fog', 48: 'fog', 56: 'freezing rain', 57: 'freezing rain',
            65: 'heavy rain', 66: 'freezing rain', 67: 'freezing rain', 82: 'heavy rain',
            71: 'snow', 73: 'snow', 75: 'snow', 77: 'snow', 85: 'snow', 86: 'snow',
            95: 'thunder', 96: 'thunder', 99: 'thunder'}

_CLOSING = ("Nobody has said anything: this is only what it is like outside. "
            "Most weather needs no remark. Unless it matters to you or to "
            "something you mean to do, stay silent.")


def _fetch(latitude, longitude) -> dict:
    reply = requests.get(_URL, timeout=20, params={
        'latitude': latitude, 'longitude': longitude, 'timezone': 'auto',
        'past_days': 1, 'forecast_days': 3, 'wind_speed_unit': 'mph',
        'hourly': 'temperature_2m,weather_code,wind_gusts_10m',
        'daily': 'sunrise,sunset'})
    reply.raise_for_status()
    return reply.json()


def _hours(data: dict, start: datetime, count: int) -> list:
    """`count` hours from `start`, each as (time, degrees C, code, gust mph)."""
    h = data['hourly']
    rows = {t: (datetime.fromisoformat(t), c, k, g) for t, c, k, g in zip(
        h['time'], h['temperature_2m'], h['weather_code'], h['wind_gusts_10m'])}
    wanted = [(start + timedelta(hours=i)).strftime('%Y-%m-%dT%H:00') for i in range(count)]
    return [rows[w] for w in wanted if w in rows and None not in rows[w]]


def _unusual(rows: list) -> dict:
    """What is out of the ordinary in these hours, each with the hour it starts."""
    found = {}
    for when, _, code, gust in rows:
        for kind in (_UNUSUAL.get(code), 'a gale' if gust >= _GALE_MPH else None):
            if kind:
                found.setdefault(kind, when)
    return found


def _report(place: str, data: dict, now: datetime, slot: str, new: list) -> tuple:
    """The text of a report, and the unusual things it mentions."""
    here = _hours(data, now, 1)[0]
    lines = [f"The weather in {place}, {now:%A %H:%M}: {_SKY.get(here[2], 'unsettled')}, "
             f"{round(here[1])} degrees, gusts of {round(here[3])} miles an hour."]
    mentioned = set(_unusual([here]))
    if new:
        lines.insert(0, f"It has come on outside: {', '.join(new)}.")
    if slot in ('morning', 'evening'):
        ahead = _hours(data, now + timedelta(hours=1), 12)
        temps = [r[1] for r in ahead]
        if temps:
            name = 'Today' if slot == 'morning' else 'Tonight'
            lines.append(f"{name}: between {round(min(temps))} and {round(max(temps))} degrees.")
        for kind, when in _unusual(ahead).items():
            lines.append(f"Expected: {kind}, from about {when:%H:%M}.")
        sun = dict(zip((t[:10] for t in data['daily']['sunset']), data['daily']['sunset']))
        if slot == 'morning' and f'{now:%Y-%m-%d}' in sun:
            lines.append(f"Dark by {datetime.fromisoformat(sun[f'{now:%Y-%m-%d}']):%H:%M}.")
    return '\n'.join(lines + ['', _CLOSING]), mentioned


def run(context, now=None):
    p = context['parameters']
    if not p.get('place') or p.get('latitude') is None or p.get('longitude') is None:
        return {'status': 'error', 'content': '',
                'metadata': {'error': 'weather needs place, latitude and longitude'}}
    now = now or datetime.now()
    name = re.sub(r'\W', '_', context.get('character_name') or 'nobody')
    file = _STATE_DIR / f'{name}.json'
    today = f'{now:%Y-%m-%d}'
    told = json.loads(file.read_text()) if file.exists() else {}
    if told.get('day') != today:
        told = {'day': today, 'slots': [], 'unusual': []}

    slot = 'morning' if now.hour in _MORNING else 'evening' if now.hour in _EVENING else ''
    if slot in told['slots']:
        slot = ''
    try:
        data = _fetch(p['latitude'], p['longitude'])
        here = _hours(data, now, 1)
    except (requests.RequestException, KeyError, ValueError) as e:
        logger.warning(f'weather[{name}]: no weather this time: {e}')
        return _NOTHING
    if not here:
        logger.warning(f'weather[{name}]: no weather given for {now:%Y-%m-%d %H}:00')
        return _NOTHING
    new = [k for k in _unusual(here) if k not in told['unusual']]
    if not slot and not new:
        return _NOTHING

    text, mentioned = _report(p['place'], data, now, slot, new)
    told['slots'] += [slot] if slot else []
    told['unusual'] = sorted(set(told['unusual']) | mentioned)
    _STATE_DIR.mkdir(parents=True, exist_ok=True)
    file.write_text(json.dumps(told))
    return {'status': 'ok', 'content': text, 'metadata': {'slot': slot, 'new': new}}
