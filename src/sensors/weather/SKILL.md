---
name: weather
description: Tells a character what the weather is where they live, in the morning, in the evening, and when something out of the ordinary comes on
type: code
schedule: "15m"
disposition: inform
parameters:
  place: ""
  latitude: null
  longitude: null
---

# weather

Real weather from Open-Meteo (no key; only the coordinates are sent). For a
character who lives somewhere: each report is a turn, so there are few.

- **Morning**, at the first poll from 08:00 to 11:59: now, and the day ahead.
- **Evening**, at the first poll from 18:00 to 21:59: now, and the night.
- **Between**, when snow, thunder, fog, freezing rain, heavy rain or a gale
  comes on. Each at most once a day, and not if a report that day already
  mentioned it.

## Whose clock

Characters are shown this machine's clock, wherever they are said to live.
So the sensor reads the weather their place had at the same time on its own
clock: at 18:00 here, the weather there at 18:00 of the same date. For a
place east of here that is weather that has already happened, a few hours
old. For a place west of here it would be a forecast.

## State

What was reported today is kept in `data/weather/<character>.json`, so a
restart repeats nothing. If the service does not answer, nothing is reported
and the next poll tries again.
