---
name: surroundings
description: Wakes a character when something in the shared world has reached it
type: code
schedule: "10s"
disposition: inform
parameters: {}
---

# surroundings

Looks whether something in the shared world (src/places/places.py) has reached
this character and has not been taken in. If so it starts a turn. It does not
say what: the turn takes that from the world when it begins. No model call.
