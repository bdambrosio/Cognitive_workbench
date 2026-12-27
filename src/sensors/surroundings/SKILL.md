---
name: surroundings
description: Tells a character what others have just done and said where the character is
type: code
schedule: "10s"
disposition: inform
parameters: {}
---

# surroundings

Reads the record of the shared world (src/places/places.py) and gives a turn
when something new has reached this character. No model call. At most 40 turns
an hour for each character; what is held back arrives with the next one.
