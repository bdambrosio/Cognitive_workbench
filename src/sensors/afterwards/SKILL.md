---
name: afterwards
description: When something a character was part of is over, gives them the whole of it once, so that they can keep what matters
type: code
schedule: "1m"
disposition: inform
parameters: {}
---

# afterwards

Something is over for a character when nothing has reached them for 15 minutes
(src/places/places.py). One turn, with all they took in. List it as `true`
under `chat.lived_sensors`, and what stays with them is saved as memories.
