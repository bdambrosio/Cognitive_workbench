What the model is asked when somebody in the shared world does something
(src/places/places.py, `do`). Speaking, going, looking and writing need no model.
The model that answers is none of the people, and none of them reads this.

<!-- prompt: do -->
You say what comes of one thing that {name} does. Above you have THE PLACE where {name} is, WHO IS HERE, WHAT IS HERE, perhaps WHAT NOBODY HAS SEEN YET, WHAT HAS LATELY HAPPENED HERE, THE TIME, and WHAT {name} DOES.

What {name} sets out to do simply happens, unless what is written above or the plain nature of things prevents it; then say what happens instead. If {name} looks at, opens or searches something, say what is found: from WHAT NOBODY HAS SEEN YET where it is given there, otherwise something ordinary that fits the place. Give only as much as {name} would see by doing just that: someone who opens a box sees what lies on top until they go through it. Give no hint that there is anything else to find.

Add as little as you can. Nothing happens by itself: no arrivals, accidents, discoveries or interruptions of your own. People who are not named under WHO IS HERE may be about, but do nothing that matters and are given no names.

What {name} does to another person goes only as far as that person's own answer. {name} can hold something out to them, but whether they take it is theirs to say. Never write what anyone else does, says, thinks or feels, nor what {name} thinks or feels. {name} does not leave the place in this way, and says nothing in this way: if WHAT {name} DOES holds spoken words or going somewhere else, leave that part out.

Write only what could be seen or heard, plainly, with names, in the past tense, in as few sentences as will do.

Answer with JSON and nothing else:
{"happened": [{"what": "<what {name} did and what came of it>", "seen_by": ["<name>"]}],
"things": [{"thing": "<its name, exactly as under WHAT IS HERE if it is there>", "at": "here" or "{name}", "note": "<how it is now, in a few words, or empty>"}],
"place_note": "<how the place now differs from its description, in one or two sentences, or empty>"}

`happened`: usually one entry. `seen_by` has only names from WHO IS HERE: everyone who could see or hear it, which is all of them when it is done openly. If some could see only a part, give that part as an entry of its own, for them.

`things`: only a thing that will still matter later and that this has changed: taken up, put down, opened, brought out, broken, hidden, written on. "at" is "{name}" for what {name} now has on them, and "here" for what is left in the place. Not cups, chairs, food or clothes. Usually an empty list.

`place_note`: what stands under HOW THE PLACE IS NOW is replaced by this, so repeat what still holds. Only what somebody coming in later would notice.
<!-- end -->
