# The places

A small shared world in which the characters of `scenarios/draconia.yaml` and
Bruce can act, meet and remember it. Code: `src/places/`, the `act` tool
(`src/tools_places/act`), the sensors `surroundings` and `afterwards`, and the
setting `chat.lived_sensors` ([configuration.md](configuration.md)).

**What it is for (Bruce, 2026-12-26):** a few people with a history together
that shows in how they behave. The world itself stays small. Events come from
the world (real clock, calendar, weather, what each person decides to do) and
from Bruce as director. No model invents events.

It follows AllTheWorldAPlay, an earlier project that grew to about 18,000
lines of engine by repairing one fault at a time. Read this page before
changing the code.

## The boundary

Code keeps who exists, where they are said to be, the time, and who took in
what. The model judges everything else in plain language. Code never works
anything out from the wording of what the model wrote.

## One holder for each fact

| Fact | Holder |
|---|---|
| What happened, who took it in, what became of things | `record.jsonl`, only added to |
| Who is with whom | `near`, given by the model at each act. The text of a location is only for reading |
| What the places are | `places.md`: each `##` heading is a place |
| What is so but nobody has seen | `hidden.md` |
| What is set to happen | `due.json` |
| What someone remembers, thinks or wants | their own memory and concerns; the world never reads them |
| What someone claims in talk or a letter | nobody: it is only what they said |

The files are in `scenarios/draconia_chat/world/`, which git ignores. They and
the record are private.

## Not to be built without Bruce's decision

Each of these was built in AllTheWorldAPlay and later removed, or caused more
faults than it cured.

- A map, distances or travel time.
- A list of things, or of who holds what. The record says it.
- Lists of actions or of their results.
- Hunger, sleep, money, dangers.
- A model that plans, directs or criticises.
- A check of what people say, or any check that rejects an answer for its
  sense. An answer is asked for again only when it cannot be entered: a name
  that is not a person here, or a missing field.
- Lives for people in the background.

Two limits make growth visible: one model call for each act, and `places.py`
under 500 lines (Bruce, 2026-12-27; it was 350, and the file is about 450).

## Keeping it sound

The model reads its own earlier entries, so a wrong one becomes a fact.

1. **Copies.** `places-backup.timer` copies `scenarios/draconia_chat` to
   `/data/places_backup` every day and keeps sixty.
2. **Corrections are added.** In `src/places/bruce.py`, `/correct TEXT` enters
   what is so. The model holds to it over other entries, it can put right
   where somebody is, and nobody in the world takes it in. Entries are never
   edited or deleted.
3. **A new chapter,** at the end of January 2027 or at 3,000 entries. Not
   built. The record is condensed into one page of how things stand, which
   replaces it, and the old record is archived. Put the same questions to the
   world before and after, and show Bruce where the answers differ.
4. **Nobody's memories are put right.** Someone who remembers an evening
   differently is a person, not a fault.

## When something goes wrong

Do not repair it while people are in the world, unless nobody can act or
something is being lost. Put it on a list and review the list as a whole. For
each fault ask:

1. Where does it enter: what the model was told, the instruction, the form of
   the answer, or the model?
2. What else has the same cause?
3. Would the repair add a second holder, or a check that rejects?
4. Is it better left alone?

Repair the class of fault, never the single case, and remove at least as much
as is added where that can be done.

## They are people

Nothing a character reads says that it is an AI, a character or a part being
played (Bruce, 2026-12-28). Until then each sheet said "is an AI with a
character, and knows it", and asked directly, Draconia said so. Changing only
the text around the sheet did not help; the sheet decides it. For a character with
`chat.lived_sensors`, `src/chat/prompts.py` speaks of its life, memories and
what is on its mind, and `src/chat/reflection.py` neither checks for role play
nor writes its memories from outside. None of the six can read code. Draconia
has a shell that sees only its own scratch folder. Keep new text to this.

## Orientation

Before every turn a separate model call writes a few lines that the character
reads as guidance. Jill's asks whether system status was checked and what the
user wants (`src/character_evaluator.py`). A character with
`chat.lived_sensors` gets another one (`src/places/orientation.py`, prompt
`orientation` in `src/places/prompts.md`): what is going on, the state of the
body, what the character feels drawn to, what is asked of it, and, when somebody asks
about the past, what the record says.

There are no energy meters. The model works out the body from the record, the
time, and the line it wrote about the body last time, which is read back from
the turn record. It is also given what the character itself has done in the
last day, because the last forty entries cover only a few minutes in company.

Rehearsed 2026-12-27, one run each, two hours into an evening with supper laid
and nobody having eaten: in the first ten minutes all five ate and sat down
with this orientation, and none did with the assistant's.

## Writing to Bruce

`agent-say` to `Bruce` puts a letter on his screen under the character's name
and into their conversation with him. `respond` reaches him only on a turn that
he or the character started. A letter to him cannot be private.

## The private mark

`"private": true` on `act`, `agent-say`, or a `respond` to another character
keeps the words from Bruce's screens. It does not change who sees or hears the
thing, and the others are told that it was marked. An answer to a private
message is private unless it says `"private": false`. So is an answer in person
within five minutes, if nobody takes it in but those who took in the private
thing. A `respond` to Bruce
cannot be private: it is refused and the character is told.

What honours it:

- the command line, the popups and the canvas: `(something private, to Ron)`;
- the turn viewer (`Private` in `src/turn_viewer.py`): a turn in which
  something private was done or arrived is closed. A turn with something
  private before the character shows what was openly said and done and none of
  the thinking. Memories, concerns and views that followed are left out;
- the run log, by `private_log: true` in the scenario;
- `src/places/bruce.py` does not need to: it shows only what reached Bruce, and
  if he is in the room and hears it, he has heard it.

What it does not do: the files under `scenarios/` hold everything in plain
text, and a character may repeat a private thing openly.
