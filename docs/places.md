# The places

A small shared world, and the people of `scenarios/draconia.yaml` who live in
it. The agents are those people. They are not playing them (Bruce,
2026-12-29), and the whole of the chat agent's machinery works for their lives.

**What it is for (Bruce, 2026-12-26):** a few people with a history together
that shows in how they behave. The world itself stays small. Events come from
the real clock, from what each person decides to do, and from Bruce. No model
invents events.

## Four rules

1. A person remembers with their own memory. What they forget is forgotten.
   Neither the world nor the programmer repairs it.
2. The world gives a person only what their senses reach now, or what they
   look at. It never gives history.
3. Whatever a person hears, reads or sees happen becomes a full turn: recall,
   orientation, their view of the other person, memories, concerns.
4. Nothing a person reads says or implies that they are an AI or a part being
   played.

If a change would break one of these, do not make it. Take it to Bruce.

## State of the work

Only letters exist. Rooms, and the tools to speak, go somewhere, look and do
something in them, come next. The people have not been told of them.

## How a letter becomes a turn

1. The writer uses `write`, or answers a letter with `respond`. The letter is
   added to `log.jsonl` and to the writer's own conversation with the reader.
2. The reader's `surroundings` sensor looks every ten seconds whether something
   waits. If so it queues one wake-up, which says nothing about the letter.
3. When the wake-up is handled, the reader takes the one oldest letter waiting.
   It becomes an ordinary turn whose source is the writer. Later wake-ups that
   find nothing end there.
4. After the turn, one model call writes what the reader now makes of each
   person who took part and what is settled between them. A second writes
   memories, and anything new on their mind.

Letters wait in the log while the world is stopped. Each person has at most 120
such turns an hour; nothing else stops two people from answering each other for
ever, and what is over the limit waits.

A turn that a person starts, because something on their mind came round,
reaches nobody unless they use `write`. It leaves memories only if they did.

## Where things are

| Fact | Holder |
|---|---|
| Who there is, where they are, who else can be written to | `world/people.json` |
| What happened and whom it reached | `world/log.jsonl`, only added to. For delivery, Bruce and the viewer; no prompt is built from it |
| How far each person has taken things in | `world/seen/<name>.json` |
| What someone remembers, thinks or wants | `<name>/` and `resources/<name>/`; the world never reads them |

These are folders of one world, `scenarios/<world>/`, which git ignores.

| Code | What it does |
|---|---|
| `src/chat/person.py` | A person: `ChatLoop` with its own texts and one way in |
| `src/chat/person_prompts.md` | Every text a person reads, or a model reads on their behalf, except the sheet |
| `scenarios/draconia.yaml` | The sheets |
| `src/places/places.py` | The world |
| `src/places/worlds.py` | New worlds, snapshots, and `watch`: everything that happens, as it happens |
| `src/places/bruce.py` | Bruce's place in the world |
| `src/turn_viewer.py` | Shows Bruce what each did and why |

`person.py` replaces the texts of the base class that speak of a user, an
assistant or an agent. When a prompt is added to the base class, check whether
a person would read it.

## Running a world

```
python src/places/worlds.py new NAME
cd src && python launcher.py draconia.yaml --world-name NAME --autonomy
python src/places/bruce.py NAME
python src/turn_viewer.py scenarios/NAME
```

`new` copies `scenarios/hogsworth_start`, which holds `people.json` and the
invitations. In `bruce.py`, `/post FILE` sends one. `worlds.py snapshot NAME
LABEL` keeps a stopped world in `/data/places_snapshots`, and `worlds.py restore
NAME-LABEL NEW` brings it back under a new name. Because the clock is real, the
people of a restored world find that days have passed.

`scenarios/draconia_chat` is the world from before 2026-12-29. It stays stopped
and is not touched.

## The sheets

`character` is written in the first person and holds only what the person knows
of themselves. What is so and they do not know goes under `unnoticed`, which
only the orientation call reads; it is told never to pass it on. Until
2026-12-28 each sheet said that the character was an AI and knew it, and asked
directly, Draconia said so. Changing only the text around the sheet did not
help.

None of the six can read this project. Draconia has a shell that sees only her
own scratch folder.

## Orientation

Before every turn a separate model call writes a few lines that the person
reads: what is going on, how their body is, what they feel drawn to, what is
asked of them. It is given their own recent turns and nothing from the log. The
state of the body is carried from one account to the next, and is kept nowhere
else.

## Not to be built without Bruce's decision

Each of these was built in AllTheWorldAPlay, an earlier project that grew to
about 18,000 lines of engine by repairing one fault at a time, and was later
removed there or caused more faults than it cured.

- A map, distances or travel time.
- Lists of actions or of their results.
- Hunger, sleep, money, dangers.
- A model that plans, directs or criticises.
- A check of what people say, or any check that rejects an answer for its
  sense.
- Lives for people in the background.

## When something goes wrong

Somebody who forgets, misremembers or is unfair is a person, not a fault.
Report it and leave it.

Do not repair a fault while people are in the world, unless nobody can act or
something is being lost. Put it on a list and review the list as a whole. For
each fault ask where it enters (what the model was told, the instruction, the
form of the answer, or the model), what else has the same cause, and whether it
is better left alone. Repair the class of fault, never the single case.
