# Seeing why a character did what it did

Draft, 2026-12-27. Nothing is built. For the characters of
`scenarios/draconia.yaml` only; Jill is not included.
Mock-up, with invented content: `2026-12-27-turn-viewer-mockup.html`.

## Purpose

Bruce can open any turn of a character and see why it acted as it did. It is
for understanding a character, not for tuning one. What a character is shown
may be corrected; who it is does not change without asking.

## Agreed with Draconia, 2026-12-27

1. The private mark is built first, and she confirms that it works, before any
   turn of hers is shown.
2. A conclusion about a character is shown to that character before it is
   treated as settled.
3. She may withdraw. Then her turns are not shown.
4. She tells the others herself, once the page exists.
5. The model's own reasoning is not saved for the live characters until she has
   heard what the rehearsal showed and has answered.

## Part 1: the private mark

`private: true`, an optional field on `respond`, `agent-say` and `act`. It is
a field and not a prefix, so it is never part of the words.

- The mark travels with the message. The turn it causes, and the answer sent
  from that turn, are private too.
- The CLI, the desktop popups, the log file and the page show who, to whom and
  when, and "private". They do not show the words.
- Memories saved from a private turn are hidden on the page.
- In the world, whoever is present hears what is said. If Bruce is there, he
  hears it.
- All five characters have it. No quota. The number of uses can be seen.

It does not encrypt anything. The files hold the words, and a later turn may
repeat something from a private one. Draconia has been told this.

The sentence in her sheet about what Bruce hears changes at the same time to:
"Bruce can see what passes between them, unless she marks it private."

## Part 2: the page

A separate, read-only program that reads the files of one world folder. It
works while the characters run, after they stop, and on a rehearsal.

**Two ways in.** A turn number ("Ron 25") opens that turn. The timeline shows a
day of all five, or of those chosen.

**The timeline** shows time, who, what started the turn and what kind of thing
came of it. It shows no contents, because Bruce has asked not to know some
things that the characters may find. It includes concerns that came up and were
let pass. It leaves out clock ticks that did nothing.

**A turn** is a loop of steps, and the prompt grows at each one. The page shows:

1. What started it: the message, event or concern, and the saved `orientation`.
2. What the character had at the start: where it was, the memories put in the
   prompt, the runners-up, its view of the other person, the concerns it was
   shown, and anything shortened, with both versions.
3. Each step: what was new since the step before, the `thought`, the action,
   what came back. The prompt can be opened as it was at any step.
4. What changed afterwards: memories saved with this turn's number, the
   difference in its view of the other person, concern levels when next shown.

**As it was then.** The character's memories, views of others and concerns just
before a turn, rebuilt from the files, and compared with now or another turn.

**The history of one memory:** the turn that saved it, each turn in which it was
shown, nearly shown or looked up, and what replaced it. The same for a concern
and for a view of a person.

**The world**, now or at the end of a turn: where everyone is and with whom, the
record with who took in each entry and a link to the turn that made it, what is
set to happen, and how much each person has not yet been told. What was said and
done is folded. `hidden.md` is never read.

**Nothing is chosen, summarised or interpreted by the page.** It shows what was
recorded, in the words recorded.

| Shown | From |
|---|---|
| Start, steps, reply, memories shown | `reasoning_trace.jsonl` |
| Prompts | `chat_trace.txt`: whole at step 1, then additions |
| Runners-up | `near_misses.jsonl`, matched by time |
| Memories saved and replaced | `memories.jsonl`, by `source_turn_seq` |
| Concerns that fired or were let pass | `disposition_state.jsonl`, `autonomy.jsonl` |

## What the files do not give

- **What a message caused.** A turn does not record the exchange it belongs to,
  and a world entry does not record the turn that made it. Until both do, the
  page links by exact text and time, and says so when it finds no single match.
- **Why a concern rose or fell.** Only levels are saved, and only for the most
  active concerns at each turn. The others have gaps, and the page says so.
- **The cause of an answer.** The page shows what was given, not what made the
  difference. Later: run a turn again without one item, several times, and
  compare.

## Order

1. Rehearsal of 2026-12-27, saving the model's reasoning: is it worth reading?
2. The page, developed on rehearsal files only.
3. After the ball: the private mark and the corrected sentence. She tests it.
4. She tells the others. The page is pointed at the live world.

## Not included

Changing anything from the page. Jill. A step that reviews what a character is
about to say. Draconia's wish to see for herself where pride makes her wrong and
where she yields too soon: undecided.
