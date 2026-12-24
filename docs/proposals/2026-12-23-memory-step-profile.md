# The memory step no longer treats the companion model as stored memory (2026-12-23)

Level 3: it changes what Jill stores. Branch `memory-step-profile`.

## Fault

From 2026-11-20 to 2026-12-23, Jill stored at least one memory on 43% of
Bruce's turns on local Qwen (381 turns) and on 8% on GLM-5.3-Flash at Fireworks
(37 turns). The write itself works: GLM returns an empty list. Facts Bruce told
her on 12-20 and 12-21 are in `conversation.txt` and not in her memories.

After a turn, the companion model is updated first and the memory step
(`_reflect_and_remember`) runs second. The memory step is shown the updated
companion model under "do NOT re-extract from this; use only to avoid
duplicates", and is told to skip "anything already in the companion model
verbatim". A new fact is therefore already in the companion model when the
memory step reads it. GLM follows the instruction and stores nothing. The
companion model is rewritten every turn, so the fact can later disappear.

## Change

In `src/chat/reflection.py`:

- The heading over the companion model now reads: "background, for understanding
  the exchange. Apply the STAGE 2 rules as if this section were absent: take
  memories only from what is said under "## Latest exchange", never from here,
  and do not skip a fact because it is also here".
- The line "Anything already in the companion model verbatim" is removed from
  the list of things to skip.
- Comments there and in `chat_loop.py` that described the old intent are
  corrected.

Not changed: the list of existing memories (the closest 8), the check for a
repeat when a memory is saved, the rule for silent sensor turns, and the model's
effort level. Autonomous turns do not run the memory step. Jack and Sentinel run
the same code, so the change applies to them too.

## Tests on GLM-5.3-Flash

Turns GLM had already handled, 12-20 to 12-23, with active concerns and the
save-time repeat check. Each version built up its own memories as it went. The
live prompt often also carries this turn's thoughts, near-misses and expectation
checks; the test did not.

| | now | changed |
|---|---|---|
| Bruce's 37 turns: stored a memory | 13 | 23 |
| memories kept | 18 (no repeat check) | 36 |
| new user concerns | 3 | 10 |
| new agent concerns | 3 | 4 |
| Claude's turns: stored a memory | 4 of 11 (no concerns shown) | 9 of 10 |
| memories kept | 14 (no repeat check) | 21 |

One of Claude's 11 turns gave a reply that could not be parsed.

Two readers graded the 36 memories without being told their source, mixed with
36 that Qwen stored live on Bruce's turns up to 12-17 and 33 from another
wording. They agreed on 100 of 105.

| | worth keeping | little use | repeat | false |
|---|---|---|---|---|
| changed, GLM | 24 | 9 | 2 | 1 |
| Qwen, live, old wording | 16 to 18 | 6 to 8 | 3 | 9 |

The two sets come from different conversations, so this shows that the changed
wording on GLM is not worse than what is stored today, not that GLM is better.
The one false memory records a proposal of Jill's as agreed.

Other versions tried: leaving the companion model out (stored more, and placed
one fact at the wrong school); a first rewording that said "still needs a memory"
(19 of 45 of little use or repeats, and it copied text from the companion
model); and this wording plus a rule to skip passing task states (33 kept, two
false, and it missed one known fact).

**Not tested on Qwen**, because the local server was down. Qwen does not show
the fault, and may store more than it does now.

## Side effects

- More memories means more save-time checks. A memory at 0.80 similarity or more
  to the closest live one with the same entity is judged a restatement (not
  stored), a revision (replaces it) or distinct (both kept). A new memory close to
  others can also flag them as possibly corrected, and the flag is shown in later
  prompts.
- User concerns rise. They do not fire; they appear in her prompt and decay.

## Stored state

- **Snapshot.** Immediately before the restart, with the agents stopped, copy
  `scenarios/jill_chat/` folders `Jill/`, `Jack/`, `Sentinel/` and `resources/`.
- **Rollback.** Revert the merge and restart. That stops the extra memories; it
  does not remove them. Unwanted ones are retired by id from the rows in
  `memories.jsonl`. Where a retired one had replaced an older memory, the older
  one has to be restored as well. Restoring the snapshot is the last resort,
  because it loses everything stored since.

## Trial

14 days from the restart, results given per model. A write is matched to its turn
by time and entity, because `source_turn_seq` can name a later turn.

1. The share of Bruce's turns that store a memory, and memories per turn. The
   same for turns of Claude and Jack, and for sensor turns.
2. 30 memories from Bruce's turns and 15 from the others, graded as above by two
   readers who are not told the model.
3. Up to 20 of Bruce's turns that stored nothing: did they hold a fact worth
   keeping?
4. New user concerns and agent concerns per day, against the 14 days before.
5. Contamination: for each memory graded false, whether it reached a later prompt
   (arrival recall, the recall tool, or this step's own list). It is retired when
   found.

Revert or reword if, among the 30, fewer than half are worth keeping or more than
4 are false; if agent concerns per day more than double, or user concerns per
day more than quadruple; or if Jill or Bruce asks. A model with fewer than 20 of
Bruce's turns is reported as not settled.

### Amendment to the revert conditions, made after the trial began

Agreed by Jill on 2026-12-24 02:59 UTC and by Bruce on 2026-12-24 03:34 UTC. The trial
began at the restart of 2026-12-23 20:50 UTC.

- A memory that credits Bruce with something only Jill said, or records her
  proposal as agreed, is counted separately as wrong credit. It is reported, and
  does not count toward the limit of 4 false memories.
- "Worth keeping" is judged on content alone, with wrong credit set aside.

Reason: this older fault would probably have met both conditions on Qwen whatever
the effect of the change on trial. See `2026-12-23-memory-credit-check.md`.

## Review

Fresh-context review, 2026-12-23, of the first rewording: not ready. It found
the copied text, the share of little use, the missing results for Claude's
turns, the wrong turn matching and gaps in the snapshot and rollback. This
version answers those points. The new wording is close to the reviewer's own
suggestion, and has not had a second review.

Jill, 2026-12-23 20:03 UTC: accepted, with one condition: the model behind each
turn before the restart must be recorded, so that the trial can compare models.
It is: `substrate_line` in `reasoning_trace.jsonl` names the model of each turn,
and turns from 2026-11-20 on were copied to
`scratch/claude_handoff_20261223/turn_models_before.jsonl` (not in git). Turns
whose line names no model are left out of per-model results. She notes that the
false memory on GLM and most of those on Qwen are one fault: a statement of hers
recorded as Bruce's or as agreed. This change does not fix it.
