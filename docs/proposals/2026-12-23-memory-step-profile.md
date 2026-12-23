# The memory step no longer treats the companion model as stored memory (2026-12-23)

Level 3: it changes what Jill stores. Branch `memory-step-profile`.

## Fault

From 2026-11-20 to 2026-12-23, Jill stored at least one memory on 38% of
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

- The heading over the companion model now says it is background, that it keeps
  no facts for later, that a fact from the latest exchange still needs a memory
  even if it appears there, and that only "Existing memories" shows what is
  kept.
- The line "Anything already in the companion model verbatim" is removed from
  the list of things to skip.
- Three code comments that described the old intent are corrected.

Not changed: the list of existing memories, the check for a repeat when a memory
is saved, the rule for silent sensor turns, and the model's effort level.
Autonomous turns are shown no companion model, so this does not change them.
Jack and Sentinel run the same code, so the change applies to them too.

## Tests on GLM-5.3-Flash

All on turns GLM had already handled, 12-20 to 12-23. Each version built up its
own memories as it went. The save-time repeat check was not run; "close" counts
memories at or above its 0.80 similarity threshold, which it would examine.

Bruce's 37 turns, active concerns included:

| | now | reworded |
|---|---|---|
| Turns that stored a memory | 13 | 27 |
| Memories | 18 | 45 |
| of those, close to a stored one | 5 | 12 |
| New user concerns | 3 | 10 |
| New agent concerns | 3 | 1 |

An earlier run without active concerns, on 53 turns (37 Bruce, 11 Claude, 5
sensor), compared a third version with the companion model left out. Turns of
Bruce's that stored a memory: now 7, reworded 23 (of 34 readable replies),
left out 28. Left out was not chosen: it stored more, and it placed one fact at
the wrong school, which the reworded version got right. All four facts known to
be lost were stored by both new versions. More model effort did not help in a
smaller test (1 of 10 turns).

Costs and limits:

- 45 memories on 37 turns is 1.2 per turn. Qwen's live rate is 0.59. Some are
  of little use: paths of image files, and the state of a task that ends the
  same day.
- 3 of 53 replies to the reworded version could not be parsed, against 0 for
  the other two. The same three turns, four more times each, gave 12 readable
  replies.
- Not tested on Qwen, because the local server was down. Qwen may store more
  than it does now.

## Stored state

- **Snapshot.** Immediately before the restart, with Jill stopped, copy
  `scenarios/jill_chat/Jill/` and `scenarios/jill_chat/resources/Jill/`.
- **Rollback.** Revert the merge and restart. That stops the extra memories; it
  does not remove them. To remove unwanted ones, retire them by id: every
  write is a row in `memories.jsonl` with its time. Restoring the snapshot is
  the last resort, because it loses everything she stored since.

## Trial

14 days from the restart, results given per model.

1. The share of Bruce's turns that store a memory, and memories per turn.
2. A sample of 30 memories written on Bruce's turns, or all if fewer, read by
   hand: worth keeping, of little use, a repeat, or false.
3. Bruce's turns that stored nothing, up to 20: did they hold a fact worth
   keeping?
4. New user concerns and agent concerns per day, against the 14 days before.
5. Contamination: of the memories measure 2 finds false, how many were later
   shown in her prompt (`recall_hits` in `reasoning_trace.jsonl`)? Each false
   one is retired by id when found.

Revert or reword if, in measure 2, more than a third are of little use or
repeats, or two or more are false; if agent concerns per day more than double;
or if Jill or Bruce asks. If fewer than 20 of Bruce's turns ran on a model, its
result is reported as not settled.
