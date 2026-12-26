# The memory step runs before the companion model is updated (2026-12-26)

Status: DRAFT, held. Not sent to Jill. Not to be tested on live turns or built
before 2027-01-09: three trials of the same step end on 01-06 (its wording),
01-07 (the check on who said what) and 01-08 (keeping what a fact means).
If Jill is to run on hosted GLM before then, Bruce decides whether to start sooner.
Level 3: it changes what Jill stores.

## Problem

After a turn, the companion model is updated first and the memory step runs
second. The memory step is shown the companion model, which by then already holds
whatever was new in the turn. It was told not to repeat what is there, and
GLM-5.3-Flash therefore stored a memory on 8% of Bruce's turns, against 43% on
local Qwen.

The change of 2026-12-23 kept the order and altered the instruction: the companion
model is labelled background, and the step is told not to skip a fact because it
also appears there. In the offline test GLM then stored on 23 of 37 turns instead
of 13. This has two weaknesses:
- it depends on the model following an instruction to disregard text it is shown;
- it has hardly been used on GLM: one of Bruce's turns since, with nothing stored.

## Change

Run the two steps in the other order: the memory step first, then the update of
the companion model. This was Bruce's idea: keep the new addition out of the prompt.
The memory step then sees the companion model as it was before the turn. It still
has the background, and what is new in the turn is not in it.

In `src/chat/chat_loop.py`, the `discourse` and `reflection` stages of the work
done after a turn change places. No new state is kept. The comments that describe
the order are corrected. Sensor turns do not update the companion model, so
nothing changes for them.

From reading the code, the update of the companion model does not use what the
memory step writes, or the reverse apart from the companion model itself. This is
checked again when it is built.

**The label stays, at first.** The memory step reads the last four messages, not
only the newest. A fact it missed on one turn can be in the companion model by the
next, so an instruction not to repeat what is there would still lose it. The
test below shows whether a shorter label does as well.

## What was tried before

On 2026-12-23 the companion model was left out altogether. GLM stored more, but
attached one fact to the wrong thing. Showing the earlier version was not tried.

## Offline test, before Jill is asked to accept a diff

Past turns, replayed with nothing written to her state. The record of each turn
already holds the companion model as it was before that turn.

| Version | Companion model shown | Label |
|---|---|---|
| A, as now | after the turn | present |
| B | before the turn | present |
| C | before the turn | shorter: "background, for understanding the exchange; take memories only from the latest exchange" |

- **Turns:** the ten known to hold something worth keeping, and 40 others of
  Bruce's chosen at random, from after 2026-11-20.
- **Models:** local Qwen and GLM-5.3-Flash, two runs each. DeepSeek 1214 as well
  if Jill has chosen to run on it. The hosted models need Bruce's permission,
  because the turns are private and are sent to Fireworks.
- **Included:** the second request for unreadable replies, the check on who said
  what, and the check for repeats.
- **Grading:** each memory is marked worth keeping, of little use, a repeat, or
  false, by a grader not told the version. Bruce sees totals only.

**Go on with B only if,** against A:
- on GLM, it stores on more of the ten known turns, or on as many with fewer
  false memories;
- on Qwen, memories worth keeping do not fall by more than 10%;
- on neither model do false memories or repeats rise by more than 5 points.

Choose C over B only if it is no worse on all of these. If neither passes, the
order stays as it is.

## Risks

- **Less recent background.** For anything new in the turn, the step has only the
  last four messages. That is where it should take it from, but a reference to an
  exchange just before them could be misread.
- **More repeats** of facts the companion model used to suppress. The check for
  repeats is the guard, and the test counts them.
- **A few seconds' delay** before the companion model is updated. The next turn
  could begin with the older version if it arrives in that time. How often that
  happens now, and by how much it would rise, is measured before the change ships.
- **Shared code.** Jack and Sentinel run the same steps.

## If it ships

- **Snapshot:** all of `scenarios/jill_chat/`, with the agents stopped,
  immediately before the restart.
- **Trial, 14 days, by model:** the share of Bruce's turns that store a memory; 30
  memories graded as above; up to 20 turns that stored nothing, checked for a fact
  worth keeping; and whether a false memory came back in a later prompt.
- **Revert if** fewer than half of the 30 are worth keeping, more than 4 are
  false, or Jill or Bruce asks.
- **Rollback:** revert the commit and retire unwanted memories by id. Restoring
  the copy is the last resort, because it loses everything stored since.
