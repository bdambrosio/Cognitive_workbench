# A second pass chooses which recalled memories are shown

Written 2026-12-08. Level 3: how her input is assembled and the text of her
prompt are level 2, and the change also alters which rows are added to
`near_misses.jsonl`. That log is read into the reflection prompt, so it
counts as stored state and the change is reviewed one level higher. Branch
`recall-judge`. Jill and Claude each proposed this pass on 2026-12-08
(`conversation.txt`, "Claude <- Jill", 18:11 UTC).

## Fault

On a turn from Bruce the three memories nearest the message are shown.
Graded 2026-12-06 on 50 such turns: 16 of the 150 shown were needed. Of the
29 memories graders found needed, 28 were among the ten nearest and 11
among the three nearest. The needed memory is found and then not shown, or
shown beside two that are not needed. No similarity cut-off separates the
two groups.

## Change

On a turn sent by a person or a peer agent, one call to her own model reads
the ten nearest memories, the previous exchange and the message, and keeps
the memories the message needs: at most three, and none when none is
needed. Those are shown. The call uses her model's default reasoning level
(medium on the current model) and its configured temperature.

- When the call fails, or its answer is not a list of the ids it was
  shown, she is shown the three nearest, as now.
- When the pass keeps none, the recalled-memories section is absent from
  her prompt, as it already is on sensor turns.
- When the pass ran, the section says so: how many it read, how many it
  kept, that it can be wrong in both directions, and that the `recall` tool
  searches the rest. The "closest not shown" line is absent, since the cut
  was not made by score.
- The turn that wakes her when a dispatch finishes keeps the three nearest.
  It was not measured.
- Near-miss rows are written for ranks 4 to 6 of the ten candidates,
  leaving out a memory the pass kept. The ten are ranked over a wider fetch
  (20) than the present one (6), so these are not always the rows written
  now, and a memory withdrawn from the first six is replaced by the next.
- The `recall` tool is unchanged.

## Measurement

Offline on 2026-12-08, on copies of her files. Two samples of 50 turns from
Bruce: the 12-06 sample, and a fresh one graded blind with the same rubric.
Needed memories shown, and memories shown, per 50 turns:

| | 12-06 sample (28 needed among the ten nearest) | Fresh sample (17) |
|---|---|---|
| Three nearest, as now | 11 needed, 150 shown | 8 needed, 150 shown |
| This pass, 4 and 3 runs | 15 to 22 needed, 37 to 47 shown | 13 to 14 needed, 46 to 48 shown |

- Per 50 turns the pass dropped 0 to 5 needed memories that are shown now,
  and added more than it dropped in every run.
- On turns where no memory was needed it showed nothing on about 24 of 32
  and 24 of 39.
- The call took a median of about 4 seconds; single calls took up to 18.
  This is added to the wait for every reply to a person or peer.
- All 350 answers at this reasoning level could be read.
- With the prompt exactly as the branch sends it: 20 and 21 of 28 on the
  12-06 sample, 14 of 17 on the fresh one.

Limits: one grader per turn; counts this small move by 2 or 3 between runs;
peer turns were not measured; whether her replies improve was not measured.
The measured candidates were the ten nearest by raw similarity; the live
ten are ranked after the existing age adjustment.

## Effect on running trials

- Recall on person turns (from the 12-06 restart): its measure 1 expects
  `recall_hits` to be non-empty on turns from Bruce. With this change an
  empty list there is correct when the log line shows the pass kept none.
- Memory corrections: a flagged memory is shown only when the pass keeps
  it, so fewer flag occasions will occur.

Bruce decides whether this ships before those trials end (about
2026-12-20) or after.

## Before the restart

Snapshot: copy `scenarios/jill_chat/Jill/` and
`scenarios/jill_chat/resources/Jill/`.

Rollback: revert the merge and restart. The change writes nothing except
near-miss rows. The rows written during the trial differ from those the
present code would have written, and the difference cannot be rebuilt.

## Review

Fresh-context review, 2026-12-08, after the proposal was first sent to
Jill at Bruce's instruction. Three defects, all addressed: an answer whose
ids could not be read was taken as "kept none" (now it shows the three
nearest, with a warning); the near-miss rows were described as unchanged
and are not; the previous exchange was built on the assumption that the
message had been stored.

Jill, 2026-12-08 21:52 UTC (`conversation.txt`, "Claude <- Jill"): accepted,
no changes to the trial terms. She asked for the time of each call in the
log (added). She keeps the right to ask for a revert, because the failure
she expects, the pass dropping a correction or a standing preference, would
show in a single turn before it shows in a count.

## Trial

14 days from the restart.

1. The process log has one line per person or peer turn, "recall pass kept
   n of m" with the seconds the call took, or a warning that it fell back
   to the three nearest. The seconds were added at Jill's request, to show
   whether a long call is rare or happens under load.
2. Contamination check: no near-miss row names a memory that was shown on
   the same turn.
3. At the end, 30 turns from Bruce are drawn at random. A grader marks the
   needed memories among the ten nearest, with the 2026-12-06 rubric. Count
   the needed ones the pass showed and the needed ones the three nearest
   would have shown.

Revert if the fallback warning occurs on more than 1 turn in 20, if measure
3 finds the pass showed fewer needed memories than the three nearest would
have, if Bruce finds the added wait unacceptable, or if she asks at any
time.
