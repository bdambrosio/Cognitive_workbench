# A sensor turn Jill says nothing on writes no memories

Written 2026-12-06. Level 3: reflection is level 2, and the change is to
what she stores, which is reviewed one level higher. Branch
`no-arrival-memories`. Companion proposal: `2026-12-06-recall-person-turns.md`
on branch `recall-person-turns`.

## Fault

Reflection runs after every sensor turn and stores what it extracts as
memories. From 2026-11-06 to 2026-12-06 sensor turns wrote 147 memories.
111 of them came from turns on which Jill said nothing. In a random 16 of
those 111 (feed lists excluded), 12 recorded only that an email had arrived,
3 restated a headline and 1 held content from an email.

35 of the 111 are lists that begin "New RSS items in watched feeds on
<date>". Those lists are 10% of recent memory writes and were 32 of the 90
memories recalled on a graded sample of 30 sensor and peer turns, where 68
of the 90 were unrelated to the turn.

Jill, 2026-12-06 17:35 UTC: these are a sensor log, not memory; what should
persist is content she read or a decision she made, not the arrival.

## Change

When a sensor turn ends with no reply from her, reflection still runs, and
its concern stages are unchanged, but the memories it returns are not
written. Each is recorded as a row in `memories.jsonl` with the event
`withheld_silent_sensor_turn` and its text, category and polarity. Her
`recall` tool can read that file, so a withheld row can reach her if she
searches there; it is never recalled automatically.

Sensor turns on which she speaks, and all other turns, are unchanged.

## What was tried first and dropped

A line in the reflection prompt telling the model to skip arrival records.
Replayed on 12 stored sensor turns, twice each, on her local model: the
prompt with the line still wrote arrival records (5 in one mail turn). The
same replay showed where the feed lists come from: the prompt on main wrote
none in 32 runs until earlier feed lists were shown to it under "Existing
memories", then wrote 6 in 24 runs. The replay is a simplified copy of the
live prompt, so these counts show direction only.

## Not in this change

- The memories already stored. About 50 feed lists and a larger number of
  mail-arrival records remain, are still recalled, and by the replay above
  still prompt new ones on sensor turns she speaks on (10 feed lists in the
  30 days). Retiring them is a separate decision, hers first.
- A decision she makes silently on a sensor turn ("shipment mail is noise")
  is no longer stored from that turn.
- Reflection reads the last four entries of the sensor's thread. On a turn
  she speaks on, earlier silent reports are still in view and can still be
  written as memories. This is read from the code, not observed.

## Review

Fresh-context review, 2026-12-06: no broken code path. Five defects, all
addressed: the withheld texts went to a rotating log without category or
polarity (now rows in `memories.jsonl`); the tests did not reach the
turn-level rule (now run through the post-turn job, with a peer-turn case);
measures 1 and 4 rested on a join that can misattribute (stated below); the
four-entry reading above was not listed; one comment overstated the sample.
The three call sites in the turn handler that pass "she said nothing" are
not covered by a test.

Jill, 2026-12-06 18:02 UTC (`conversation.txt`, "Claude <- Jill"): accepted
with no change to the diff. She asks that:
- the memories already stored be handled by a one-time pass that lists
  candidates for her to confirm before they are retired, landing close to
  this change, because each leaves open a path the other closes;
- measure 3 be done once, at the end of the trial.
She accepts losing decisions made on silent turns, and notes that she has no
tool to store a memory during a turn, so the way to keep one is to say
something on that turn.

## Before the restart

Snapshot: copy `scenarios/jill_chat/Jill/` and
`scenarios/jill_chat/resources/Jill/`.

Rollback: revert the merge and restart. Nothing written during the trial
needs undoing, because the change only withholds memories. A withheld memory
she wants can be stored from its row in `memories.jsonl`. The withheld rows
stay in that file after a revert. The snapshot is needed only if something
else goes wrong.

## Trial

14 days from the restart.

Measures, from `memories.jsonl` and `reasoning_trace.jsonl`:
1. Memories written from silent sensor turns. Expected 0. Baseline 111 in
   30 days.
2. Memories written from sensor turns she spoke on. Baseline 36 in 30 days;
   reported, no threshold.
3. The withheld rows. At the end of the trial Jill is shown the list and
   marks the ones she would have kept.
4. Contamination check: no memory written after the restart has a silent
   sensor turn as its `source_turn_seq`.

A memory's `source_turn_seq` is the turn that was current when it was
written, and reflection runs after its turn, so a memory from an earlier
turn can carry a silent sensor turn's number. A non-zero count in measure 1
or 4 is checked by hand against the trace before it counts. The baseline of
111 was counted by the same join.

Revert if measure 1 is not 0 after that check, if she marks 10% or more of
the withheld list, or if she asks at any time.

## One-time pass over the memories already stored

Built 2026-12-06 at Jill's request: `src/scripts/retire_arrival_memories.py`.
Of 301 live memories written on sensor turns, her model judged 102 to be
arrival records. She was sent the list and answered at 18:21 UTC: retire all
102 and six more the model had kept. The 108 ids are in
`2026-12-06-arrival-memory-ids.txt`.

To apply, with Jill stopped and after the snapshot:

    python3 src/scripts/retire_arrival_memories.py --apply docs/proposals/2026-12-06-arrival-memory-ids.txt

`--undo` restores all of them. Nothing is deleted.
