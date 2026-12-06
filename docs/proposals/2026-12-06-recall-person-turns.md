# Automatic recall only on turns someone sent

Written 2026-12-06. Level 3: how her input is assembled is level 2, and the
change also stops rows being added to `near_misses.jsonl` from sensor turns.
That log is read into the reflection prompt, so it counts as stored state
and the change is reviewed one level higher. Branch `recall-person-turns`.
Companion proposal: `2026-12-06-no-arrival-memories.md` on branch
`no-arrival-memories`.

## Fault

On every turn the whole turn text is embedded and the three nearest
memories are placed in her prompt. From 2026-11-06 to 2026-12-06 all 2,161
turns got exactly three; the 0.5 similarity floor excluded nothing.

Fresh-context graders judged the three memories on a seeded random sample of
130 of those turns:

| Turns | Memories | Needed | Same topic, not needed | Unrelated |
|---|---|---|---|---|
| 50 from Bruce | 150 | 16 | 35 | 99 |
| 50 fired concerns and scheduled items | 150 | 1 | 95 | 54 |
| 30 from sensors and peers | 90 | 4 | 18 | 68 |

On fired and scheduled turns the same-topic memories mostly restate the
turn's own instruction (the PV query details, the check-in clause). Jill,
2026-12-06 17:35 UTC: a memory that copies the instruction can read to her
as a second source agreeing with it.

The third row is 20 sensor turns and 10 peer turns. Of its 4 needed
memories, 2 were on one sensor turn (mail from a shop; both recorded that
she treats shipment mail as needing no action) and 2 were on two peer turns.

The grading measured what was shown. It did not measure whether a needed
memory existed and was not shown.

## Change

The automatic lookup runs when the turn was sent by a person or a peer
agent, and on the turn that wakes her when a dispatch finishes. A sensor
report gets no recalled memories in the prompt, and neither does a fired
concern, a scheduled item or a reminder. Her `recall` tool and Note search
are unchanged and remain available on those turns.

Dispatch-wake turns keep the lookup at Jill's request (below). None were in
the graded sample, and on such a turn she may report a result to a person.
The lookup there is made on the turn's text, which names the finished task
and does not contain its result. Reminder turns were not graded either and
lose the lookup.

With no lookup on sensor turns, no near-miss rows are written from them.
Fired and scheduled turns already wrote none.

Turns from Bruce are unchanged: still three memories each time. Returning
fewer than three there is deferred. No similarity cut-off does it: on the
graded turns from Bruce, needed memories had a median similarity of 0.706
and unrelated ones 0.681.

## Effect on the memory-corrections trial

A memory flagged as possibly corrected by a later one is shown to her only
through this lookup. Since flags began, 191 turns showed a flag: 34 on
person or peer turns, 1 on a dispatch wake, and 156 on turns that lose the
lookup. From the restart, that trial counts occasions only on turns that
keep the lookup; 191 is not carried forward as its baseline.

## Review

Fresh-context review, 2026-12-06: no broken code path; an empty list is
handled wherever recall is consumed. Five defects in the text, all
addressed: the effect on flagged memories was not stated; reminder and
dispatch-wake turns were not named; a code comment overstated the grading;
the measure 3 baseline could not be derived; measure 1 made unchanged
behaviour a revert condition.

Jill, 2026-12-06 18:00 UTC (`conversation.txt`, "Claude <- Jill"): accepted
with two changes, both made. Dispatch-wake turns keep the lookup. The
memory-corrections trial is counted on the turns that keep the lookup. She
withdrew her request for a similarity cut-off on Bruce's turns after seeing
the scores, and described this change as one that removes unneeded text and
repeated instructions, not one that improves relevance.

## Before the restart

Snapshot: copy `scenarios/jill_chat/Jill/` and
`scenarios/jill_chat/resources/Jill/`.

Rollback: revert the merge and restart. Nothing is written by this change.
What is lost is the near-miss rows sensor turns would have added during the
trial; they cannot be rebuilt exactly, because the memory store changes.

## Trial

14 days from the restart.

Measures:
1. `recall_hits` in `reasoning_trace.jsonl` is empty on every sensor turn,
   fired concern, scheduled item and reminder, and is not empty on turns
   from Bruce or on dispatch wakes.
2. Her use of the `recall` tool on the turns that lose the lookup.
   Baseline: at most 11 turns in 30 days (the count includes peer turns).
   Reported, no threshold.
3. At the end, 30 turns that lost the lookup are drawn from the trial
   at random. For each, the old lookup is run offline on the turn's input
   and a grader, using the 2026-12-06 rubric, marks any memory that was
   needed and that the turn's own text did not already state. Baseline from
   the sample above: 2 of 70 such turns (1 of 50 fired or scheduled, 1 of 20
   sensor).
4. Contamination check: no row in `near_misses.jsonl` after the restart has
   a sensor report as its `query_head`.

Revert if measure 3 finds such a memory on 4 or more of the 30 turns, if
a turn that should have none shows recalled memories, or if she asks at any
time.
