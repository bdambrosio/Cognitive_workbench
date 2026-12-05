# The verdict on `done_when` is Jill's, not the worker's

Written 2026-12-05. Level 2 (text that shapes her replies, and her input).
Branch `goal-label`. Follows `2026-11-28-research-instruction.md`, which had
the worker end its report with a GOAL section: met, partly or not met.

## Fault

On 2026-12-05 Jill regraded the ten stored research reports that had a
`done_when` and no measure. She changed four of the workers' verdicts: two
from met to a lower verdict (`teortaxes-audit`, `eth-scenario-ev`) and two
from partly to met (`fireworks-incident-research`, `analytical-prompt-text`).
She had accepted all four when the reports first reached her. For
`eth-scenario-ev` the quote check beside the worker's "met" read 0 of 12.
Her diagnosis: she graded against the worker's verdict, not the condition.

The regrade was one model call over all ten reports. It is evidence that
the verdicts differ, not a careful second grading.

## Change

1. The worker is not asked for a verdict. Under GAPS it lists what the
   condition asks for that its answer does not have.
2. Under the report the harness repeats the condition as given, beside the
   quote check count or, for bench work, its own run of the measure.
3. Her `dispatch` description says the verdict is hers, how to judge each
   part of the condition, that a quotation marked NOT FOUND does not count
   toward a part about sources, and that for bench work she says which parts
   rest on the worker's word.

No new tool argument, no new model call, nothing new stored. The separate
judge call Jill first proposed was not built: it would read the same report
with the same ambiguity, and she already reads it.

## Review

Fresh-context review, 2026-12-05: six wording defects, no broken code path;
all fixed in the second commit on the branch.

Jill, 2026-12-05 19:25 UTC (`conversation.txt`, "Claude <- Jill"): accepted
with no changes.

## Trial

Runs until ten research dispatches with a `done_when` have finished after
the restart, or 28 days, whichever comes first.

Measure: her verdict as she gave it to the person, per task. At the end
Bruce or Claude grades the same reports without seeing her verdicts and
counts the disagreements. Baseline: 4 of 10.

Revert if the disagreements are 4 or more of 10, if she gave the person no
verdict on 3 or more of the 10, or if she asks at any time.
