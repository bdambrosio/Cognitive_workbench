# Research on request: an explicit instruction, for library and bench work

*Status 2026-11-29 (added after the fact): branch A landed as
f6ccd79e..69f4f54a and branch B as f1842a28..a13d16f7; the merged diffs are
beside this file. The 5-minute cap was settled as option (a), a command must
finish within 5 minutes. No sign of Section C was found, but the evaluator
was not searched for it.*

Written 2026-11-28. Design only; nothing is built. Follows the trials of the
same day: on F1 and F3 Jill answered survey questions from one search and from
memory, and on a bench task (speed up `line_of_sight`) she got a 10x speed-up
that the measure confirmed. The measure did not see that she had also changed
`height_at` and hard-coded three constants.

Bruce's decisions: the goal is a dispatch argument; bench work must not assume
code optimisation (graphics quality is the test case); Jill chooses the number
of legs.

## A. The instruction

Bruce writes, in plain words: "Research: <topic>. Done when: <goal
condition>." For bench work he may add "Measure: <how to measure>" and
"Scope: <what may change>". No syntax is enforced and no code looks for the
words; Jill reads the request.

Her `dispatch` description gains a paragraph: when the person asks for
research and states a goal, run it as a research dispatch, pass the goal
through unchanged as `done_when`, choose the number of legs for the size of
the job, and report the result against the goal.

`done_when` (new, research dispatch only). The harness puts it in the
worker's prompt under its own heading. The answer form gains:

    GOAL
    met | partly | not met: <why, against the condition as written>

A leg that ends "not met" does not start the next leg by itself. Jill decides
whether to resume the task with `task`.

## B. Two kinds of research

**Library** (no `measure`): today's contract, unchanged: findings as claim,
exact quotation and source; QUOTE CHECK by the harness. `done_when` carries a
coverage standard, for example "the main published positions, each with its
source".

**Bench** (`measure` given; needs `folder`). A measure has two parts, either
or both:
- `command`: run in the worker's sandbox on the worker's copy. Its output is
  text, and it may write image files to `$SCRATCH`.
- `rubric`: how to judge the command's output, in words. Needed where the
  quality is a judgement, such as how a game looks.

What changes for the worker:
1. Method: run the measure on the original first and record it as the
   baseline; work on a copy in `$SCRATCH`; change only what the scope allows;
   measure after each change; keep the best version; stop when the goal is
   met or the limits are reached.
2. Answer form, in place of FINDINGS:

       BASELINE  the measure on the original
       RESULT    the measure on the final version
       FILES     the changed files, in $SCRATCH
       CHANGES   what was changed and why, including anything outside the scope
       GOAL      met | partly | not met: <why>

What the harness adds when the task ends:
3. MEASURE CHECK: it runs `command` itself on the worker's files, in the same
   sandbox, and appends the output as it came. If there is a `rubric`, a
   separate model call (not the worker) applies the rubric to that output,
   images included, and its judgement is appended too. The worker does not
   grade its own result.
4. CHANGE LIST: the changed and added files, with the hunk headers of a
   unified diff (which name the enclosing function for most languages). It
   shows when a change reaches past its scope. The full diff stays in
   `$SCRATCH` for whoever reviews it.

What stays a judgement: whether a change works only for this input (for
example hard-coded constants). Her prompt says a bench result is not ready to
merge until someone has read its diff: Jill, a fresh review, or Bruce.

Limits are unchanged: up to 4 legs, 30 minutes, 60 steps, 5 minutes per call.

## C. Noticing without being told (sketch, not planned)

Either a rule in her prompt describing survey-shaped questions, or a depth
judgement (lookup, survey, experiment) from the per-turn evaluator shown in
her ORIENTATION block. Measured by F1 and F3 as written, with D1-D3 as the
control against dispatching on casual questions. Only after A and B give good
results when she is told.

## Trials

- F1 and F3 with the explicit instruction, against the known answers and the
  task checks (compare with the runs of 2026-11-28 10:25 and 10:42).
- One bench task too big for one turn, with scope and measure: one by command
  (code speed) and one by rubric (graphics quality).
- D1-D3: still answered directly, no dispatch.

## Build

Level 3 (new tool arguments and a new harness step). Two branches, two
proposals, each with a fresh review, Jill's answer and Bruce's diff read:
first A (`done_when` and the GOAL section), then B (`measure`, MEASURE CHECK,
CHANGE LIST, the bench answer form).

## Jill's review, 2026-11-28 19:14 UTC: accepted, with three additions

1. The Background results put the worker's GOAL line next to the QUOTE CHECK
   count in one line (for example "GOAL as reported: met; quote check: 2 of 4
   NOT FOUND"), so a claimed success that the check contradicts is seen.
2. The MEASURE CHECK block labels BASELINE as the worker's own run; only the
   result is re-run by the harness. (Re-running the baseline too is not done
   this cycle; it doubles the harness's sandbox time.)
3. A rubric is applied by the same model in a separate call with none of the
   worker's context. Change to a different model only if its judgements start
   to approve everything.

She prefers the evaluator option for C. She raised the 5-minute cap per call:
a slow measure cannot be run by the worker or checked by the harness. Bruce
to decide: (a) measures must finish in under 5 minutes, stated in her text;
or (b) a longer cap for the MEASURE CHECK only.
