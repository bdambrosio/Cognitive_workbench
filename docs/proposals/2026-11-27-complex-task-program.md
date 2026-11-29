# Extending Jill to complex and longer-running tasks: review and program

Written 2026-11-27 by Claude for Bruce. Status: proposal. Nothing here is
built. Each phase that changes Jill goes to her first under
`docs/jill-review-levels.md`.

*Status 2026-11-29 (added after the fact).* Superseded by
[2026-11-27-long-tasks-architecture.md](2026-11-27-long-tasks-architecture.md),
which is what was built from. Phase 1 (in-turn `research`, the quote check)
landed with 784382a2; Phases 2 and 4 landed as that plan's Steps 3 and 4.

Inputs:
- the research worker deployed today (commit 3b9d32e5);
- the task set in `measure/jill_tasks/tasks.yaml` (24 tasks);
- the Hugging Face post "Swarms, Flocks, Gangs: How to build, train, and
  evaluate multi-agent systems" (Burtenshaw and Rasul, 2026-11-26),
  https://huggingface.co/blog/training-swarms. I worked from a fetched
  summary of the post with quotations, not from the page itself.

## 1. What the post does

It trains one small model (Qwen3-0.6B) with reinforcement learning so that
four copies of it, each holding one private integer, learn to message each
other and submit the sorted list. There is no lead agent. The tools are
`message`, `read_messages` and `check_notifications`. The reward is success
reduced by up to 25% for tokens used, shared by the team.

Reported results: training success rose from 6.6% to 82.3% over 75 updates;
26 of 32 held-out problems solved; tokens per attempt fell from about 13k to
8k. Cost: about five hours on two H200 GPUs, roughly $50.

## 2. What it does and does not tell us

**It is not evidence that several agents beat one.** The task cannot be
solved by one agent, by construction, and the authors say it "does not yet
test" that question. The held-out sample is 32 problems, and the comparison
with untrained best-of-eight is not at matched tokens.

**It is a different architecture from ours.** Theirs is peers with private
information who must talk. Ours is one orchestrator with disposable workers
that never talk to each other.

What carries over is method, and one finding:

1. **Compare at matched budget.** This morning's comparison was one
   `search-web` call against three dispatches plus a synthesis turn. That is
   not matched. Every comparison below records tokens and wall time.
2. **Read success, cost and structure together.** A fan-out that finds more
   papers at three times the tokens has not been shown to be better.
3. **Start with a task that can be checked by a program.** Their verifier is
   an answer check. Most of our 24 tasks need a person to read the result.
   The set needs more tasks with a mechanical check.
4. **Communication had to be trained.** An untrained team succeeded 6.6% of
   the time. This supports deferring Jill's `run: "peer"` and `fanout`
   proposals: prompting agents to coordinate is the part that did not work
   untrained, even on a toy task.

This agrees with what this morning's searches found: at equal budget a
single agent usually matches a team, and gains appear only where the work
splits into independent parts and one aggregator checks the results. Jill's
synthesis reported those findings; I verified only the Kim et al. figures.

## 3. Where our deployment stands against the task set

From writing the tasks against the code, not from running them:

| The task needs | Tasks | Today |
|---|---|---|
| Workers that can run code | 5 | No worker has `exec-script` |
| Research inside the turn | 4 | Research runs only in the background |
| A rule for when to split | 3 | No guidance anywhere in her prompt |
| A plan that persists, a second round | 6 | Nothing carries a plan across turns |
| Write, run and look at an artifact | 3 | Not a worker task; no way to see a running app |

My judgment, stated as a prior to test: the gain we saw today came from a
worker reading the source and quoting it, not from running three at once.
The program below puts checking and persistence ahead of more agents.

## 4. Program

Each phase has a measure and a condition for stopping.

**Phase 0. Measure what exists. No change to Jill.**
Run the direct, inline and fan-out tasks (D1-D3, I1-I4, F1-F5) twice each:
once as deployed, once with `dispatch` refused, in a separate world so her
own memory is untouched. Record mode chosen, tokens, wall time, share of
quotations found verbatim in tool output, and the task's check.
Stop condition: if fan-out does not beat the no-dispatch arm on the F tasks
at comparable tokens, stop building for parallelism and keep only the
checking.

**Phase 1. Close the known gaps.** Three small changes, each proposed to her
separately.
- `research` callable inside a turn, blocking like `inspect`.
- A few sentences on when to answer directly, when to check one source, and
  when to split, taken from the first step of the Deep Research skill.
- A check in the harness: before a worker's report is delivered, each QUOTE
  is marked found or not found in that worker's tool output.
Measure: Phase 0 rerun; the D tasks must still be answered with no worker.

**Phase 2. A worker that computes.** A second worker type with
`exec-script`, confined to a named input folder (read) and a scratch folder
(write), with no network tools. For S3-S6 and R2.
Measure: totals reconcile to the source files; arithmetic appears in code
output, not in prose.
Decision for Bruce: this is code execution over private files.

**Phase 3. Staged work.** One vault note per task holding the plan, each
round's findings and the open gaps; a concern that points to it and
continues the task; a second round of workers after the first results. No
new store. For S1, S2, R3.
Measure: the final result cites the note; a restart in the middle loses
nothing.

**Phase 4. Build tasks.** She builds in her own turns with `exec-script`.
The missing part is seeing the result: a screenshot of the running app
returned as an image. For B1-B3.
Measure: B1 starts from one command and a person has played it.

**Phase 5. Recurring tasks.** The task note from Phase 3 plus a record of
what was already reported. For R1, R2.

**Phase 6. Exploratory: a trained worker.** The post's method applied to our
worker. The traces from Phases 0-3 are training data, and the Phase 1 quote
check is a reward a program can compute: verified quotations, less a
penalty for tokens. A small model trained this way could run on the second
GPU, so workers stop competing with Jill for the main model.
Preconditions: several hundred worker traces, and evidence that the quote
check agrees with a person's judgment of report quality.
Cost is unknown; the post's $50 was for a 0.6B model on a toy task.

A cheaper step toward the same end, before any training: run the existing
worker on an off-the-shelf small model on the second GPU and compare its
quote-verification rate with the main model's. Adding a model needs the
publisher's recommended temperature and Bruce's confirmation.

## 5. What I would not build

- Peer fan-out to Jack or other siblings, and a batch `fanout` tool.
- More than three concurrent workers, before Phase 0 shows three help.
- A `confidence` field in worker reports.
