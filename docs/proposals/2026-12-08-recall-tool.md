# The `recall` tool reads from the end, and the memory selection step is named and visible

Written 2026-12-08. Level 3: it changes one of her tools. It also changes
text in her prompt (level 2). It writes nothing to her stored state. Branch
`recall-tool`.

## Fault

On 2026-12-08 (turn 10592) Bruce asked "what was the last thing we talked
about last night?". Her reply was wrong in two ways.

1. **The `recall` tool could not reach the end of the record.** Its
   instructions begin "read `conversation.txt` whole". That file has 147,000
   lines and a read returns about 10,000 characters. Its tools are `list`,
   `read` by line range, `grep` and `respond`; none reads the end of a file
   or reports its length. It read lines 1 to 50 (May), found the day by
   grep, which returns the earliest 50 matches, walked forward about 150
   lines a step and stopped at its 10-step limit. Both calls on that turn
   ended this way. Since 2026-11-01, 11 of 38 `recall` calls ended at the
   limit; the other nine have not been read.
2. **"Last night" was searched as a UTC date.** The files are stamped in
   UTC. Bruce's evening of 12-07 is 03:00 UTC on 12-08, and neither call
   covered it.
3. **She took the tool's output for the new memory selection step.** The
   step is called "a second pass" in her prompt, the proposal called it the
   "recall pass", and her tool is named `recall`. When the step kept no
   memory her prompt said nothing, so she could not tell it had run. Her
   words, 22:03 UTC: "If the pass kept nothing, I should see a line saying
   so, rather than silence."

## Change

The `recall` subagent:
- `read` accepts `tail`: the last N lines of a file (records, for a
  `.jsonl` file). When the range is over the read limit, the end is kept
  and the start is cut, with a line saying so.
- `list` gives each file's length in lines.
- Its instructions no longer say to read `conversation.txt` whole. For a
  question about a recent time it reads the end; for a topic, a name or a
  phrase it greps and reads around the hit.
- Each query carries the time now in UTC and in local time, and the
  instructions say that the files are in UTC and a time of day in the query
  is local.

Her prompt:
- The sentence about the step that chooses which memories are shown now
  calls it a "memory selection step" and says it is not the `recall` tool.
- When that step read memories and kept none, a "Recalled memories" section
  says so: how many it read, that it kept none, that the lookup ran, that it
  can be wrong, and that it is not the `recall` tool. When no lookup was
  made (sensor turns, turns she starts herself) there is still no section.

Not changed: what the step selects, grep's limits, the 10-step limit, and
what the tool returns when it reaches the limit.

## Review

Fresh-context review, 2026-12-08, before this reached Jill. Four defects.
Three are fixed: the time line made an empty query non-empty, so the
subagent's guard against one no longer applied; `tail` 0 was ignored
instead of refused; a cut `tail` read began mid-line. One is left: `list`
counts newline characters, so a file containing a bare carriage return
would be numbered differently by `read`. Her files do not contain one.

Jill, 2026-12-08 22:10 UTC (`conversation.txt`, "Claude <- Jill"): accepted,
no changes to the trial terms. She ran the tests and the `tail` edge cases
on the branch herself, and agreed to leave the carriage-return defect.

## Before the restart

Nothing is written to her stored state by this change, so no snapshot is
required by it. Rollback: revert the merge and restart.

## Trial

14 days from the restart.

1. The share of `recall` calls that end at the step limit
   (`exit=max_iters` in `subagent_traces/recall_*.txt`). Baseline: 11 of 38
   since 2026-11-01.
2. Each `recall` call whose query asks about a recent time is read: did it
   read the end of the file, and did it cover the right hours.
3. On a turn where the selection step kept none, her prompt has the "None
   shown" section, and she does not describe the `recall` tool's output as
   the step's.

Revert if the share in measure 1 is higher than the baseline after at least
15 calls, or if she asks at any time.
