# The `recall` tool shows the newest matches first and always answers (2026-12-23)

Level 3: it changes one of Jill's tools. It writes nothing to her stored
state. Branch `recall-grep`.

## Fault

In the trial of the previous change to this tool (12-08 to 12-22), 17 of 36
`recall` calls used all 10 steps without answering. The baseline was 11 of 38.
By model: Qwen 4 of 15 (9 of 32 before), NemoChonk 10 of 16 on 12-18, GLM 2 of
4, not recorded 1 of 1. So the rise came mostly from one model, and the
previous change did not lower the rate on Qwen.

Two causes in the code:

1. **`grep` returns the oldest matches.** It stops at 50 matches or 10,000
   characters, counting from the start of the file. `conversation.txt` starts
   in May. A search for something said this week shows hits from May and does
   not say how many later ones it left out. Calls that ran out of steps made
   6.0 searches on average; calls that answered made 2.5.
2. **Nothing asks for an answer when the steps run out.** Jill gets the raw
   search results, each cut to 600 characters. She then often calls `recall`
   again with the same question (five times in turn 11562 on 12-18).

## Change

- `grep` lists the matches in each file from the end of the file backwards.
  When some are left out it says so: "conversation.txt: the newest 50 of 212
  matches are shown".
- A new optional argument, `oldest: true`, lists them from the start, for a
  question about the first time something came up.
- At the step limit the subagent gets one more model call that can only be an
  answer. It is told to say what it did not find. If that call fails, she gets
  the raw results as now. The code and research subagents already do this.

Not changed: the 10-step limit, the 50-match and 10,000-character limits, and
the order in which files are searched when no file is named. With no file
named, a file with many matches can still fill the output before later files
are searched.

## Trial

14 days from the restart.

1. The share of calls that end at the step limit (`exit=max_iters`), given per
   model. The last answer does not change how such a call is counted.
2. Every call that ends at the limit is read: did the last answer state
   anything the search results do not support, or say something is absent that
   no search looked for?
3. Calls that ask about a first mention: did they use `oldest`?

Revert if, after at least 15 calls, the share in measure 1 is higher than 47%,
or higher than 28% on Qwen alone with at least 15 Qwen calls; if measure 2
finds two or more such answers; or if Jill or Bruce asks.

Rollback: revert the merge and restart. No snapshot is needed.
