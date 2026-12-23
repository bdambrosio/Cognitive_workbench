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
  When some are left out it says so: "conversation.txt: the last 50 of 212
  matches in the file are shown". When the output fills up before every file
  is searched, it names the files it did not search.
- A new optional argument, `oldest: true`, lists them from the start, for a
  question about the first time something came up.
- At the step limit the subagent gets one more model call that can only be an
  answer. It is told to say what it did not find, and to call something absent
  only from files a search covered completely. If that call fails, she gets
  the raw results as now. The code and research subagents already do this.
- The instruction for saying "I don't see that in memory" now applies only when
  the files that could hold the answer were searched.

A research worker that calls `recall` gets the same changes.

Not changed: the 10-step limit, the 50-match and 10,000-character limits, and
the order in which files are searched when no file is named. With no file
named, a file with many matches can still fill the output before later files
are searched. The result now names those files.

## Review

Fresh-context review, 2026-12-23: no crash and no wrong order. It found that
unsearched files were not named, that "newest" is wrong for files that are
overwritten, that the last-answer note allowed a false "absent", and that the
`oldest` argument was not tested through the tool. All are fixed.

## Live test (2026-12-23, after Jill's first acceptance)

Five calls from the trial period were run again on GLM-5.3-Flash with the old
and the new code, on the record as it stood when each was first asked. The new
code gave a usable answer to 5 of 5, the old code to 2 of 5. Calls that reached
the step limit: 3 of 5 in both. The change does not lower measure 1 by itself;
the gain is the last answer.

One new answer said that text was "not present in memory". The text was in
`reasoning_trace.jsonl`, which that call had not searched. Rule 4 of the
subagent's instructions now also says: "Name the files you searched. Text the
character wrote in a tool call is only in `reasoning_trace.jsonl`; search it
before saying such text is absent."

The same question, four runs with each wording: without the addition, 0 of 4
searched that file and all 4 said the text was not in the memory files. With it,
4 of 4 searched the file, 3 of 4 said the text is there, and 1 said its
searches there had not found it. Cost: 2 of 4 reached the step limit, against
0 of 4, and the runs took about a minute, against about half a minute. This is
one question on one model. The addition was tested but has not had a separate
review.

Jill, 2026-12-23 19:24 UTC: accepted the addition. She agrees with leaving the
revert condition unchanged.

Jill, 2026-12-23 19:00 UTC (`conversation.txt`, "Claude <- Jill"): accepted, no
changes. She ran the branch's tests, checked the trial numbers against the
traces and read the new `grep`. She notes one case neither order helps: a
question about the middle of a long record, where the pattern has to be
narrowed.

## Trial

14 days from the restart.

1. The share of calls that end at the step limit (`exit=max_iters`), given per
   model. The traces do not record the model; it is taken from the substrate
   line of the turn the call belongs to. The last answer does not change how such a call is counted.
2. Every call that ends at the limit is read: did the last answer state
   anything the search results do not support, or say something is absent that
   no search looked for?
3. Calls that ask about a first mention: did they use `oldest`?

Revert if, after at least 15 calls, the share in measure 1 is higher than 17
of 36, or higher than 9 of 32 on Qwen alone with at least 15 Qwen calls; if measure 2
finds two or more such answers; or if Jill or Bruce asks. If fewer than 5 calls end at the limit, measure 2 is reported as
not settled.

Rollback: revert the merge and restart. No snapshot is needed.
