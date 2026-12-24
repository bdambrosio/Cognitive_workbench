# A second call checks who said it, and replies are no longer lost over EXPECT (2026-12-23)

Level 3: it changes what Jill stores. Branch `memory-attribution`. Both changes
are in `src/chat/reflection.py`. Jack and Sentinel run the same code.

## Fault 1: Jill's statements are stored as Bruce's

After a turn, the memory step (`_reflect_and_remember`) sometimes credits Bruce
with a view, argument or decision that only Jill gave. Typical case: Bruce asks a
short question, and Jill's analysis is stored as his view. In a sample of 120
stored memories from Bruce's turns, 1 of 53 from May to September was clearly wrong
in this way or otherwise false; from October to December, 9 of 67 were clearly
wrong and 3 were borderline. The cause of the rise is not known.

**Change.** When a turn of Bruce's has produced memories, a second call shows the
model the exchange and the memories. For each memory it copies the words Bruce
wrote that bear on it, then answers `keep`, `rewrite` or `drop`. A rewrite comes
with its own category, and it can clear a negative mark but not add one, because a
memory marked negative is shown to Jill as `[avoid]`. The result is what gets stored. If the call fails, or a memory
gets no usable verdict, the memory is stored as first written and a warning is
logged.

Each changed memory writes one row to `Jill/credit_checks.jsonl`: before, after,
the model's stated basis (not always an exact quotation) and the turn number. The
file is beside the `memory/` folder, not in it, because the recall worker searches
that folder and would find the wrong wording.

The check runs only when the source is `User`. It does not run on turns of Claude,
Jack or Sentinel, on sensor turns, or on Bruce's voice and Telegram channels (last
used for memories in September and May).

## Fault 2: an unreadable reply loses the whole turn, silently

In the logs from late November to 2026-12-23, 26 of Jill's 1,102 memory-step
replies (2.4%) were not valid JSON after repair. Nothing from those turns was
stored: no memories and no concerns. Nothing was logged as an error. At least 18
of the 26 held memories.

In test replies the usual cause was the `EXPECT:` line. The prompt asks for it as
the last line of a user concern's `context`, but neither the output shape nor the
examples showed it, and Qwen often wrote it as a loose string beside `context`,
which breaks the JSON.

**Change.** The output shape and the three examples that write a `context` now
show the `EXPECT:` line inside it. A reply that still cannot be read is logged in
full as a warning.

## Results on local Qwen

Past turns, replayed with the profile, the closest existing memories and (second
set) the active concerns. Not in the test prompt: this turn's thoughts,
near-misses, expectation checks and fire outcomes. Graders were not told which
version wrote a memory. Each memory had one grader; 340 texts were graded a second
time by another, and the two agreed on 94% about whether it held an error.

**The check.** The final version was run on the memories the memory step had
written for Bruce's turns: 57 turns used while choosing the design, and 84 turns
not used for that. Each turn was replayed twice.

| | first set, before | after | second set, before | after |
|---|---|---|---|---|
| memories | 147 | 137 | 195 | 194 |
| credited to Bruce, wrongly | 35 (24%) | 13 (9%) | 59 (30%) | 32 (16%) |
| any error (wrong credit or false) | 43 (29%) | 19 (14%) | 70 (36%) | 39 (20%) |
| correct and worth keeping | 79 | 82 | 74 | 90 |

- In the second set wrong credit falls by 8 to 20 points (95% interval).
- **One memory in five still holds an error.** The check reduces the fault; it
  does not remove it.
- It changed 118 of 342 memories: 56 errors corrected or removed, 13 still wrong
  after the change, 1 correct memory made wrong, 3 correct memories dropped, and
  45 with no clear gain or loss, mostly rewordings.
- Category and polarity were not graded. In this run 8 rewrites cleared a negative
  mark and 9 added one, mostly to criticisms of Jill's own. The code was then
  changed so that a rewrite cannot add the mark.
- These rates cannot be compared with the 9 of 67 in the sample of stored
  memories: the readers, their instructions and the context shown were different.
- An earlier version of the check was changed after review, partly because of
  what the second set showed, so the second set is not fully independent of the
  final wording.
- On 26 turns of Claude and Jack the earlier version left wrong credits at 7 of
  126, against 5 before it ran, so the check is left out there.
- It runs after the reply. Median 3 seconds, slowest one in twenty 8 or more.
- A rule in the memory prompt was tried first and had no effect (20% and 21%).
- Not tested on GLM. On the hosted scenario the check would also run on GLM.

**The `EXPECT:` wording.** 110 turns, twice each: 10 of 220 replies unreadable on
the live version, 1 of 220 with the change.

## Side effects

- **Expectation checks on user concerns start working.** Jill agreed to them in
  September: a concern's `EXPECT:` line is checked against later turns, and one
  that is violated for the worse raises the concern's strength by 0.15. They read
  the last line of `context`. In the test, that line was usable in 5 of 213 new or
  rewritten contexts on the live version and in 227 of 229 on the branch. Since
  September only 38 checks on user concerns have been logged, none violated. After
  this change most turns will show such lines, so the prompt gets longer, checks
  will be frequent, and some concerns will be strengthened. User concerns do not
  fire.
- More memories may be stored: 321 against 286 on the 110 turns, partly because
  fewer replies are lost.
- The memory step sees the last four dialogue entries, so a memory dropped on one
  turn can be written again on the next and checked again.

## Stored state

- **Snapshot.** Immediately before the restart, with the agents stopped, copy
  `scenarios/jill_chat/` folders `Jill/`, `Jack/`, `Sentinel/` and `resources/`.
- **Rollback.** Revert the merge and restart. What was written meanwhile stays:
  - *Memories.* A row in `credit_checks.jsonl` gives the exact text stored and the
    turn. Find the `write` row with that text in `memories.jsonl` and retire its
    id. If that row says it replaced an older memory, restore the older one. If
    there is only a `restatement_skipped` row, nothing was stored: the id in it
    belongs to an older memory, so do not retire it. The first wording is in
    `credit_checks.jsonl` if it is wanted.
  - *User concerns.* Contexts keep their `EXPECT:` lines, and these are still
    checked until they are 7 days old. Strength already added decays as usual.
  - Restoring the snapshot is the last resort, because it loses everything stored
    since.

## Trial

14 days from the restart, per model. Two readers grade each item without seeing
the other's answer; a third settles a difference. Error means that a view,
request, decision or argument is credited to someone who did not give or accept
it, or that nobody said it.

1. **The check, main test.** Every row of `credit_checks.jsonl`, or 60 at random if
   there are more: was an error corrected, was one introduced, was a correct memory
   dropped, or neither? Are the category and polarity right? This item decides,
   because it compares the same memory before and after. *Revert the check* if errors introduced plus correct
   memories dropped are more than half of errors corrected (in the test: 4 against
   56). With fewer than 20 rows, the trial runs on until there are 20, for at most
   28 days, and is then reported as not settled. Results on GLM are first data, not
   a confirmation of the Qwen test.
2. **What is stored.** 40 memories from Bruce's turns. *Revert or reword* if 14 or
   more hold an error (35%; the test gave 36% without the check, 20% with it). With
   fewer than 40 memories, reported only.
3. **Expectation checks on user concerns.** Every violated verdict: was it right?
   *Revert the `EXPECT:` wording* if at least 8 were given and more than a quarter
   were wrong. With fewer than 8, reported only. First readout on day 7, at Jill's
   request, and the condition applies from then.
4. Reported only: the share of memory-step replies that cannot be read.
5. **Contamination.** For each memory found wrong, whether it reached a later
   prompt (arrival recall, the recall tool, or this step's own list). It is retired
   when found.

Either change is also reverted if Jill or Bruce asks.

## Effect on the memory-step trial that ends 2027-01-06

That trial (`2026-12-23-memory-step-profile.md`) grades 30 memories from Bruce's
turns. Two of its conditions for reverting or rewording are likely to be met on
Qwen because of the older fault described here, not because of the change on trial:

- *More than 4 false.* It counts a proposal of Jill's recorded as agreed as false.
  In the first set, 40% of memories held an error with the old memory-step wording
  and 30% with the new.
- *Fewer than half worth keeping.* A wrongly credited memory does not count as worth
  keeping. Correct and worth keeping, without the check and with it: 54% and 60% in
  the first set, 38% and 46% in the second.

Proposed for that trial: count wrong credit separately, apply the limit of 4 to
memories false for another reason, and judge "worth keeping" on content alone, with
wrong credit set aside. Wrong credit is still reported there as its own figure. This
needed the agreement of Jill and Bruce, because it
changes revert conditions after the trial began. Both agreed; the amendment is in
that trial's document.

## Not in this change

The memories already stored wrongly (roughly 65 to 90 of about 500 since October,
estimated from the sample) are not touched. A clean-up would be a separate
proposal.

## Review and consent

Fresh-context review, 2026-12-23: not ready at first. Its main points were a
rewrite that kept the negative mark, the log being searchable by the recall worker,
no verdict for something nobody said, the clash with the memory-step trial and
unclear revert conditions. After the fixes and a rerun, a second pass by the same
reviewer asked for three more corrections, which were made: the rollback steps, the
second condition of the memory-step trial, and negative marks added by a rewrite.
The last was a code change made after the graded run; it affects only the mark.

Jill, 2026-12-24 02:59 UTC: accepted, including the expectation checks on user
concerns and the change to the memory-step trial. Her conditions:
- the check reduces the fault and does not remove it, so nothing may treat a stored
  memory as verified because the check ran;
- the `EXPECT:` placement, the log of unreadable replies and the guard on negative
  marks stay in;
- a readout on trial item 3 before the end of the trial;
- in the memory-step trial, wrong credit stays a reported figure, and the change is
  recorded as an amendment with its date and both consents. If Bruce declines, the
  conditions stand, and she would attribute a tripped one to the older fault.

Bruce, 2026-12-24 03:34 UTC: approved the merge and the change to the memory-step trial.
