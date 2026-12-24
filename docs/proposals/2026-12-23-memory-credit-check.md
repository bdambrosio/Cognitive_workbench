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
wrote that bear on it, then answers `keep`, `rewrite` (with the corrected text) or
`drop`. The result is what gets stored. Each rewrite or drop writes one
`credit_check` row to `memories.jsonl`, with the original text, the new text and
the quoted basis. If the call fails, or a memory gets no usable verdict, the
memory is stored as first written and a warning is logged.

The check runs only when the source is `User`. It does not run on turns of Claude,
Jack or Sentinel, or on sensor turns (see the results).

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
near-misses, expectation checks and fire outcomes. Memories were graded by readers
who were not told which version wrote them, one reader per memory.

First set: 57 of Bruce's turns, twice each. This set was used to choose between
the check, a quote field and thinking.

| | live | with check |
|---|---|---|
| memories | 147 | 140 |
| credited to Bruce, wrongly | 34 (23%) | 13 (9%) |
| correct and worth keeping | 78 | 84 |

Second set: 110 turns not used before, twice each, on this branch's code.

| | live | branch |
|---|---|---|
| Bruce's 84 turns: memories | 156 | 193 |
| credited to Bruce, wrongly | 52 (33%) | 39 (20%) |
| any error (wrong credit or false) | 65 (42%) | 57 (30%) |
| correct and worth keeping | 65 | 93 |
| unreadable replies, all turns | 10 of 220 | 1 of 220 |

- The drop in wrong credit on Bruce's turns is 5 to 21 points (95% interval).
- **One in five is still wrong.** The check reduces the fault; it does not
  remove it.
- The check sometimes does harm. It also ran on other agents' turns in this
  test. Of 72 changes on all turns, 28 turned a wrong credit into a correct
  memory or removed it, and 6 turned a correct memory into a wrong one. Many of
  the rest reworded a memory that was already correct.
- On 26 turns of Claude and Jack, wrong credits went from 5 to 7 of 126, so the
  check is left out there.
- It adds about 3 seconds after the reply on turns that produced memories.
- A rule in the memory prompt was tried first and had no effect (20% and 21%).
- Not tested on GLM. On the hosted scenario the check would also run on GLM.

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
- More memories are stored, partly because fewer replies are lost.

## Stored state

- **Snapshot.** Immediately before the restart, with the agents stopped, copy
  `scenarios/jill_chat/` folders `Jill/`, `Jack/`, `Sentinel/` and `resources/`.
- **Rollback.** Revert the merge and restart. Memories written meanwhile stay. The
  `credit_check` rows give the original text of each changed one, so a wrong
  rewrite can be retired by id and the original stored again by hand. Restoring
  the snapshot is the last resort, because it loses everything stored since.

## Trial

14 days from the restart. It overlaps the memory-step trial that ends 2027-01-06;
that trial's memory grading is reported separately for before and after this
restart.

1. 40 memories from Bruce's turns, or all if fewer, graded by two readers against
   the conversation: wrong credit, false, worth keeping.
2. Every `credit_check` row, or 40 at random if there are more: did the change
   make the memory better, worse or neither?
3. Unreadable replies logged, as a share of all memory-step replies.
4. Expectation checks on user concerns: how many violated, and for each, was the
   verdict right?
5. Contamination: for each memory graded wrong, whether it reached a later prompt
   (arrival recall, the recall tool, or this step's own list). It is retired when
   found.

Revert the check if wrong credit in item 1 is 25% or more, or if in item 2 the
changes that made a memory worse are at least half as many as those that made it
better. Revert the `EXPECT:` wording if more than a quarter of at least 8 violated
verdicts are wrong. Revert either if Jill or Bruce asks.

## Not in this change

The memories already stored wrongly (roughly 65 to 90 of about 500 since October,
estimated from the sample) are not touched. A clean-up would be a separate
proposal.
