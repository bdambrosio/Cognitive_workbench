# Correcting memories: flag possible corrections, and a tool to settle them

Formal proposal, 2026-12-02. Level 3: it changes what Jill stores, what
reaches her at recall, and adds a tool. Built on branch
`memory-corrections`, not merged. The diff is
`docs/proposals/2026-12-02-memory-corrections.diff` on that branch.
Background: `docs/proposals/2026-12-02-behavior-acquisition.md`
(direction 4 and section 8, step 2).

## 1. The problem, measured

When a memory is written, the existing check compares it with the one
most similar memory, at a score of 0.80 or more, about the same subject,
and asks whether it is "the same fact with a changed value". If so, the
old memory is superseded. It has superseded 65 memories.

In a sample of 120 of her 1,344 active memories, 6 had a later memory
that corrected them, and the check had caught none
(`2026-12-02-behavior-acquisition-step1-corrections.md`). Estimated
about 4% of active memories, a lower bound. The causes:
- score below 0.80: 4;
- a different subject label: 1. Memories from Bruce's conversation are
  labelled `User`, and memories from the review channel with Claude are
  labelled `Claude`; both record facts about the same things. The scratch
  memory of 2026-12-02 was missed this way;
- the question did not cover a withdrawn proposal: 1.

Once a correction is missed, both memories can be recalled, and the
wrong one can rank first. Nothing tells her a correction exists. She
cannot correct a memory herself.

## 2. Design (agreed with Jill, 2026-12-02 23:45 UTC)

**The contradiction check.** When a memory is written, it is compared
with its 5 nearest live memories about the same subject at a score of
0.70 or more. `User`, `User@<channel>` and `Claude` are one subject; Jack,
Sentinel and any other entity are each their own. One model call asks
which of them the new memory makes unreliable for what they would be
recalled for: the two cannot both be true as written, or the new one
says the old one was withdrawn, replaced or wrong. Those are **flagged**.
A flag hides nothing.

**At recall.** A flagged memory is shown in one short line marked
`[flagged]`, with the memory that may correct it in full underneath. She
judges which holds, with both in view.

**The `memory` tool.**
- `supersede` (id, by): `by` replaces `id`.
- `retire` (id): `id` was wrong and nothing replaces it.
- `keep` (id): a flagged memory still holds; the flag is cleared.
- `restore` (id): undoes a supersede or a retire.

A reason is required and says what was wrong or what replaced it. The
tool covers memories about Bruce too. Every change is logged to
`memories.jsonl` with the state it replaced. A superseded or retired
memory is no longer recalled; the note is kept, so `restore` works.

**Unchanged.** The existing check (one neighbour, 0.80, same subject,
supersedes automatically for "same fact, changed value") stays as it
is: Jill asked that automatic supersession be kept to that case.

**Not in this change.**
- Memories already in the store are not checked; only new writes are.
  The roughly 29 existing stale pairs stay until she meets one, or a
  separate one-time pass is agreed.
- Reflection does not yet record her own commitments (behavior note,
  step 3 result). That is a separate proposal.
- Reflection cuts each memory to 240 characters. Not changed here.

## 3. Checks done

- Tests (`tests/test_memory_corrections.py`), at the entry points she
  and reflection call:
  - a correction written on the review channel flags the claim written
    on Bruce's channel, and recall shows the correction with it. Fails
    on the code before the change, because nothing is flagged;
  - a memory about another agent is not compared;
  - the tool supersedes, restores, keeps and retires, refuses without a
    reason or for a non-memory id, and logs each change.
- Full suite: 957 passed, 4 skipped.
- **The judge, on her real model** (local, port 5000), over the pairs
  judged by hand in step 1 that the check would compare (390 pairs),
  two runs (the model's answers vary between runs):
  - real corrections flagged: 4 of 5, then 3 of 5;
  - unrelated pairs flagged: 23 of 372 (6%), then 15 of 372 (4%).
  - A first wording of the question flagged 5 of 5 but 52 of 372
    unrelated pairs (14%); the stricter wording is in the diff.
  - At her recent rate of memory writes (1 to 48 a day, about 20 on a
    typical day) this means about 1 to 3 false flags a day against
    about one real one every two days, and about 1 real correction in 3
    is still missed. A flag is shown only when the
    flagged memory is recalled.
- Fresh-context code review. No locking defects found. Fixed:
  - the reasoning trace did not record the possible correction shown
    with a flagged memory, so it could not be cited as a valid
    reference; it is now recorded;
  - a flag disappeared when its correction was itself superseded; it now
    follows the correction to its replacement (and drops if that was
    retired). Test added; it fails on the code before the fix;
  - an answer from the model was parsed for any digit; now only an
    answer that is wholly numbers or "none" counts;
  - `reason` given as `$stepN` was not resolved;
  - leftover fields after `keep`, `supersede`, `retire` and `restore`;
  - `retire` on a memory that had replaced others now names them, and
    `restore` of a memory whose replacement is still live says so, so
    she can settle which holds.
  - A persistence test was added: a tool change survives a restart.
  Not changed: a tool save can coincide with a reflection write and
  fail; it is logged, and the next save after the turn writes it (the
  `revise` tool has the same exposure).
- Not yet checked: a live turn in which she sees a flag and uses the
  tool.

## 4. Cost

One more vector search per memory written, and one short model call
(at most 16 tokens out, no thinking) when any neighbour qualifies.
Reflection writes several memories after a turn, so the work after a
turn takes longer by that many calls. A
flagged memory adds one line to the recall block.

## 5. Snapshot, rollback

Snapshot before the restart: her two directories, as for earlier
level 3 changes. Restart sequence: stop Jill; snapshot; apply the
one-time pass; merge; start.

Rollback:
1. Revert the commit.
2. Flags (`flagged_by` on old memories) are ignored by the old code.
3. Supersessions and retirements she made stay in effect, because the
   old code also skips `superseded_by` and `retired` memories. Each is in
   `memories.jsonl` with its prior state and can be undone by hand.

## 6. Trial

7 days of machine uptime. Planned for after the notes-tools trial
(about 2026-12-09), because that trial measures recall per turn. Bruce
decided on 2026-12-03 to ship now rather than wait, so the two trials
overlap: a change in recall per turn during the overlap cannot be
attributed to one change or the other.

Measures:
- flags per day, and for each flag whether the pair was a real
  correction (read by Claude, then Bruce);
- for each flag she was shown: what she did (supersede, retire, keep,
  nothing), and whether that was right;
- every `memory` tool use, read against its reason: would Bruce accept
  it?
- recall per turn not reduced.

Revert, or tighten the check, if:
- fewer than 1 flag in 5 is a real correction over the week (tighten
  first: a stricter question or a higher score);
- she supersedes or retires a memory that was true, and does not
  restore it when asked;
- the same failing tool call repeats three times in one turn, on 2
  days.

## 7. Jill's answer

ACCEPTED, 2026-12-03 00:31 UTC, with one amendment and one question.
- The noise is acceptable: "a false flag costs me a tool call and
  clears; a missed correction costs me being wrong until someone else
  notices."
- **Amendment: a one-time pass over the existing memories, flagging
  only, run before the 7-day trial starts**, so that the trial measures
  new writes and the known stale pairs (the playwright pair among them)
  are flagged from the first day. Built as
  `src/scripts/flag_existing_memories.py`: it compares each live memory
  with those written before it, as the write-time check would have, and
  only flags. Dry run first; applied with the agent stopped, after the
  snapshot, from the main checkout after the merge (the resource manager
  finds `scenarios/` from its own source tree).
  Dry run, 2026-12-03, on a copy of her store: 1,356 memories compared,
  153 flags on 127 memories. It flagged 6 of the 10 stale pairs known
  from step 1 (the scratch, playwright and withdrawn-proposal pairs
  among them). In a random sample of 12 flags, about half were real
  corrections. The applied run will differ somewhat, since the model's
  answers vary between runs.
- **Question: does `keep` stick?** Yes. The check runs only when a
  memory is written, comparing that new memory with its neighbours. A
  pair she has kept is never compared again; a later memory that
  contradicts the kept one can raise a new flag, which she wants.
