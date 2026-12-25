# The memory step keeps what a fact means to the person (2026-12-25)

Status: Jill ACCEPTED the change 2026-12-25 23:39 UTC, on the described design and
the figures; she could not read the branch. Bruce asked for it to be merged and
started at the next restart, not after 2027-01-08. The sections up to "Risks"
describe the first test and the plan at that time.
Level 3: it changes what Jill stores.

## Problem

The memory step is told to skip "Pleasantries, mood, conversational tone
(companion handles these)". The companion model's state-of-mind section covers
only the present moment and is written afresh when the person speaks. Its slower
sections and the user concerns hold some of what matters to the person, in one or
two sentences each. So a feeling stated about one lasting fact has no dependable
place. In the test below, the present wording lost more than half of them.

## Change

Two edits to `_REFLECT_SYS` in `src/chat/reflection.py`, as tested. The final
text will differ (see "Before it is built") and is tested again.

Added under CAPTURE, after "Personal facts":

> - What a fact means to {entity}: how {entity} felt about it, or why it
>   matters to {entity}, when {entity} said so. Put it in the same memory as
>   the fact, using {entity}'s own words where they are short. Record only what
>   {entity} said, never a feeling you infer. → the category of the fact

The first SKIP line becomes:

> - Pleasantries, conversational tone, and a passing mood that is not about a
>   lasting fact.

## Offline test

42 past conversations with Bruce (159 turns), replayed on the local model with
the present and the new wording, two runs each, who-said-it check on for both.
The wording was fixed before any result was seen. Two readers per conversation
graded without knowing which wording produced what. They judged 155 facts
listed on 12-24 by two earlier readers; the two lists overlap, so there are
about 77 distinct facts. All readers were Claude models, not Bruce.

| Average of both runs and both readers | Now | New |
|---|---|---|
| Facts fully kept | 34% | 47% |
| Facts kept at least in part | 54% | 65% |
| Stated feeling or reason kept, where there was one | 42% (runs: 41%, 43%) | 53% (runs: 59%, 47%) |
| Memories wrong, of those that could be checked | 20% | 14% (runs: 19%, 9%) |
| Memories with an invented feeling, same base | 2% | 1% |
| Memories written per run | 141, 144 | 126, 131 |

- Fully kept facts: +13 points, 95% range +5 to +23, resampling conversations.
- The feeling itself: +11 points, 95% range -4 to +29. This is the purpose of
  the change, and the test does not establish it.
- Both new runs beat both present runs on fully kept facts. On feelings, the
  second new run is only slightly ahead of the present wording.
- Kept at least in part: +11 points, range -1 to +25. Wrong memories: -6 points,
  range -14 to +1, almost all from one run. Read this as "not shown to rise".
- Personal facts alone (about 20 distinct facts with a stated feeling or reason):
  kept about 41% now, 49% new.
- A reviewer read 26 new memories that hold a feeling or reason: 23 state what
  Bruce said, 1 is wrong, 2 hold no feeling. Most are opinions and reasons about
  tools and models, not personal feelings.

## Limits

- Half the stated feelings are still lost.
- The replay shows two exchanges and leaves out her concerns, thoughts and
  expectation checks, which the live step includes.
- 72 of 542 memories rest on turns the readers were not shown. They are left out
  of the error rows (45 from the present wording, 27 from the new).
- Unreadable replies, which lose the whole turn: 5 of 318 now, 12 of 318 new. On
  a repeat of the 16 affected turns, 0 of 80 and 3 of 80. In the three captured
  cases an item in the list of the person's current topics was not closed, a
  fault that exists today. The new wording may make it more frequent. The table
  above includes these losses.
- Why fewer memories hold more facts was not studied.
- The replay has no save-time repeat check. Live, a memory that adds a feeling to
  a fact already held could be discarded as a repeat.
- The two readers are the same model family and agree on 95-97% of verdicts, so
  they count as little more than one.
- Effects on concerns, written by the same call, were not measured.

## Before it is built

1. **Only on Bruce's own turns.** As tested, the rule applies to whoever is
   speaking. On another agent's turn it would store that agent's feelings, and
   sensor turns are credited to Bruce. The who-said-it check does not run there.
   The added text goes in only when the source is `User`.
2. **An unreadable reply is asked for once more** instead of losing the turn.
3. **Clearer wording:** a newly stated feeling about a fact already held counts as
   a refinement; a lasting feeling with no separate fact may be stored alone; the
   fact comes before the quotation when 300 characters are not enough; the
   category is the one the memory would have had anyway.
4. The who-said-it check is told that a feeling counts as something credited.
5. The same replay and blind grading, on the final text. **Drop the proposal if
   stated feelings kept are not clearly above the present wording.**
6. The diff, a check of what later prompts would show, the snapshot folders and
   what a restore would lose, as `docs/jill-review-levels.md` requires.

## Risks

- **Invented feelings.** Not seen to rise in the test.
- **More private content in memories.** Feelings about health, family and money
  would be stored more often. Recall does not filter by who is speaking, so they
  can come up on turns with other agents.
- **Shared code.** Jack, Sentinel, the hosted Jill and other chat scenarios run
  the same prompt. The hosted model was not tested.

## Trial: 14 days from the restart (about 275 turns, 185 memories expected)

- The local model grades, on a random sample of Bruce's turns, whether stated
  feelings were kept. Claude sees totals only. (Changed 2026-12-25; was two
  readers of every memory.)
- Bruce marks ten memories that hold a feeling: right, wrong, or right but
  unwelcome.
- **Revert if** stated feelings kept are below 50%, or invented feelings pass 5%
  of memories, or wrong memories pass 20%, or more than 2% of Bruce's turns are
  still lost to unreadable replies after the second request, or Bruce marks three
  or more of the ten as unwelcome.

Rollback: revert the commit, and retire by hand any memory marked wrong or
unwelcome; a revert does not remove what was stored.

## Jill's answer

She wants the feelings kept. She accepts that personal ones may surface on turns
with others, and says she will use them as context and not raise them there. If
that proves fragile, she suggests filtering recall by who is speaking, not
storing less. She asked that the refinement rule be in the text that is tested,
and would rather a long quotation be cut than reworded. That last point is not
adopted: a cut quotation can lose or reverse what was meant.

## Second test, 2026-12-25: main criterion met, two criteria open

Final wording, 73 conversations not used in the first test (323 turns), two runs
of each wording. The criteria were written before the runs. Facts were listed
before any test memory existed. The local model graded what was kept, without
seeing which wording it was grading; on a sample of the first test it agreed with
an earlier reader on 94-95% of these judgements.

| | Now | Final | Difference, 95% range |
|---|---|---|---|
| Stated feelings and reasons kept (74) | 34% | 55% | +20 points, +9 to +31 |
| Personal facts only (30) | 25% | 55% | +30 points, +12 to +47 |
| Facts fully kept (137) | 45% | 52% | +7 points, -1 to +16 |
| Unreadable replies, of 646 | 13 | 4, none after the second request | |

- Criterion 1 (feelings and reasons clearly above now): met. By run: now 31% and
  38%, final 62% and 47%.
- Criterion 4 (facts fully kept not lower): met.
- Criteria 2 and 3 (invented feelings, wrong memories): **not settled.** Three
  models tried as graders each missed about half of the clearly wrong memories.
  Bruce marked 20 sampled memories, half of them holding a feeling or reason: 15
  right, 1 right but unwelcome, 4 could not tell, none wrong, none with an
  invented feeling. That rules out only a large problem.
- One change from the plan: the grading was moved from Claude readers to the local
  model, for privacy. One item was removed from the fact list before grading, for
  the same reason.

