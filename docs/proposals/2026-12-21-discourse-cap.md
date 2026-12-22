# The size limit on the discourse state no longer removes every agreement

Written 2026-12-21. Level 3: it changes what is stored in the discourse
state, and that text is in her prompt (level 2, raised one level by rule 4).
Branch `discourse-cap`.

## Fault

The discourse state is the prompt section "Shared premises and standing
decisions". It has two lists, CURRENT AGREEMENTS and then KEY DECISIONS
MADE, and is limited to 10,000 characters. When it is over the limit,
`cap_discourse_state` removes entries from the top of the text. The
agreements are at the top, so every agreement is removed before any
decision. The decisions alone now fill the limit, so a new agreement is
usually removed in the same pass that wrote it.

Measured on Bruce's turns in `reasoning_trace.jsonl`, turns whose state held
no agreements:

| Month | Turns | No agreements |
|---|---|---|
| May to July | 687 | 0 |
| August (limit added 08-21) | 312 | 72 |
| September | 305 | 305 |
| October | 289 | 255 |
| November | 190 | 186 |
| December, to the 21st | 349 | 342 |

From 09-08 to 10-20 a second fault, since fixed, also emptied the state, so
those weeks do not measure this one alone.

A second effect: with no agreements to review, Qwen often writes UPDATE
lines for numbered items that do not exist. They are discarded. This
happened in 28 of the 37 logged update passes that contained an UPDATE.

## Change

Each entry removed is now the oldest entry of whichever list takes up more
characters at that point. At normal entry sizes neither list can empty the other; an
entry larger than the whole other list would still be removed. The limit, the
notice, the prompts and the parser are unchanged. The diff is one function
in `src/chat/chat_loop.py` and three tests. The first test fails on the
current code because no agreement survives.

## Replay

21 of Bruce's exchanges from 2026-12-18 and 12-19 were replayed in order on
local Qwen, starting from the state stored at the time. One run of each.

| | Current code | Changed code |
|---|---|---|
| Agreements in the state at the end | 1 | 18 |
| Decisions in the state at the end | 36 | 17 |
| UPDATE or REMOVE lines for items that do not exist | 1,479 | 0 |

1,326 of the 1,479 were the single line "REMOVE 2" repeated in one pass.

The 39 updates in the changed run were read: each kept to a subject already
in the agreements. That was judged from the new text, because the text being
replaced was not logged.

## Cost

- The decisions list keeps about half as many entries, so older decisions
  leave her prompt sooner. Examples she named: the run-prompts consent chain,
  the personal-threads adoption and the hosted-fallback terms.
- Jack and Sentinel run the same code, so their states are cut the same way.
- The two lists overlap: several items in the replay appear in both.

The alternative is to delete the agreements list, since it has been empty
for most of four months. That is simpler and keeps the longer decisions
list. It is not proposed first because the agreements hold standing facts
that some decisions only mention as events.

## Review

Fresh-context review, 2026-12-21, before this reached Jill. No blocking
defect. Fixed: the rollback left out the companion model and the snapshot
left out Jack; a stray line inside a list was treated as a new list; a
wrong date in a comment; no test showed that size is counted in characters.
Left, already on main: an agreement whose date stamp is missing or is not at
its end is split or dropped by the parser. 4 of 598 agreements since August
have that form.

The replay above was run before these fixes. Its saved states contain only
headers and entries, so the changed header rule does not affect them.

Jill, 2026-12-22 04:49 UTC (`conversation.txt`, "Claude <- Jill"): accepted.
She prefers the fix to deleting the agreements list. She asked that the
condition about a missing decision be written as an observation, not a
measurement; done below.

## Before the restart

- **Snapshot.** Copy `scenarios/jill_chat/` for Jill, Jack and Sentinel:
  each one's directory and its directory under `resources/`.
- **Rollback.** Revert the merge, stop Jill, and restore only the
  `chat:discourse_state:*` Notes and the `discourse_state_*.txt` files from
  the snapshot. Decisions recorded after the snapshot would be lost from
  this section. The companion model is written from this state, so companion
  text written during the trial can carry its effect. Restore
  `chat:companion_state:*` and `companion_state_*.txt` too if measure 3 finds
  wrong agreements; companion changes since the snapshot are then lost.

## Trial

7 days from the restart.

1. Bruce's turns whose state holds at least one agreement. Baseline for
   December: 7 of 349.
2. Update passes with an UPDATE or REMOVE for an item that does not exist.
   Baseline: 28 of 37.
3. Contamination check, days 3 and 7: every agreement in the User state is
   read against the conversation.

Revert on a measurement if, after at least 20 of Bruce's turns, fewer than
half hold an agreement; or if more than 1 in 10 agreements read in measure 3
is wrong.

Revert on an observation, which no log measures, if Jill or Bruce notices
that she acted wrongly because a removed decision was missing. The state
records only how many entries were removed, not which. She can also ask for
the revert at any time.
