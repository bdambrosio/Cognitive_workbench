# Orientation reads the last exchange

Date: 2026-12-24. Status: Jill ACCEPTED 2026-12-24 21:54 UTC
with one change, made here (turns from other speakers added to measure 1). Not
built; waits on Bruce. Level 3 in
`docs/jill-review-levels.md`, for the same reason as
`2026-12-24-orientation-whole-message.md`: the orientation shapes her replies,
and it is stored in `reasoning_trace.jsonl`, which enters later prompts. Bruce
asked for this proposal on 2026-12-24.

## The fault

The orientation call is meant to see recent dialogue. The code joins the last
five messages with that speaker, oldest first, and keeps the first 1,200
characters (`src/chat/prompts.py:130-131`, `src/character_evaluator.py:392`).
So the newest messages are the ones lost.

Since 1 December, none of the message just before the new one was included on
about 300 of Bruce's 377 turns, 62 of Claude's 75, 13 of Jack's 22, and 321 of
529 sensor reports. (The store keeps the last 50 messages over all speakers. On
12 of Claude's turns and 8 of Jack's nothing earlier was left in it, and this
change cannot help there.)

## The change

Give it the last two messages before the new one, whole. Often that is one from
each side. On 131 of Bruce's 377 turns both are Jill's, because she had spoken
again without a reply; and on 77 at least the last three are hers, so a message
he is answering can still fall outside the two.

```diff
--- a/src/chat/prompts.py
+++ b/src/chat/prompts.py
@@ _orientation_summary
-            recent = self._build_dialog(source, limit=6)
+            # The new message is the last of the three and is dropped below.
+            recent = self._build_dialog(source, limit=3)

--- a/src/character_evaluator.py
+++ b/src/character_evaluator.py
@@ _llm_evaluate
-        recent_context=(recent_context or "(none)")[:1200],
+        recent_context=recent_context or "(none)",
```

One test is added, at the level of a turn: with a long earlier dialogue, the
orientation model's prompt contains the end of the message just before the new
one, and does not contain a message from three back. It fails on the present
code.

On turns Jill starts herself this changes nothing useful: the dialogue there is
only her own "(no reply)" entries.

## What a test showed

27 of Bruce's December turns where the last message had been lost: 24 drawn at
random, and 3 from the exchange on 24 December that led to this proposal. Each
was run once on her local model with three versions of the recent dialogue. Two
Claude readers graded the results without knowing which was which. Counts are
turns, reader 1 / reader 2:

| | now | last exchange | last five, whole |
|---|---|---|---|
| read the message rightly | 17 / 16 | 22 / 21 | 23 / 22 |
| gave harmful advice | 7 / 7 | 1 / 1 | 4 / 4 |
| judged the best of the three | 9 / 10 | 11 / 10 | 6 / 7 |

The median time was the same, about 9 seconds with six calls at once.

The last exchange is proposed because it reads the message about as well as five
whole messages, gives harmful advice less often, and is shorter (median 1,200 characters against
4,000 on these turns).

**Limits.** The sample is small. Both readers are Claude and agree closely, so
their errors may be shared. Active concerns were left out of the test. In one
case both readers preferred the present version and called the advice from both
others harmful.
On the turn that prompted this (a short answer about where the paper is kept),
no version recognised that Bruce was answering Jill's question. The
change makes this kind of mistake less common. It does not end it.

## Trial: 14 days from the restart

**Start.** The whole-message change has been live since 2026-12-24 13:25 PST.
This one waits until Bruce has seen the orientations of the first four long
turns Jill started herself under that change, and says to go on.

**Keeping the two trials apart.** This trial compares two versions on the same
turn, so the other change is the same on both sides. In the whole-message trial,
the 25 turns Jill starts herself are not affected by this change; its sensor and
Claude turns are drawn from before this restart.

1. At the end, 35 trial turns are drawn at random, 30 of Bruce's and 5 from
   sensors or Claude, from those where the old code would have lost the previous
   message. Both versions are run on
   each, on the same model, with the active concerns from the trace. Two readers
   grade both without knowing which is which. For each version they record:
   - reading: *right*; *vague* (not wrong, but misses what the message answers
     or refers to, where that matters); or *wrong*;
   - advice: *good*, *neutral* or *harmful* (following it would make the reply
     worse: off the point, stale, or already dealt with).
2. Failures of the orientation call, from `logs/character_launcher.log`, matched
   by time to the turn, leaving out times when the model server was unreachable.
   A failure counts as caused by length if the last two messages exceed 10,000
   characters and the same call succeeds with them cut to 1,200.
3. Contamination: in the same 35 turns, the readers note any wrong orientation
   that a later turn repeats from "Recent reasoning".

A turn is *bad* for a version if its reading is vague or wrong, or its advice is
harmful. Revert if any of these holds:
- by both readers, the new version has as many bad turns as the old, or more;
- measure 2 shows more than one failure caused by length;
- measure 3 finds two or more cases traced to the new version.

Bruce can ask for a revert at any time if her replies get worse.

## Stored state

- **Snapshot**, with the agents stopped, immediately before the restart:
  `scenarios/jill_chat/Jill/`, `scenarios/jill_chat/resources/Jill/` and
  `scenarios/jill_chat/resources/Jill-notes/`. Jack's orientation changes too,
  so his two directories are copied as well.
- **Rollback.** Restore the two lines and restart. Orientations written during
  the trial stay in the trace unless the contamination check finds harm.
  Restoring the snapshot instead would lose everything stored since the restart.

## Not in this change

On turns Jill starts herself, the recent dialogue is a list of her own
"(no reply)" entries. That can mislead: on turn 12146, during a conversation with
Bruce, the orientation read five of them as a sign that he was not there. This
change leaves two of them. Showing her last exchange with Bruce instead would be
a separate proposal.

The companion model cut to 1,500 characters in the same call, and the companion
model being copied forward unchanged. Both belong to the memory work.
