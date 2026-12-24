# Orientation reads the whole message

Date: 2026-12-24. Status: Jill ACCEPTED 2026-12-24 20:47 UTC with
one change, made here (Claude's messages added to measure 2). Not built; waits
on Bruce. Level 3 in
`docs/jill-review-levels.md`: it changes a text that shapes her replies
(level 2), and that text is stored in `reasoning_trace.jsonl`, which enters
later prompts through "Recent reasoning" and the `recall` tool (one level
higher). So Bruce reads the diff before the restart. Bruce approved drafting it on 2026-12-24. Jill said the same
day that the limit should go, before seeing this text.

## The fault

Before each turn, one model call (the orientation) reads the incoming message
and tells Jill how to approach it. It is given only the first 800 characters
(`src/character_evaluator.py:391`) and is not told that the text was cut. The
limit dates from 2026-03-19.

Measured from `reasoning_trace.jsonl`:

- **Turns Jill starts herself** (concerns and scheduled items), 17 to 24
  December: 403 of 439 messages were longer than 800 characters (92%). In the
  hourly battery check, the cut removes the voltage range that counts as
  healthy and the conditions to flag. In the check-in, it removes the advice
  on what to say.
- **Bruce's messages**, since 1 October: 25 of 850 were longer than 800
  characters. On at least 10 of the 25, the orientation told Jill that his
  message was cut off when it had arrived whole (turns 5465, 9456, 9655, 9867,
  9875, 9937, 10604, 11104, 11590, 12124). On turn 12124 it advised her to ask him to finish
  a sentence he had finished.
- **Claude's messages**, since 1 October: 163 of 189 were longer than 800.
- **RSS sensor reports**, since 1 October: 630 of 811 were longer than 800.
- On turn 9655 Jill noted that the message was complete in spite of the
  orientation. No case was found where the cut changed what she did, but no
  search for one was made.

## The change

```diff
--- a/src/character_evaluator.py
+++ b/src/character_evaluator.py
@@ _llm_evaluate
-        content=content[:800],
+        content=content,
```

One test is added to `tests/test_character_evaluator.py`: a message longer than
800 characters, given to `evaluate()` with a stand-in for the model, reaches
the model's prompt with its last sentence present. It fails on the present code. No existing test covers this.

## Cost

The median cut message on her own turns gains about 2,700 characters, roughly
700 tokens, on one call per turn. The longest message since October was 53,043
characters, roughly 13,000 tokens; the main loop already reads such messages
whole. No new limit is proposed.

## Trial: 14 days from the restart

Measures, read by a person or a fresh reader, not by word search:

1. On messages over 800 characters, how often the orientation says that a whole
   message was cut off. Before: at least 10 of Bruce's 25. Expected: none.
2. On 40 turns with messages over 800 characters (25 she started herself, 5
   sensor reports, 10 from Claude), how often the orientation gives advice that contradicts the
   message's own instructions, against 40 drawn the same way from the week
   before the change. The reader is not told which turns are which.
3. The number of messages she sends unprompted per day, counted as in the
   desktop popup proposal, against about 18.
4. Failures of the orientation call, from `logs/character_launcher.log`, for
   messages over and under 800 characters. Failures because the model server
   was unreachable are left out.

Revert if measure 2 is worse by 8 or more turns out of 40, or if measure 4 shows
more than one failure caused by the length of the message, or if measure 3 moves
by more than half and reading the turns shows this change is the cause.

The desktop popup trial runs over the same days and also counts unprompted
messages. If that number moves, the turns have to be read to separate the two.

## Stored state

- **Snapshot**, with the agents stopped, immediately before the restart:
  `scenarios/jill_chat/Jill/`, `scenarios/jill_chat/resources/Jill/` and
  `scenarios/jill_chat/resources/Jill-notes/` (her own notes).
- **Rollback.** Restore the one line and restart. Orientations written during
  the trial stay in the trace and need no removal unless the contamination check
  finds harm. Restoring the snapshot instead would lose everything she stored
  since the restart.
- **Contamination check.** In the 40 turns of measure 2, the reader also notes
  any wrong orientation that a later turn repeats from "Recent reasoning".

## Not in this change

- **The companion model is cut to 1,500 characters in the same call.** What the
  orientation needs from it is a design question, held for the memory work.
- **Recent dialogue is cut to 1,200 characters in the same call, from the wrong
  end.** Five earlier messages are joined oldest first and the first 1,200
  characters are kept, so the newest are lost. On 298 of Bruce's 372 turns since
  1 December, none of the message just before his was included. Found while
  writing this; reported to Bruce, not yet decided. Jill thinks it the more damaging of the
  two and wants it handled as a separate proposal.
