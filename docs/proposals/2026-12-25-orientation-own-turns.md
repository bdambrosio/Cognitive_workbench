# Orientation is told the truth about turns Jill starts herself

Date: 2026-12-25. Status: Jill ACCEPTED 2026-12-25 18:51 UTC; her
two conditions are met (the test fails on the present code; Bruce decided to leave
out the last exchange). Built in 606843a5; Bruce asked for the merge. Level 3 in
`docs/jill-review-levels.md`: the orientation shapes what she does, and it is
stored in `reasoning_trace.jsonl`, which enters later prompts. Bruce asked on
2026-12-25 for a proposal on turns Jill starts herself. Bruce's request was to
show her the last exchange with them on those turns. The tests below led to a
different and smaller change.

## The fault

Before every turn, one model call writes an orientation: how it reads the input,
and advice on how to act. The code tells that call the agent's state is
"chat-only (no autonomous activity)" (`src/chat/prompts.py:165`). The text dates
from before Jill could start turns herself. On a turn started by a scheduled
item, one of her concerns, or a finished dispatch, it is false.

The orientation then sometimes tells her that she cannot act: for example, that
the autonomy gate is closed, so a battery check Bruce scheduled should not run.
A word search found this state mentioned in 43 of the 804 orientations on her
own turns since 11 December. It counts mentions, not errors. In the four of these
whose later steps were read, three did the work anyway and one stayed silent for
other reasons as well. So the bad advice is established; harm to what she did is
not.

## The change

```diff
--- a/src/chat/prompts.py
+++ b/src/chat/prompts.py
@@ _orientation_summary
-                activity_state='chat-only (no autonomous activity)',
+                activity_state=(
+                    'the agent started this turn itself; nobody has just '
+                    'spoken to it. It can act and call tools on this turn.'
+                    if source == self.character_name
+                    else 'chat-only (no autonomous activity)'),
```

Turns started by a message are unchanged. One test is added to
`tests/test_orientation_dialogue.py`: on a turn whose source is Jill, the
orientation model's prompt does not say there is no autonomous activity. It
fails on the present code. Jack's own turns change too. Sentinel's orientation is
switched off. Reports from sensors keep the old text.

## What the tests showed

24 of her own turns since 18 December: 12 drawn at random from those within 30
minutes of Bruce's last message, and 12 from the rest. Each was run once on her local model, with her active
concerns, in three versions. Two Claude readers graded them without knowing which
was which, and were told that her tools were available. Counts are turns, reader 1
/ reader 2:

| | now | state corrected | state corrected, and last exchange shown |
|---|---|---|---|
| harmful advice | 6 / 6 | 3 / 3 | 3 / 2 |
| bad (harmful advice, or a reading that is vague or wrong) | 8 / 8 | 4 / 5 | 4 / 4 |

An earlier test on 24 other turns compared only "now" with "last exchange shown",
leaving the false state in both. Harmful advice was 6 / 5 against 4 / 2. The
readers traced 4 of 6 and 3 of 5 of the harmful cases in "now" to the false
state, and 2 of 4 and 2 of 2 in the other version.

**What this supports.** The false state causes some harmful advice, and with it
corrected no orientation in any run said that she could not act. The table does
not show that the correction halves harmful advice: in that test only one of the
six harmful cases under "now" was traced to the false state, so most of the
difference may be variation between runs. The reason for the change is that the
text is false and sometimes leads to wrong advice, not the size of the gain.
Showing the last exchange as well gave no gain that this test can detect, so it is
left out.

**Limits.** The samples are small. Both readers are Claude and may share errors.
Her concerns about Bruce were left out of the runs. The graded wording was
slightly different: it said a scheduled item or concern had come due, which is
false after a finished dispatch. The wording above was run on the same 24 turns,
one of them after a dispatch. I read those results; they were not graded blind.

## Trial: 14 days from the restart

**Changed 2026-12-25:** Bruce decided to start this at the restart that day, together
with the other two changes of the same date, and to end the two orientation trials of
2026-12-24 early. The start condition below no longer applies.

**Start.** After both orientation trials that began on 2026-12-24 have ended
(2027-01-07) and been decided. One of them grades 25 turns Jill starts herself,
which this change would alter, and a revert of either would change the baseline.

At the end, 40 of her own turns from the trial are drawn at random. Both versions
are run on each, on the same model, with the active concerns from the trace. Two
readers grade them blind with the rubric used here
(`scratch/claude_orient_20261225/RUBRIC.md`, not in git), with three fields
added: whether the version says or implies that she cannot act; whether it urges
an action the turn's own procedure does not allow; and whether a later turn
repeats an error of the live orientation from "Recent reasoning".

Revert if any of these holds:
- by both readers, the new version has more bad turns than the old;
- by both readers, the new version says on any turn that she cannot act when she
  could;
- by both readers, on two or more turns the new version urged an action that the
  turn's own procedure did not allow, and the old version did not;
- two or more later turns repeat an error traced to the new text.

Bruce can ask for a revert at any time.

## Stored state

- **Snapshot**, with the agents stopped, immediately before the restart:
  `scenarios/jill_chat/Jill/`, `scenarios/jill_chat/resources/Jill/` and
  `scenarios/jill_chat/resources/Jill-notes/`, and the same for Jack.
- **Rollback.** Restore the line and restart. Orientations written during the
  trial stay in the trace unless the check finds harm. Restoring the snapshot
  instead would lose everything stored since the restart.

## Not in this change

- On her own turns the recent dialogue is still two of her own "(no reply)"
  entries. In the 24 turns run with the final wording, two orientations read them
  as Bruce not answering, and one advised against raising a matter with them for
  that reason. This remains open.
- The first 1,500 characters of the companion model. On 24 of Bruce's turns,
  showing the whole model gave no fewer bad turns (5 / 5 against 5 / 4), and four
  chosen sections gave slightly more (6 / 5). No change is proposed. This result is
  provisional: the sections that should be fresh are often copied forward, so the
  test showed mostly stale text. It is to be repeated once that is fixed.
