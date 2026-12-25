# The companion model's current-state sections are written afresh

Date: 2026-12-25. Status: Jill ACCEPTED 2026-12-25 19:21 UTC.
Bruce asked for it to be built and merged the same day. Level 3 in
`docs/jill-review-levels.md`: companion machinery is level 2, and the companion
model is stored state, which raises it one level. Bruce asked for this on 2026-12-25.

## The fault

After each of a person's turns, a model rewrites Jill's companion model of them.
The template says two sections, STATE OF MIND and HOW TO BE USEFUL RIGHT NOW, are
"rewritten from the segment every time". They usually are not. On 30 of Bruce's
turns from 2026-12-24 21:32 UTC, STATE OF MIND was word for word the same as
before on 25. One description of a passing state, with one small change of
wording, stood for 16 turns, about 15 hours, into a conversation it did not fit. This text is in every reply prompt, and
the orientation is told to use it.

## The cause

The update is shown the full previous model, including the text it is meant to
replace, and repeats it. 24 real updates were run again on her local model:

| copied word for word, of 24 | as now | the two sections not shown |
|---|---|---|
| STATE OF MIND | 11 | 0 |
| HOW TO BE USEFUL RIGHT NOW | 13 | 0 |

## The change

The update still sees the headings, with a placeholder where the old text was.
Every other section is shown as before.

```diff
--- a/src/discourse.py
+++ b/src/discourse.py
@@ -508,6 +508,35 @@
 End your response with:
 </end>
 """
+
+
+# Sections that describe the person as they are now. Shown the previous text,
+# the model repeated it word for word on most turns, so it is shown this
+# placeholder instead. The heading stays: without it, some replies put heading
+# and text on one line, which the section reader cannot parse.
+_COMPANION_HEADINGS = (
+    'CURRENT CHAPTER', 'STATE OF MIND', 'WHAT MATTERS TO THEM',
+    'HOW THEY THINK & WORK', 'RELIABILITY', 'SHARED GROUND',
+    'ON THEIR MIND', 'HOW TO BE USEFUL RIGHT NOW', 'OBSERVED DEFAULTS')
+_REWRITTEN_SECTIONS = ('STATE OF MIND', 'HOW TO BE USEFUL RIGHT NOW')
+_NOT_SHOWN = '[not shown: write this section from the conversation segment]'
+
+
+def _hide_rewritten_sections(model: str) -> str:
+    """`model` with the body of each rewritten section replaced."""
+    out, hiding = [], False
+    for line in str(model or '').splitlines():
+        head = line.strip()
+        if head.endswith(':') and head[:-1] in _COMPANION_HEADINGS:
+            hiding = head[:-1] in _REWRITTEN_SECTIONS
+            out.append(line)
+            if hiding:
+                out.extend([_NOT_SHOWN, ''])
+        elif not hiding:
+            out.append(line)
+    return '\n'.join(out)
+
+
 def _prepend_narrator_stance(prompt: str, narrator_persona: str,
                               narrator_self_model: str = "") -> str:
     """Prepend a stance block to a reflection prompt when a narrator persona
@@ -1109,7 +1138,8 @@
         bindings = {
             'conversation_turns': segment,
             'current_discourse_state': discourse_state,
-            'previous_companion_model': previous_companion_state,
+            'previous_companion_model': _hide_rewritten_sections(
+                previous_companion_state),
             'other_person_name': character_name,
             'start_turn': start,
             'end_turn': end
```

Simply leaving the sections out was tried first. On 7 of 24 updates the reply then
had at least one heading her code could not read. With the placeholder there were
none (the present code had 1 of 24), and the placeholder was never copied into
the result. If a heading is not alone on its line, that section's old text stays
visible, as now.

Two tests are added, at the level of the update call: the model's prompt does not
contain the old text of the two sections and does contain the old text of the
others; and a previous model that is empty still produces an update. The first
fails on the present code. The change applies to her companion model of everyone,
and to Jack.

## Is the new text better?

Two Claude readers graded 24 updates without knowing which version was which. The
graded version hid a third section as well (see Limits), so these are not results
for the exact change proposed:

| reader 1 / reader 2 | as now | not shown |
|---|---|---|
| preferred | 3 / 4 | 20 / 20 |
| describes the person as they are now | 5 / 7 | 17 / 18 |
| does not | 9 / 9 | 0 / 0 |
| advice good | 8 / 8 | 20 / 19 |
| advice harmful | 0 / 0 | 0 / 0 |
| statements the conversation contradicts | 3 / 3 | 5 / 5 |

**Limits.** The graded version also hid ON THEIR MIND. That lost older items that
were still open, so this proposal leaves ON THEIR MIND shown, as now; it will
still go stale. The proposed version was run on the same 24 turns with the copying
results above, and was not graded. 9 of the 24 turns were chosen from the stale
stretch; the other 15, drawn at random, gave 13 preferences to the new version
from each reader. False statements rose slightly, 3 to 5 in 24. Both readers are
Claude. These were single steps, not a chain of updates each fed the last.

## Trial: 14 days from the restart

**Changed 2026-12-25:** Bruce decided to start this at the restart that day, together
with the other two changes of the same date, and to end the two orientation trials of
2026-12-24 early. The start condition below no longer applies.

**Start.** After the orientation trials of 2026-12-24 have ended (2027-01-07) and
been decided, because the orientation reads STATE OF MIND.

1. Copying: STATE OF MIND identical to the previous turn's, on Bruce's turns.
2. At the end, 30 of Bruce's turns drawn at random. The old code is run on the
   same inputs. Two readers grade both blind on the two sections: current, false
   statements, advice.
3. Contamination: in those turns, a false statement that appears in a later
   companion model or memory.

Revert if any of these holds:
- copying is above a quarter of turns;
- by both readers, the new version is current on no more turns than the old;
- by both readers, it has more than twice the false statements of the old, and at
  least five;
- two or more false statements are found carried into later stored text.

Bruce can ask for a revert at any time.

## Stored state

- **Snapshot**, agents stopped, immediately before the restart:
  `scenarios/jill_chat/Jill/`, `scenarios/jill_chat/resources/Jill/`,
  `scenarios/jill_chat/resources/Jill-notes/`, and Jack's first two.
- **Rollback.** Revert the code and restart. The next update replaces the text.
  To undo it at once, with the agents stopped, copy back the
  `companion_state_*.txt` files and the companion notes only, not the whole store.
