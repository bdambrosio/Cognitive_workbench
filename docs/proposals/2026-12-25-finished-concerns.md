# A finished concern can be closed

Date: 2026-12-25. Status: Jill ACCEPTED 2026-12-25 19:21 UTC.
Bruce asked for it to be built and merged the same day. Level 3 in
`docs/jill-review-levels.md`: it changes a tool's permission and what a fired
concern may do, and concerns are stored state. Bruce asked for this on 2026-12-25.

## The fault

Jill's ordinary concerns are capped at 12. New ones have been refused 31 times
since 15 November. On the morning of 25 December the list was full, and at least
two of the twelve were finished jobs. Bruce has since agreed to six closures, so
there is room now. Nothing closes such a concern:

- A model checks each concern before it fires. It can answer fire, defer or reset.
  For the two finished jobs it wrote that the work was complete or obsolete, and
  answered reset, which leaves the concern open.
- Jill may retire a concern she did not mint only after Bruce has agreed.
- Her daily review raises at most one item, and asks.

She and Bruce agree that 12 is enough and that finished work should leave.

## The change

1. For a concern Jill may retire, the check may also answer "finished". The code
   closes nothing. It starts a turn
   that asks Jill to compare the instruction with the work done, and to retire the
   concern if she agrees.
2. The rule in her `retire` tool lets her retire a non-seed concern on her own
   judgement once everything it asks for has been done. On a turn started by
   "finished" she tells Bruce in one sentence, whoever the concern is with. For
   anything unfinished she still needs their agreement.

Seed concerns are untouched: only Bruce may drop one. `retire` refuses them, and
"finished" is not offered for them. Her daily review keeps its rule: it asks
Bruce about unfinished work, and may retire finished work. A closing turn is
addressed to Bruce, so three recalled memories are shown on it, as on a turn woken
by a dispatch.

```diff
--- a/src/chat/concerns.py
+++ b/src/chat/concerns.py
@@ -2444,8 +2444,8 @@
         return elapsed_h < _triage_defer_cooldown_hours(rhythm_h)
 
     def _triage_fire_candidate(self, nid: str, text: str, instruction: str) -> str:
-        """Triage one fire-eligible concern. Returns 'fire', 'defer', or
-        'reset'.
+        """Triage one fire-eligible concern. Returns 'fire', 'defer',
+        'reset' or 'finished'.
 
         defer — not worth acting on right now; verdict cached on the note
                 and re-asked only after the cooldown or new evidence. No
@@ -2453,6 +2453,8 @@
         reset — nothing needed this cycle; activation decremented as if
                 serviced (resets the pressure clock) without running
                 ReAct. Triage cannot close or abandon a concern.
+        finished — the work is done; dispatched so the agent can retire
+                it. Offered only for a concern the agent may retire.
         fire  — dispatch as usual. Also the failure default: an LLM error
                 or unparseable verdict preserves pre-triage behavior.
         """
@@ -2505,6 +2507,13 @@
             "  {\"verdict\": \"defer\", \"reason\": \"<short>\"}  ← not now; re-ask later or on new evidence\n"
             "  {\"verdict\": \"reset\", \"reason\": \"<short>\"}  ← nothing needed this cycle; reset the pressure clock"
         )
+        verdicts = ('fire', 'defer', 'reset')
+        if not (props.get('seed') or props.get('system_spawned')):
+            verdicts += ('finished',)
+            sys_msg += (
+                "\n  {\"verdict\": \"finished\", \"reason\": \"<short>\"}  ← everything the concern asks for has been done, "
+                "and it does not ask to keep watching; the agent is asked to close it. A watch that has found nothing yet "
+                "is not finished, and neither is work waiting on someone or on a date.")
         lines = [
             f"Concern: {text}",
             f"Instruction that would run: {instruction}",
@@ -2570,7 +2579,7 @@
                 max_tokens=4096, cot_profile='none',
                 reasoning_effort='none')
             data = repair_json_string(raw or '')
-            if isinstance(data, dict) and data.get('verdict') in ('fire', 'defer', 'reset'):
+            if isinstance(data, dict) and data.get('verdict') in verdicts:
                 verdict = data['verdict']
                 reason = str(data.get('reason') or '').strip()
             else:
--- a/src/chat/chat_loop.py
+++ b/src/chat/chat_loop.py
@@ -2845,9 +2845,10 @@
             return
         # Triage gate: per-candidate judgment (cached + aged) between
         # threshold crossing and ReAct dispatch. 'defer' and 'reset'
-        # candidates drop out here; only 'fire' verdicts proceed.
-        to_run = [c for c in fired
-                  if self._triage_fire_candidate(*c) == 'fire']
+        # candidates drop out here. A 'finished' one runs so that the agent
+        # can close it: the agent decides, not the check.
+        verdicts = {c[0]: self._triage_fire_candidate(*c) for c in fired}
+        to_run = [c for c in fired if verdicts[c[0]] in ('fire', 'finished')]
         if not to_run:
             return
         # Cap dispatch; the rest stay due (last_acted_at unchanged) and
@@ -2937,13 +2938,22 @@
             # is, this says what has already gone out. See concerns.
             # _record_surfaced for why the two cannot be one field.
             surfaced_section = self._surfaced_block(nid)
+            finished = verdicts[nid] == 'finished'
+            finished_section = (
+                f"The check before this fire judged the work of this concern "
+                f"({nid}) finished. First compare the procedure below with the "
+                f"work-in-progress. If everything it asks for has been done, "
+                f"do not repeat it: retire the concern and tell the user in one "
+                f"plain sentence what was closed. If not, carry it out.\n\n"
+                if finished else ""
+            )
             wrapped_instruction = (
                 f"A concern of mine has fired: {text}\n"
                 f"Mode: autonomous\n\n"
                 f"Execute the following procedure now and produce the "
                 f"appropriate output. If the procedure specifies silence "
                 f"under some condition, stay silent.\n\n"
-                f"{instruction}{wip_section}{surfaced_section}"
+                f"{finished_section}{instruction}{wip_section}{surfaced_section}"
             )
             try:
                 # source=self.character_name marks this turn as agent-
@@ -2954,6 +2964,8 @@
                 self._process_user_turn(
                     source=self.character_name, text=wrapped_instruction, close=False,
                     autonomous=True, autonomous_concern_id=nid, fire_id=fire_id,
+                    # A closure is told to the user, whoever the concern is with.
+                    counterpart=HUMAN_COUNTERPART if finished else None,
                     trigger=f'concern: {text}')
                 outcome['terminated'] = 'ok'
             except Exception as e:
--- a/src/chat/tools.py
+++ b/src/chat/tools.py
@@ -589,8 +589,11 @@
             "active concerns for good: it no longer fires or revives, and is deleted "
             "after a week. Take the id from `concern-state`, never from memory. A "
             "concern you made with `mint` (`self_minted: True` in concern-state by_id) "
-            "you may retire on your own judgement. Any other concern only after the user "
-            "has agreed to drop it: propose it in words first. Seed and system-spawned "
+            "you may retire on your own judgement. Any other concern you may retire on your "
+            "own judgement once everything it asks for has been done; the reason you give "
+            "says what was done. A watch that has found nothing yet is not done. "
+            "Otherwise retire it only after the user has agreed to drop it: propose it in "
+            "words first. Seed and system-spawned "
             "concerns are refused; user concerns are not yours to retire. The "
             "observation names the concern retired; check it is the one you meant. "
             "Non-terminal — the loop continues."))
```

Tests are added: a "finished" answer starts a turn whose input asks her to compare
and close, and its reply goes to Bruce; the check on a seed is not offered
"finished"; and the concern stays active until she
retires it. The first fails on the present code.

## What a test showed

The check was run 16 times on each of the 13 non-seed concerns in the store with an
instruction and notes, using their present notes. The first 8 runs left out the time of the last
evidence; the last 8 included it.

| | concerns | answered "finished" |
|---|---|---|
| finished one-off jobs | 2 | 5 of 16, and 3 of 16 |
| a rumour watch Bruce has since dropped | 1 | 6 of 16 |
| all others | 10 | 0 of 160 |

So it is cautious, and misses a finished job on most single checks. Of the two,
one had 25 checks in the four days to 25 December and would probably be caught
within a day or two; the other had 3 and could take weeks.
A plain sentence telling the check to answer "fire" for finished work was tried
first and had no effect (0 of 10).

**Limits.** Few concerns, and only two clearly finished ones. The rumour watch
shows it can stretch the rule to a watch; Jill's own comparison is the safeguard.
The turn that follows was not tested, because running it would change her store.

## Trial: 14 days from the restart

**Changed 2026-12-25:** Bruce decided to start this at the restart that day, together
with the other two changes of the same date, and to end the two orientation trials of
2026-12-24 early. The start condition below no longer applies.

Start after 2027-01-07, not in the same week as another change to her prompts.

Every concern retired without Bruce's prior agreement is listed for them at day 7
and day 14, with its instruction, notes and reason. Bruce marks each: rightly
closed or not. Also counted: "finished" answers she disagreed with, and refusals
at the cap.

Revert if any of these holds:
- Bruce marks two or more as wrongly closed, or any one they call serious;
- a seed is retired;
- on the same concern, three turns started by "finished" run to their end without
  it being closed or its notes corrected.

Bruce can ask for a revert at any time.

## Stored state

- **Snapshot**, agents stopped, immediately before the restart:
  `scenarios/jill_chat/Jill/`, `scenarios/jill_chat/resources/Jill/`,
  `scenarios/jill_chat/resources/Jill-notes/`, and the first two for Jack and Sentinel.
- **Rollback.** First, while the agents still run, Jill reopens any wrongly closed
  concern (`revise` with `reopen`; the cap applies). Then revert the code and
  restart. The order matters: a restart deletes every retired concern. After that,
  or for a personal concern, it is made again from its record in
  `concerns_graveyard.jsonl`.
- **Contamination check.** The day 7 and day 14 lists.
