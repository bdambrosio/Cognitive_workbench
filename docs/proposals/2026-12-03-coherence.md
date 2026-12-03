# Coherence fixes and told behaviours in reflection (2026-12-03)

Level 3: it changes what Jill stores (reflection writes new kinds of
memory; memory state changes are logged differently). Built on branch
`coherence`. Diff: `2026-12-03-coherence.diff`. Reviewed by a fresh
context; its findings are fixed in 4c75ed3f.

## What changes

1. **Omitted tools are refused when called.** A built-in a character
   lists in `omitted_tools` was only left out of the catalog; called
   anyway, it ran. Now it returns "not one of your tools". Jill omits no
   built-in. Jack loses `actions` (listed as omitted already). Sentinel
   omits `note`, `collection`, `revise` and `memory` (Bruce, 2026-12-03).
2. **One path for every change to a memory's state.** The write-time
   revision check, the `memory` tool and the offline cleanup script set the
   same fields, clear a flag the same way, and log the same events
   (`superseded`, `retired`, `restored`, `flag_kept`) with the prior state
   in `before`. A write-time supersede now clears a flag; before, it left
   one on a memory that was no longer recalled.
3. **Reasons.** `revise`, Note delete and Collection delete refuse a call
   without `reason`, as their descriptions already said.
4. **The contradiction check compares memories from any conversation.**
   It compared only memories from the same counterpart (User and Claude
   pooled), so a correction made with Claude never reached a claim made
   with Jack. The judge now sees which conversation each memory came from,
   because "the user" is a different person in different conversations.
   A flag across conversations says so at recall.
5. **Reflection keeps how you will act.** An exchange that tells you how
   to act, or in which you say how you will act, is a real exchange (the
   `instructional` frame that suppressed all writes is gone). STAGE 2 asks
   for your own commitments about future conduct, written as situation and
   action, in the `commitment` category. Memory text: the prompt states a
   300-character limit; a longer memory is cut at a word and the cut is
   logged (it was cut silently at 240; 376 of 1,424 memories end there).
6. The `recall` description no longer says memories cannot be written.

## Measured (offline, real model)

- Contradiction judge on the 2026-12-02 step 1 pairs: unrelated pairs
  flagged 9-14 of 375 (15-23 before); real corrections 3-4 of 5
  (unchanged); the 2026-08-17 pair "the user's name is Bruce" (with
  Sentinel) / "...is Jack" (with Jack) flagged 0 of 5 runs.
- Reflection on the 15 exchanges in which you made a commitment (step 3),
  2 runs each: the commitment became a memory in 13 of 30 runs, 10 of 15
  exchanges; the old prompt, 2 of 30 and 2 of 15. The new prompt's reply
  was unparseable 3 of 30 times (old 0 of 60), all on long exchanges; an
  unparseable reply writes nothing that turn.
- Logs 2 Nov - 2 Dec: no turn was suppressed as `instructional`; 6 of
  259 reflections were unparseable (2.3%).

## Trial (7 days from restart)

- Measure: commitments you state that become memories (sample of turns,
  read by Claude); unparseable reflections per day from the log; flags
  across conversations and what you did with each.
- Unparseable reflections are counted by exchange length (Jill's note):
  new failures on short exchanges would be caused by this change; failures
  only on long exchanges are a different mechanism, weighed separately.
- Revert condition: unparseable reflections above 5% over the week, or
  you find the new commitment memories wrong or noisy.
- Snapshot before restart: `scenarios/jill_chat` copied to
  `scenarios/jill_chat/_backup_coherence_<date>`. Rollback: revert the
  merge; commitment memories written during the trial stay and can be
  retired with `memory`; flags set across conversations can be cleared
  with `keep`.

## Jill's answer (2026-12-03 02:40 UTC)

Accepted, no amendments; asked that the unparseable rate be bucketed by
exchange length (added above). Claude corrected two points in her
reasoning: no commitment exchange had been suppressed as `instructional`
(the missing memories came from STAGE 2 not asking), and the old prompt
parsed all 30 runs of those exchanges, so the 3 failures are turns that
now write nothing where they wrote something before.
