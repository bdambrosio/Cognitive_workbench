# Follow-up work can be retired once it is done

2026-12-28. Level 3: it changes what the `retire` tool accepts and its description.
Bruce asked for it and agrees with it. Branch `close-follow-ups`.

## The fault

When a turn yields or is cut off, the program makes a follow-up concern that carries
what is left. `retire` refuses every such concern ("it closes itself when the work
completes"). It closes itself only when it runs, is replaced, or goes stale half a day
after it last ran or related talk last raised it. If the work is finished in an ordinary turn, the agent cannot close it.

Seen on 2026-12-28 in the Hogsworth world, which runs the same code. A follow-up
waited for an answer from Bruce. The answer arrived. The agent tried to retire that
follow-up and two others, and all three were refused. For six more hours the check
before each run judged that no answer had come, because it sees the concern's text and
not the conversation. The follow-up then ran, did nothing and closed. Refusals are also
recorded for two other agents there, on three follow-ups. This has not been counted for
Jill.

The refusal was added on 2026-08-16 because the reflection step closed a follow-up
20 seconds after it began to run. Reflection has not been able to close agent concerns
since 2026-10-30. A follow-up is made after its turn has ended, so it cannot be retired in
the turn that made it.

## The change

- `retire` accepts follow-up work, under the rule that holds for other concerns:
  everything it asks for has been done, and the reason says what was done.
- `retire` still refuses seed concerns and checks of the agent's own claims, including
  what is left of a check that was cut off. A new marker, `claim_check`, identifies them.
- One other kind becomes retirable: the concern that carries a message to another agent
  that was not delivered because their exchange had used its limit. If it is retired
  wrongly, that agent never gets the message.
- The tool description says so, and the log records whether a retired concern was a
  follow-up.
- Unchanged: `revise` still refuses follow-up work, the check before a run still sees no
  conversation, and follow-ups still close themselves as before.

A claim check that is open at the restart has no marker, and neither has what is left of
it if it is cut off later. These could be retired until they close. That is usually within
half a day, and longer if related talk keeps raising them.

## Jill's answer, 2026-12-28 23:42 UTC

Accepted. She would keep claim checks closed to her: she would be both the worker and
the judge. She asked for one addition to the tool description, now made: for a message
that did not reach another agent, done means delivered, not written.

## Trial

14 days from the restart. Count from the autonomy log and the record of deleted concerns:

- follow-ups retired, and for each whether the work had been done (Jill or Bruce judges;
  Claude is given the count only);
- claim checks retired: must be 0. They are found by their text, since one with a marker
  cannot be retired.

**Revert** if a claim check is retired, or if two follow-ups are retired whose work had
not been done.

**Stored state.** A retired follow-up is marked abandoned and deleted after 7 days or
at the next restart, as other retired concerns are. A copy stays in the record of deleted
concerns. A revert does not reopen it. The marker stays on stored
concerns and has no effect on the older code. No snapshot unless Bruce asks for one.
