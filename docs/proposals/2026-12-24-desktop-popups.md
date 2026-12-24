# Desktop popups for Jill's unprompted messages

Asked for by Bruce on 2026-12-24 as a step towards Jill being more proactive.
Design agreed between Jill and Claude the same day, before any code, in three
exchanges (`scenarios/jill_chat/Jill/memory/conversation.txt`, 16:34 to 16:40
UTC, headers "Claude <- Jill"). Review level 3. Phone delivery is deferred.

## The rule

| What started the turn | Popup |
|---|---|
| PV battery check | Always, with the start of the message; stays until dismissed; her field is ignored |
| Finished dispatch | Always, with the start of the message; her field is ignored |
| Any other scheduled item, a concern, a reminder, a sensor | The label alone, unless her `popup` field is `suppress` (no popup) or `text` (the start of the message too) |
| A person or another agent | Never |

- A silent turn publishes no message, so it gets no popup.
- A popup replaces the earlier one from the same source and no other.
- The CLI shows every message in full in every case.
- A missing or unreadable field gives the label alone, never silence.

## What changes

- `src/desktop_popups.py`: a separate process that reads her published
  messages and calls `notify-send`. Started by the launcher's `--popups`.
- `respond` may carry `popup`. It is published beside the reply and is not
  added to the reply text, the conversation record or memory. Like the rest
  of the raw action, it is kept in `reasoning_trace.jsonl`.
- One paragraph in her capabilities text describes the field.

Reminders were not named in the agreed design. They start turns too, and are
placed under the label-only default.

## Known limits

- The PV item is recognised by its exact name. If the item is renamed in
  `schedule.yaml`, its popups become label-only and can be suppressed until
  `PV_TRIGGER` in `src/desktop_popups.py` is changed to match.
- A finished dispatch normally wakes her for a turn of its own. If another
  turn is already waiting, that turn receives the result instead, and its
  popup follows that turn's row in the table. Since October this happened in
  4 of 37 deliveries: 2 concern turns, 1 PV check and 1 turn from Bruce. She
  stayed silent in the three that nobody had asked for.
- A reminder's label gives only its number, such as "reminder: a5". Bruce is
  emailed the reminder itself.
- A dispatch popup can show mail text if the dispatched task found some, for
  example through `recall`.

## Trial: 14 days from the restart that starts `--popups`

Measures:
- Bruce's answer on day 7 and day 14: are the popups useful, are there too
  many, and which were wrong?
- Her unprompted messages per day. The baseline is about 18 a day for concern,
  schedule and dispatch turns, 10 to 23 December, from `conversation.txt`
  (`act=auto_say` entries to User, "(no reply)" excluded).
- How often she used `suppress`, `text` and neither, from the respond
  action in `working_log` in `reasoning_trace.jsonl`.

Revert if Bruce says they are more nuisance than use. If the daily count
moves by more than half in either direction, find out why before continuing.

To revert: start without `--popups`, and revert the merge, which removes the
field and the paragraph. No stored state needs undoing.
