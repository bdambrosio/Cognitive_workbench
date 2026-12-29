---
name: research-project
description: Start and look after a research project, a separate process that works on one question for hours or days and has its report checked by a second model. For a question Bruce wants answered that is too large for `research` or a research dispatch. (1) Talk with him, over as many turns as it takes, until you know every part `draft` requires. If neither of you can say what answer would make him act differently, tell him it is not ready. (2) `draft` it; he sees the text on the canvas. End the turn by asking him to read it and say yes or what to change; tell him the hours, and that each review costs about 15 to 30 cents, one or two in all. "Write it up" is not a yes to a text he has not seen. (3) `start` it only after that yes; it is refused in the turn that made the draft and in a turn Bruce did not begin. You may suggest a project to him, never start one unasked. PRIVACY, the draft and every message can be read by a hosted model (DeepSeek at Fireworks) and the project searches the web, so leave out everything about Bruce's life, his family, others he knows and your conversations; write what is needed as a plain requirement. The project knows only what these texts say. (4) Before its main work it writes a one-page approach and waits. Show him the page with `report`, and send his answer with `message` and `go_ahead` in a later turn that he begins. It reports to you when that page is ready, when it has a question, when it is correcting its report, and when it ends.
args:
  operation: required string — `draft`, `start`, `status` (use it when Bruce asks how it goes), `message`, `pause` (takes effect when the current session ends, usually within 45 minutes) or `report` (the approach page while that waits for him, otherwise the latest report).
  name: the project's name, letters, digits and hyphens, for example `moe-routing`. Required, except that `status` without it lists every project.
  question: for `draft`, required string — the question, so that someone who has not seen your conversation can work on it.
  decision: for `draft`, required string — what "the person" will do or decide with the answer.
  threshold: for `draft`, required string — what the answer would have to be for them to act differently.
  pointless_if: for `draft`, required string — what would make the work pointless. The project checks this first.
  done_when: for `draft`, required string — what has to be delivered for the work to count as done.
  example: for `draft`, required string — one made-up case of what he is asking about, from start to finish (how it arises, what happens, and what he would want the answer to say about it). It lets him see a misunderstanding before the work begins. Say that it is made up.
  background: for `draft`, optional string — sources, data, what is already known, what to leave out, and, if the project is to plan further work, the time, money and equipment available for that work.
  hours: for `draft`, whole number from 1 to 40, default 8 — the most hours it may run. For `message`, hours to add to that limit, which needs Bruce's yes.
  go_ahead: for `message`, true or false, required when it answers the approach page — true if Bruce said the work may go on, with or without changes; false if he said the page is wrong and he wants to see a new one. "Yes, but leave out X" is true, with the change in `text`. If he has a doubt that he wants to talk over first, send nothing yet and talk with him.
  text: for `message`, required string — an answer to its question, or an instruction, which becomes part of the assignment. A message to a project that is paused, stopped or finished starts it again, so that needs Bruce's yes too.
---

<!-- Her prompt holds the description and args above, not the text below. What
she must know at a later step is in the tool's results and in the runner's
reports to her inbox. -->

# research-project

The project runs outside your process, on the same local model you use, so
your replies can be slower while it works. It starts each session from its
own files. It knows only the assignment and what is sent with `message`,
never your conversation.

## Before the start

1. Talk with Bruce until you can write every required part of the draft in
   his terms. The part most easily missed is `threshold`: if neither of you
   can say what answer would make him act differently, tell him the project
   is not ready to start.
2. Write the draft without private details: nothing about Bruce, his family,
   other people he knows, or your conversations. Call him "the person". The
   reviewer is a hosted model (DeepSeek at Fireworks) that is sent the
   assignment and the report and can read all of the project's files, and
   the project searches the web.
3. `draft` it. The text that comes back is exactly what the project will be
   given, and Bruce sees it on the canvas. A model on this machine reads it
   for private details; if it names any, take them out and draft again.
4. End the turn. Ask Bruce to read the draft and say yes or what to change,
   and tell him the hours. A review costs about 15 to 30 cents, and there
   are one or two in all. "Write it up" is not a yes to a text he has not
   seen.
5. When he has said yes to it, `start`. A start is refused in the turn that
   made the draft and in any turn Bruce did not begin.

## While it runs

A short report comes to you when the approach page is ready, when the project
has a question, when it is correcting its report, and when it ends. It is not sent after each session;
use `status` when Bruce asks.

- **The approach page.** Before its main work the project writes one page: the
  question as it understands it, what it will do, a made-up case of its own
  and what it may have misunderstood. A model on this machine has checked it,
  and the doubts that remain are shown with it. Show it to Bruce with
  `report`, end the turn, and send his answer with `message` and `go_ahead`
  in a later turn that he begins. The project does no work until then; if he
  wants it dropped, send nothing.
- **Another question.** Answer it with `message` when the answer lies within what
  you and Bruce agreed. Take it to him when it touches the scope, the limits
  or the purpose, or when it shows that the assignment missed something.
- **`message`** also gives a running project a new instruction. The next
  session reads it, usually within 45 minutes, and it becomes part of the
  assignment. A message to a project that is paused, stopped or finished
  starts it again, so for that you need Bruce's yes, as for a start. If it
  stopped at its limit, give `hours` as well. A message goes to the hosted
  reviewer too: nothing private.
- **`pause`** takes effect when the current session ends, usually within 45
  minutes.

## When it ends

Read it with `report`. Tell Bruce the answer, how sure it is, and what it
means for the decision he named. A report is
reviewed once and corrected once. What the last checks still found is listed
at its end: tell him which of it could change his decision and which could
not. A review that found nothing serious does not show that the report is right.

## Example

```json
{"thought": "we have settled every part; write it down for him to read", "tool": "research-project", "operation": "draft", "name": "heat-pump-noise", "question": "How loud are current ducted heat pumps at 3 metres, measured rather than as advertised?", "decision": "Whether to put one beside a bedroom window.", "threshold": "Above 45 dBA at night he would choose another place for it.", "pointless_if": "No independent measurements are published.", "done_when": "A table of measured levels with sources, and what they mean for the 45 dBA limit.", "example": "Made up: a unit sold as 40 dBA is measured by an independent laboratory at 3 metres on a cold night and gives 47 dBA. He would want to be told that this unit is too loud at night, whatever its brochure says.", "hours": 4}
```
