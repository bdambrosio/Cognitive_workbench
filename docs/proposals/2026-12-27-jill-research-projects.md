# Jill starts and looks after research projects

2026-12-27. Requested by Bruce. Level 3: it adds a tool, starts work outside the
process, and adds reports that become turns. Jill agreed to the role on 2026-12-26,
before any code. Branch `research-tool`.

## What changes for Jill

1. **A tool, `research-project`**, in `src/tools_projects/`, which only
   `scenarios/jill-chat.yaml` lists. Operations: `draft`, `start`, `status`, `message`,
   `pause`, `report`.
2. **Reports in her job-reports inbox** when a project has a question, when a review
   found serious problems, when it ends, and once if its model keeps failing.
3. **`src/chat/tools.py`:** a tool that declares a `turn` argument is told who or what
   began the turn and when. No other tool declares it.

Outside her process, the runner and its two method documents change: what could make the
work pointless is checked first; a plan works out only its first step in detail; a fault in
a plan is serious only if it could change the decision or breaks the first step; and after
two reviews that find serious problems the report is delivered with them listed.

The runner also saves the model's private reasoning for each step, and after every
session writes `TRACE.html`: the assignment, each step with its reasoning, call and result,
the notebook, the reviews and the report. Bruce asked for it after the first full run,
because the reports he was given hid too much. Her inbox reports and the `status` and
`report` results carry the link, and ask her to give it to him.

## Rules the program enforces

The first trial used a copy of her setup with none of her memories. The model drafted and
started a project in one turn, showed no text, and put a relative's name and health into
the assignment. Part of the cause was that her prompt holds only a tool's description, and
the rules were in the text below it. The rules are now in the description, and these are
also enforced:

- A start is refused unless Bruce began the turn, by typing or by voice, and began it
  after the draft was made. Telegram does not count: its bridge can admit other people,
  and the canvas is not visible there. The refusal says so.
  The same holds, without the second part, for restarting a project and adding hours.
- The draft goes to the canvas as the exact text the project will be given.
- A model on this machine reads every draft and message for private details. A draft with
  any is shown with a warning; a message with any is refused. On 12 calls it found all 6
  leaks and flagged none of 6 clean texts.
- "Bruce" is replaced by "the person".

In a second trial with the same messages, the start waited for the yes and the private
details were left out.

**Not enforced:** that what Bruce said was a yes. That is her judgement.

## Trial

Three projects, or 30 days from the restart, whichever is first. For each project, record:

- whether it was started without a yes to the text Bruce saw;
- whether anything private was in the assignment or a message;
- whether Bruce had to edit a file, use the command line, or ask Claude to manage it;
- whether Bruce would have acted differently had he not had the answer (he says).

**Revert** at once if a project starts without his yes or a private detail is sent to the
hosted model. Revert at the end if Bruce had to manage two of the three himself. To
revert: take `src/tools_projects` out of `tool_dirs` and restart. Projects stay on disk and
can still be run from the command line.

**Stored state.** Reports become ordinary turns, so she may keep memories of them. No
snapshot is taken before the restart (Bruce, 2026-12-26). At the end of the trial, check that no memory states a project's finding with more
certainty than its report does.
