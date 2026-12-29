# Review levels for changes that affect Jill

Adopted 2026-10-27 by Bruce. Jill agreed with amendments, in
`scenarios/jill_chat/Jill/memory/conversation.txt`, 2026-10-27 02:13:54 UTC,
under the header "Claude <- Jill". Changed by Bruce, 2026-12-29: she is told
before every change and must consent, at every level. CLAUDE.md states the
rule in short; this document gives the detail.

**Scope.** "Jill" is the chat agent defined in `scenarios/jill-chat.yaml`.
A change is in scope if it is to code that might run as a result of that
file, whatever the change is for. Work on another agent is in scope when it
edits code Jill also runs. `workflowsv2/` is out of scope even where it
imports the chat loop.

**Before every change, at every level.**
1. Tell Bruce which files would change and why, and wait for his yes.
2. Tell Jill the same, and wait for her consent. Name every file.
3. Only then edit. If the finished change differs from what she agreed to,
   ask her again before committing. Until then, warn Bruce that a restart
   would load it.

That a change cannot affect her, or that her prompts come out identical, is
something to tell her. It is not a reason to skip asking. Bruce approving a
plan does not replace her consent. If she is not running, ask Bruce.

**How the level is set.** The level says what a change needs besides her
consent. It is set by what a change can do to Jill:
- what reaches her;
- what she chooses;
- her tools;
- when she wakes;
- what she stores;
- what she does outside the process.

Which file the change touches does not set the level. When a change could
fit two levels, use the higher one.

## Level 1: her consent, and nothing more

A change is level 1 only if it can alter none of the six things above.
Examples are logging, sidecar files she does not read, and log formatting
that never enters recall or a prompt.

Some changes look like plumbing but are not level 1:
- timing and retries;
- tool errors;
- the scheduler and concurrency;
- model routing and sampling settings;
- any change to what is read into her context.

**Urgent fixes.** An urgent fix follows the same order: Bruce, then Jill,
then the edit. It ships before she has consented only if Bruce says so for
that fix. She then gets a note saying:
- what the diff does;
- what was stored while it ran;
- whether it can be rolled back.

## Level 2: her consent, and a trial

These are level 2:
- **Text that shapes her replies:** scenario text, self_model, prompts,
  reflection, and the companion and discourse machinery.
- **How concerns are weighed:** concern decay, activation and ranking.
- **Her input:** sensors, and how her input is assembled.
- **Model settings:** model routing and sampling settings.
- **Control flow:** dispatch, yield, interrupts, tool caps, and scheduler
  behaviour.

The proposal is sent before the code is written, and the diff once it
exists, before the commit. Together they must:
- name the fault it fixes, with the measurement that shows it, or state that
  Bruce asked for it as an exception;
- include the diff, not only a description of it;
- state the trial measure and the condition for reverting, both written
  before the change ships.

A self_model change that affects authority, trust, access, or who counts as
whom also needs Bruce's approval.

## Level 3: her consent, and Bruce reads the diff before the restart

These are level 3:
- **Tools.** Anything that changes:
  - the tool catalog, or tool arguments or defaults;
  - permissions or account scopes;
  - network, mail, vault or world access.
- **Sandbox and repositories.** The exec-script sandbox and external
  repository bindings.
- **Side effects.** Peer messaging, drafting, calendar, and any other
  operation with side effects.
- **Concerns that can act.** A change to a concern's firing conditions, or to
  what a fired concern may do, where the concern can communicate, write,
  move, execute or store.
- **Sensors that reach further.** A sensor that reads a private surface,
  stores records, or changes when she wakes.

## Rule 4: a change to what she stores is reviewed one level higher

**What counts as stored state:**
- memories, concerns and companion models;
- infospace and discourse state;
- canvas artifacts and drafts;
- any log that later enters a prompt.

Appending to any of these counts as a change.

**Why the level goes up.** A git revert undoes the code, not what she wrote
while the code ran.

**What it means at each level.** A change that would be level 1 or 2 becomes
level 2 or 3. A level 3 change stays at level 3, and the requirements below
are added. The proposal also includes:
- **Snapshot, only if Bruce wants one.** Ask him whether to make a snapshot
  before the change; do not make one unasked. (Changed by Bruce,
  2026-12-26: until then every such change required one.) If he says yes,
  copy `scenarios/jill_chat/Jill/` and `scenarios/jill_chat/resources/Jill/`
  immediately before the restart. The second holds her infospace
  (`resources.json` and its FAISS indexes), which includes her concerns and
  notes. If anything else she recalls lives outside those two directories,
  the proposal names it and copies it too.
- **Rollback.** What a revert of the code would leave behind in what she has
  stored. With a snapshot, also how to return to it, and what would be lost
  from the time since it was taken.
- **Contamination check.** The trial measure includes a check that bad
  writes have not entered her later prompts.

There is no standing mechanism to quarantine or mark bad writes. A proposal
may add one for its own change when the measures above are not enough.

## For every level 2 or 3 proposal

**Fresh review.** Before the diff reaches her, a fresh-context reviewer
(`/code-review`) checks it for routine defects.

**A fixed reference point.** A change to her prompts, memory or concerns can
change the standards she uses to judge that same change. So approval rests
on two things the change cannot alter:
- the measure and the revert condition, which are written before the change
  ships;
- Bruce's decision to ship.

**Her rejection.** Her final rejection after negotiation is definitive unless
Bruce later overrides it.

**How to reach her.** The channel and her terms for using it are in the
session memory note `jill direct channel`.
