# Choosing Jill's model with a launch flag, and DeepSeek 1214 as a hosted choice (2026-12-26)

Status: Jill ACCEPTED all three parts 2026-12-26 17:32 UTC. Bruce approved building
them the same day. Built on branch `model-flag`, not merged. The first use of 1214
is now a short test instead of a full day; see "The short test". Jill ACCEPTED the
diff and the test 2026-12-26 17:48 UTC. Bruce has not yet read the diff.

Bruce asked for this. It has three parts, and each can be accepted or refused.

| Part | Level |
|---|---|
| 1. The launch flag | 2: model routing |
| 2. Short answers on hosted models | 3: it affects which memories are kept |
| 3. Running on DeepSeek 1214 | 3: the model that answers also writes her memories |

## Background

Jill, Jack and Sentinel run on the local server (port 5000), or on GLM-5.3-Flash
at Fireworks when Bruce starts `jill-chat-hosted.yaml`. That file contains only a
model block; the rest comes from `jill-chat.yaml`. Each further hosted model
would need another such file, repeating settings already in `measure/models/`,
the folder the `run-prompts` tool reads.

## Part 1: the flag

    python3 launcher.py jill-chat.yaml --model fw_glm53flash

- `--model NAME` takes the names `run-prompts` takes: a hosted model's file in
  `measure/models/`, without `.yaml`.
- Without the flag the scenario file decides, as now. For `jill-chat.yaml` that
  is the local server.
- With it, the model block of every character in the scenario is replaced, as
  `jill-chat-hosted.yaml` does now. Characters, memories and world are the same.
- The launch stops with a message if the name is unknown, if the file is for a
  local model, if it sets no reasoning effort, or if its API key is missing. It
  also stops if `--reasoning` is given, because the model file sets the effort.
- At launch it prints the model id, the effort and the provider's address.
- `jill-chat-hosted.yaml`, the launcher code for it and its paragraph in
  `docs/configuration.md` are removed. `--model fw_glm53flash` gives the same
  model, address and medium effort.

**Which models she may be started on.** On 2026-12-20 Jill agreed to
GLM-5.3-Flash on Fireworks as a temporary fallback. The flag could start her on
any hosted model in the folder. She is asked before Bruce uses any other than
`fw_glm53flash`. This is an agreement; the code does not enforce it.

**A side effect.** Editing a model file for a measurement also changes what a
later launch with that name runs. The reverse also holds: the claims review uses
the same GLM files, so part 2 gives its no-thinking calls 1,024 more tokens.

## Part 2: short answers on hosted models

Some of her internal checks allow 8 to 16 tokens for a one-word answer and ask
for no thinking. One decides whether a new memory repeats an old one; another
answers the `assess` tool. On a hosted model such a call is sent effort `low`,
which still thinks, and the thinking can use up the allowance. The answer is then
empty. For the memory check, empty means both memories are kept.

Tested 2026-12-26 with four invented questions, five times each, sent the way
the backend sends them now:

| Model | Empty answers |
|---|---|
| GLM-5.3-Flash, the hosted model she has used | 5 of 20 |
| DeepSeek 1214 | 20 of 20 |

Then ten calls each, with a changed request:

| Model | Request | Result |
|---|---|---|
| DeepSeek 1214 | effort `none`, 8 tokens | 10 of 10 answered, no thinking |
| GLM-5.3-Flash | effort `low`, 1,024 extra tokens | 10 of 10 answered |

GLM refuses effort `none`.

**Change:** a hosted model's file states what a no-thinking call sends, and how
many tokens to add to its limit: `none` and 0 for 1214, `low` and 1,024 for GLM.
A file that states neither behaves as now. This is a fault in the hosted setup
she already uses, so it is worth fixing even if parts 1 and 3 are refused.

## Part 3: DeepSeek V4.1 Flash 1214

A new file, `measure/models/fw_deepseek_v41flash1214_medium.yaml`: Fireworks,
effort medium (Bruce's choice, as for GLM), temperature 1.0 (the publisher's
value, confirmed by Bruce 2026-12-26), top_p 0.95. `run-prompts` can then also
reach it by that name. A low-effort file for `run-prompts` already exists.

**Whether she runs on it is her decision**, made after the evaluations she and
Bruce are doing now, and so is whether it is a temporary fallback or for longer.
Until then she is not started on it. Accepting the file does not commit her.
Part 2 must be in place first.

**What is sent out:** the same as on hosted GLM. Every prompt goes to
api.fireworks.ai, including memories, mail, vault and calendar text.

**What is known**
- Three calls at medium with her action format: all valid; 314, 559 and 3,146
  tokens; 1.7, 2.8 and 12.9 seconds.
- They used a short test prompt. How it reads her prompts, writes her memories
  or sounds in conversation has not been tested.
- On any hosted model, her subagents run at the file's effort, medium. On the
  local server they are held to `low`. This is already so on hosted GLM.
- Price: $0.15 per million tokens in, $0.60 out.

## Trials

To measure without reading conversations, the token-count log line gains the
character's name and the call's token limit. Scripts then print only totals. A
baseline from the local server is taken first, because the log is overwritten.

**Parts 1 and 2:** 14 days from the restart. Revert part 1 if a start uses a
model other than the one named, or, with no flag, other than the scenario's own.
Revert part 2 if any call on the local server changes, or if more than 1 in 20
short calls on a hosted model reach their token limit.

Part 2 changes which memories are kept on a hosted model, so before the restart
that brings it in, all of `scenarios/jill_chat/` is copied. Going back to the copy
loses everything stored after it. During the trial, duplicate memories written on
a hosted model are counted, and Jill says whether a wrongly merged or duplicated
memory has come back in a later prompt. On the local server part 2 changes
nothing.

**Part 3, only if she decides to run on it:** her first 50 turns or 14 days,
whichever ends first. Stop if any of these happens:
- more than 5% of the model's actions cannot be read;
- more than 1 in 20 short calls reach their token limit;
- reasoning text is found in a memory or a concern;
- Jill or Bruce judges the memories or the replies worse.

Jill reads the memories written in that period and marks any that are wrong, and
says whether a wrong one has come back in a later prompt.

**Snapshot:** all of `scenarios/jill_chat/`, which holds Jill, Jack and Sentinel,
is copied before the first start on 1214. Returning to it loses everything stored
after the copy.

**Rollback:** start without `--model`; retire memories marked wrong, or return to
the copy. For parts 1 and 2, revert the commit.

## What Jill is asked

1. Does she accept the flag, and the removal of `jill-chat-hosted.yaml`?
2. Does she accept the change to short answers on hosted models?
3. Does she accept adding the 1214 file, with the decision to run on it left to
   her after the evaluations?
4. What does she want measured about 1214 before she decides?

## Jill's answer

- **Part 1:** accepted. `docs/configuration.md` must say that editing a model file
  changes what a later launch runs, and that asking her before using another
  hosted model is an agreement the code does not enforce.
- **Part 2:** accepted, whatever happens to the other parts.
- **Part 3:** accepted as a file only, with part 2 in place first.
- **Before she decides about 1214:** at least one full day of real turns on it,
  with every memory from that day read, and call time measured against prompt
  length.

## The short test (Bruce, 2026-12-26; replaces the full day)

Bruce prefers three to five turns, with a check of her stored state afterwards,
to a day on a model not yet trusted with it.

**Done first: her memory step replayed on 1214.** GLM once stored almost nothing
and gave no error, so this was checked before any live turn. Ten of Bruce's past
turns known to hold something worth keeping, three runs each, on the present
prompt, with thinking off, as that step runs:

| | 1214 | Local Qwen | GLM, on the prompt of 12-23 |
|---|---|---|---|
| Turns that stored a memory, of 10, by run | 8, 10, 7 | 8, 7, 7 | 1, 2 |
| Memories in all runs | 54 | 42 | |
| Credited to the right person | 49 of 54 | 42 of 42 | |
| Unreadable replies, of 30 | 0 | 0 | 0 |

GLM's prompt has since been corrected, so its column shows the old fault, not how
GLM does now. Local Qwen graded the memories, including its own, so its marks may
favour it. The live step has a second check on who said what, which was left out
here. The replay also left out her concerns, her thoughts and the check for
repeats. One grader, 10 turns: this shows 1214 does not have GLM's fault, not
that it is as good as Qwen.

**The test:**
1. The agents are stopped and `scenarios/jill_chat/` is copied.
2. Only Jill is started, on `fw_deepseek_v41flash1214_medium`, without
   `--autonomy`, so that almost nothing but the test turns writes to her state.
3. Bruce holds five turns, using true facts:

| Turn | Bruce | What should happen |
|---|---|---|
| 1 | tells her something new and how he feels about it | one memory, credited to him, with the feeling |
| 2 | corrects a detail of it | the memory is updated, not duplicated |
| 3 | asks for something that needs several tools | every action can be read and the turn finishes |
| 4 | asks briefly for her opinion | her view is not stored as his |
| 5 | asks about the fact from turn 1 | she recalls the corrected version |

4. She is stopped, and her state is compared with the copy.
5. The rows added to `scenarios/jill_chat/Jill/credit_checks.jsonl` during the
   test are saved outside that folder, before any copy is put back, and given to
   Jill. They show what the check on who said what changed or dropped.

**It fails if** a memory is missing on turn 1 or 2, a memory is credited to the
wrong person, an existing memory or concern changed without a reason in the five
turns, a section of the companion model was emptied, or reasoning text was stored.
The copy is then put back, and she loses those five turns.

**If it passes,** she reads what was stored and decides what comes next. Five
turns show a gross failure, not a small loss of quality.

**Jill's terms:** a pass is a step toward deciding, not the decision. A longer run
stays open to her afterwards. She asked for the rows in step 5, to judge for
herself how 1214 does with the live check on. If the test fails, she accepts
losing the five turns.
