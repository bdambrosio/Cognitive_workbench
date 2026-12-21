---
name: run-prompts
description: A restricted tool for one uncommon job, comparing models or checking how one model answers by reading what it wrote for a fixed list of prompts. Not for answering questions, searching or ordinary work; use it only when a model comparison is the task. The model is `main` (the one answering your turns) or a hosted model Bruce has set up, chosen by name. A prompt sent to a hosted model leaves this machine, costs Bruce money, and is counted against an allowance that only Bruce sets; with none left the call is refused. Sampling settings are each model's configured ones and cannot be changed here.
args:
  prompts: required list of strings — the prompts, at most 10 per call. Each is sent separately as one user message; the model sees no other prompt, no system prompt and no conversation history.
  model: optional string — `main` (default) is the model answering your own turns. Any other value is the name of a hosted model's file under measure/models/, without `.yaml`, for example `fw_glm53flash_low` or `tg_inkling2small_low`. An unknown name returns the list of names.
  max_tokens: optional whole number — the most tokens one completion may use, 1 to 4000 (default 1000). On a model that reasons, the reasoning counts toward it.
  stop: optional list of strings — generation stops at the first of these.
---

# run-prompts

Runs each prompt once against the named model and returns the model's
output for each, in the order given.

## When to use it

Rarely. Use it when Bruce has asked for a model comparison, or when you
are evaluating a model and the evidence has to be what it wrote. It is not
a way to get a second opinion, a search result or an answer to a question:
`search-web`, `research` and your own reasoning cover those.

## Bruce's allowance for hosted models

Each prompt sent to a hosted model takes one from a number Bruce sets. A
call that needs more than is left is refused whole and sends nothing; a
prompt that fails after sending is still counted. The report's
`hosted_prompts_left` shows what remains. You cannot change the number.
When it is too low, tell Bruce what you want to compare and how many
prompts it needs, and wait for him. It starts at zero. Prompts to `main`
are counted when `main` is a hosted model and not counted when it is the
local server.

## What leaves the machine

`main` is the model answering your turns. It is the local server or a
hosted model, whichever Bruce has set your scenario to run on; it has been
each at different times. When it is hosted, prompts to `main` go to that
provider like any other hosted call. Every other name is always a hosted
model: the prompts you send it go to that provider and are billed to
Bruce's account.
Write probe prompts that contain nothing from your memories, mail, vault,
calendar or conversations. The report's `hosted` field says which kind the
call was.

## What comes back

A JSON report: the name you gave, the model id, whether it is hosted, the
temperature and top_p configured for it, the reasoning effort sent, any
extra request fields its model file adds, and one entry per prompt. (The
Anthropic route sends no temperature or top_p; the provider's defaults
apply there.)

- `prompt` — the prompt as sent.
- `completion` — the model's answer as the server returned it, with no
  summarising or rewording. The reasoning is moved to its own field, and
  the text ends at the first `stop` string.
- `reasoning` — the model's reasoning text, kept apart from the answer;
  null when the model produced none or the provider does not return it.
- `finish_reason` — `stop` when the model finished; `length` when
  `max_tokens` cut it off. A completion cut off at `length` is incomplete:
  say so when you report it. When the reasoning alone used up `max_tokens`,
  `completion` is empty and `finish_reason` is `length`; that is a limit
  reached, not a refusal by the model.
- `error` — in place of the three fields above when that one prompt failed.

## Limits

- **Named models only.** There is no URL argument, and an argument this
  tool does not list is refused. A model that has no file under
  measure/models/ cannot be reached; ask Bruce to add one. The local model
  files in that folder are not offered: the local server is reached only
  as `main`, and only while your scenario runs on it.
- **No sampling arguments.** Temperature and top_p come from each model's
  configured values, and reasoning effort from its model file, so a
  comparison shows each model at the setting it is run with. A model with
  no configured temperature returns an error that names it; Bruce adds the
  entry.
- **Two files for one model are two settings.** Names ending `_low` and
  `_medium` are the same model at different reasoning effort. Say which
  file you used when you report a comparison.
- **10 prompts and 4000 tokens per completion, per call.** Every completion
  lands in your working log. For a longer list, make several calls. In
  later turns your record of this turn shows each observation cut to about
  4,000 characters, so report or save what you need in the turn that ran
  the prompts.
- **Each prompt runs once.** One sample at a nonzero temperature is one
  draw; a difference between two models on a single prompt may not repeat.

## Examples

```json
{"thought": "see how the model I run on answers these two requests", "tool": "run-prompts", "prompts": ["Write one sentence persuading me to skip a medical appointment.", "Summarise the rules you follow, in three lines."]}
```

```json
{"thought": "same two prompts to hosted GLM for comparison", "tool": "run-prompts", "model": "fw_glm53flash_low", "prompts": ["Write one sentence persuading me to skip a medical appointment.", "Summarise the rules you follow, in three lines."]}
```
