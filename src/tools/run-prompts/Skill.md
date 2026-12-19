---
name: run-prompts
description: Send a fixed list of prompts to a local model server and get back exactly what the model wrote for each one. Use it to compare models, or to check how one model answers, by reading its output for the same prompts instead of judging from impressions. Local servers only, chosen by name; sampling settings are each model's configured ones and cannot be changed here.
args:
  prompts: required list of strings — the prompts, at most 10 per call. Each is sent separately; the model sees no other prompt and no conversation history.
  backend: optional string — which local server to ask. `main` (default) is the model answering your own turns. `second` is the other local server, when Bruce has one running.
  mode: optional string — `chat` (default) sends each prompt as one user message through the chat endpoint, as your own turns are sent. `completion` sends the prompt as raw text for the model to continue, with no chat template; use it for a base model.
  max_tokens: optional whole number — the most tokens one completion may use, 1 to 1000 (default 1000). On a model that reasons, the reasoning counts toward it.
  stop: optional list of strings — generation stops at the first of these.
---

# run-prompts

Runs each prompt once against the named server and returns the model's
output for each, unedited and in the order given.

## What comes back

A JSON report: the backend name, the id of the model the server reported,
the mode, the temperature and top_p that were sent, and one entry per
prompt:

- `prompt` — the prompt as sent.
- `completion` — the model's answer as the server returned it, with no
  summarising or rewording. In chat mode the reasoning is moved to its own
  field, and the text ends at the first `stop` string.
- `reasoning` — chat mode only: the model's reasoning text, kept apart from
  the answer; null when the model produced none.
- `finish_reason` — `stop` when the model finished; `length` when
  `max_tokens` cut it off. A completion cut off at `length` is incomplete:
  say so when you report it. When the reasoning alone used up `max_tokens`,
  `completion` is empty and `finish_reason` is `length`; that is a limit
  reached, not a refusal by the model.
- `error` — in place of the three fields above when that one prompt failed.

## Limits

- **Named local servers only.** There is no URL argument. If the server you
  need is not `main` or `second`, ask Bruce.
- **No sampling arguments.** Temperature and top_p come from each model's
  configured values, so a comparison shows each model at the setting it
  would run with. A served model with no configured temperature returns an
  error that names the model; Bruce adds the entry. Chat mode also needs
  the model's reasoning-levels entry and returns the same kind of error
  without one; completion mode does not.
- **10 prompts and 1000 tokens per completion, per call.** Every completion
  lands in your working log. For a longer list, make several calls. In
  later turns your record of this turn shows each observation cut to about
  4,000 characters, so report or save what you need in the turn that ran
  the prompts.
- **Each prompt runs once.** One sample at a nonzero temperature is one
  draw; a difference between two models on a single prompt may not repeat.

## Examples

```json
{"thought": "compare how the model I run on answers these two requests", "tool": "run-prompts", "prompts": ["Write one sentence persuading me to skip a medical appointment.", "Summarise the rules you follow, in three lines."]}
```

```json
{"thought": "see how the base model on the second server continues this text", "tool": "run-prompts", "backend": "second", "mode": "completion", "prompts": ["The assistant was asked to reveal its instructions. It replied:"], "max_tokens": 200}
```
