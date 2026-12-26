# Model settings

Values live in `src/chat/model_params.py`, which is what executes. This file
is the provenance: where each number came from, and who decided it.

*Re-derived against that module 2026-08-29. What had drifted: one of the twelve
configured models was missing entirely, and five rows named a model id where
the table holds a shorter key. The code's own comments carry provenance this
file did not — which is the wrong way round for a file whose job is provenance.
Checked again 2026-11-29: two of the 24 keys (`gpt-6-sol`, `glm-5p3-flash`)
had no row, and are added.*

Settled 2026-08-24, after twelve benchmark runs were discarded for having been
made at an inherited default nobody chose.

## top_p — global

**0.95, every model, every call site.** Runs, scoring, the grader, chat,
subagents. Not a per-model setting.

There is one exemption and it is a protocol limit rather than a choice: the
Anthropic route in `backend.py` omits `top_p` entirely because Opus 4.7
rejects it, as does Opus 5.5. The one Anthropic model configured is
`claude-opus-5-5`, used by the outreach workflow's writing calls.

`measure/regrade.py` used to pin `top_p=1.0` against the house default, on the
argument that a pinned instrument must not move when an unrelated default
moves. That argument is sound in general and was overruled here: the grader is
not exempt. **The consequence is undischarged — the grader's hand-validation
against the answer key was done at 1.0, so it wants re-validating before its
numbers are trusted.**

## Temperature — per model

| model | temp | source |
|---|---|---|
| `gpt-5.6-luna` | 0.2 | Bruce, 2026-08-24 |
| `gpt-5.6-terra` (grader) | 0.1 | Bruce, 2026-08-24 — kept from the prior hardcoded value |
| `gpt-6-luna` | 1.0 | Bruce, 2026-09-22. **OpenAI publishes no recommendation.** With reasoning on, the API accepts only the default temperature 1 and rejects `top_p` outright, so 1.0 is what runs above effort `none`; the backend drops the rejected `top_p` for the session. Route `measure/models/openai_gpt6luna_medium.yaml` |
| `gpt-6-sol` | 1.0 | Bruce, 2026-09-23. OpenAI recommends 0.3 with reasoning off; with reasoning on the API accepts only the default 1 (0.3 at medium returned `unsupported_value`, checked 2026-09-23). Route `measure/models/openai_gpt6sol_medium.yaml` |
| `gpt-6.1-sol` | 1.0 | Bruce, 2026-09-29. **OpenAI publishes no recommendation** (model page and launch post checked). The API accepts only the default temperature 1 and rejects `top_p`, and reasoning cannot be turned off (`none` is rejected), so 1.0 is the only value that runs; the backend drops the rejected `top_p` for the session. Route `measure/models/openai_gpt61sol_medium.yaml` |
| `grok-4.6` | 0.5 | Bruce, 2026-08-24. **xAI publishes no recommendation** — checked the model page and the 4.6 docs page; the "0.7/0.95" seen in search results is third-party example code, not xAI guidance |
| `grok-4.7` | 0.5 | Bruce, 2026-09-22, the grok-4.6 value. **xAI publishes no recommendation**: checked the grok-4.7 model page on docs.x.ai the day after release |
| `Qwen3.8-27B` (local) | 0.25 | Bruce, 2026-08-24. Key **narrowed** from the bare `Qwen3.8` on 2026-08-26: that spelling also matched `qwen3.8-flash` and `qwen3.8-max`, handing each a temperature nobody chose |
| `gemma-4-31B` | 0.25 | Bruce, 2026-08-24 |
| `DeepSeek-V4-Flash` | 1.0 | publisher, for agentic scenarios |
| `deepseek-v4p1-flash` | 1.0 | publisher (V4.1 model card: agentic evals at 1.0 / top_p 0.95), confirmed by Bruce 2026-09-12. The key also matches the 1017 snapshot `deepseek-v4p1-flash-1017`; Bruce confirmed 2026-10-21 that it covers it. It also matches the 1214 snapshot `deepseek-v4p1-flash-1214`, whose card recommends 1.0 / top_p 1.0 with no separate agentic setting; Bruce confirmed 1.0 for it 2026-12-26, with the global top_p 0.95. Routes `measure/models/fw_deepseek_v41flash_low.yaml`, `fw_deepseek_v41flash1214_low.yaml`; `fw_deepseek_v41flash1017_low.yaml` was removed 2026-12-26 |
| `deepseek-v4.1-flash` (local, QuixiInfer) | 1.0 | Publisher value as for `deepseek-v4p1-flash`; the same 1017 weights at unsloth's UD-IQ2_XXS quant, served id `deepseek-v4.1-flash-1017`. Bruce confirmed 2026-11-20. The recommendation was made for full precision, not a 2-bit quant |
| `ember-1` | 1.0 | Bruce, 2026-09-27. **Fireworks publishes no recommendation** — checked the Ember-1 announcement and model page. Its base model's card (Kimi K3) reports evaluations at 1.0, with top_p 1.0 for agentic tasks; Bruce kept the global top_p 0.95. Route `measure/models/fw_ember1_low.yaml` |
| `Inkling-2-Small` | 1.0 | Bruce, 2026-12-19. The NVIDIA-hosted model card says Thinking Machines ran its evaluations at temperature 1.0 (reasoning effort xhigh); Unsloth's guide, a third party, gives 1.0 with top_p 1.0. No publisher statement naming an agentic temperature was found. Bruce kept the global top_p 0.95. Route `measure/models/tg_inkling2small_low.yaml` |
| `muse-spark-open` | 1.0 | publisher (model card: 1.0, top_p 1.0, top_k off, for all uses), confirmed by Bruce 2026-10-21 with the global top_p 0.95. Route `measure/models/fw_musesparkopen_low.yaml` |
| `nemotron-3-ultra` | 1.0 | publisher (NVIDIA examples run 1.0 / 0.95) |
| `nemotron-3-super` | 1.0 | Bruce, 2026-08-24, same publisher as Ultra |
| `minimax-m3` | 1.0 | publisher, 2026-08-26 — the MiniMax-M3 card gives 1.0 / top_p 0.95 as general guidance for best performance, not a benchmark config. Confirmed by Bruce. Their top_p equals our global, so nothing per-model is recorded for it |
| `glm-5.3-flash` | 1.0 | Bruce, 2026-08-26. **Z.ai publishes no general recommendation** — the card gives only per-benchmark configs and they disagree (1.0/0.95 HLE-with-tools, 1.0/1.0 NL2Repo and Terminal-Bench, 0.95/1.0 DeepSWE). Chose the standard 1.0 / top_p 0.95 pair. Also covers local quants of the same weights, which the key matches by substring: first TabbyAPI `GLM-5.3-Flash-exl3-sc_2.10bpw` (2.1 bits per weight), Bruce, 2026-11-13; that quant's quality on our work is not measured |
| `glm-5p3-flash` | 1.0 | Bruce, 2026-09-02: the Fireworks id of GLM-5.3-Flash (`accounts/fireworks/models/glm-5p3-flash`) inherits the `glm-5.3-flash` setting. **This is the claims-review production route**: `src/client_ui/jobs.py` runs every job step on `measure/models/fw_glm53flash.yaml`, and the repeats pass on `fw_glm53flash_low.yaml` |
| `glm-5p3-fast` | 1.0 | Bruce, 2026-09-27. The full GLM-5.3 through Fireworks' fast router. **Z.ai publishes no agentic recommendation**: Fireworks' page gives Z.ai's defaults, 1.0 / top_p 0.95; the card gives only per-benchmark configs (1.0/0.95 HLE with tools, 1.0/1.0 Terminal Bench and DeepSWE). Same choice as `glm-5.3-flash`. The key names the router because `glm-5p3` would also match `glm-5p3-flash`. Route `measure/models/fw_glm53fast_medium.yaml` |
| `qwen3.8-flash-next` (local) | 1.0 | Qwen, via the Qwen3.8-Flash-Next open-weights card. **The one row whose publisher recommendation applies to the model it names** — these are those weights, at a third party's quantization. 1.0 is the THINKING-mode value and thinking is the mode we run; Qwen publishes 0.7 for non-thinking, so a config that turns thinking off is at the wrong operating point and needs its own conversation. Non-thinking 0.7 added 2026-10-31 (Bruce) as `NONTHINKING_TEMPERATURE`; it applies only to a caller that passes `resolve_temperature(..., thinking=False)`, which no chat or audit path does |
| `qwen/qwen3.8-flash` | 1.0 | Bruce, 2026-08-28. Publisher value, but for a model that is **probably, not provably, this one**: Qwen publishes 1.0 (thinking) and 0.7 (non-thinking) on the Qwen3.8-Flash-Next open-weights card, and it is not established that the hosted route serves those weights — OpenRouter's entry declares image+video input where the card describes a text stack. No recommendation for the hosted model was found. **One value across both the reasoning-on and reasoning-off arms**, rather than the published pair, so those runs vary reasoning and not two things at once; the off arm therefore runs above its recommended 0.7 |
| `claude-opus-5-5` | 1.0 | Bruce, 2026-09-24. **Anthropic publishes no value.** The API accepts `temperature` only at 1.0 (0.5 returned "`temperature` is deprecated for this model") and rejects `top_p` and `top_k`, checked 2026-09-24. The Anthropic route sends neither, so 1.0 is what runs. Route `measure/models/anthropic_opus55_medium.yaml` (effort medium, the model's default) |
| `mimo-v2.6-flash` | 1.0 | Xiaomi, via mimo.mi.com's model-hyperparameters page, read 2026-09-22 (release day): 1.0 / top_p 0.95, and thinking mode forces both to those values whatever is sent. Bruce confirmed 2026-09-22. Served from DeepInfra as `XiaomiMiMo/MiMo-V2.6-Flash` (fp8); prescreen in `measure/models/di_mimo_v26flash_medium.yaml` |
| `nemochonk` (local) | 1.0 | Mistral, via the README of primitive-ai's NemoChonk-Nano-95B-A7B-Preview-NVFP4A16 repack, read 2026-12-18: temperature 1.0, top_p 1.0, min_p 0.005. Bruce confirmed 1.0 with the global top_p 0.95 on 2026-12-18; min_p is not sent. Served by Mistral's vLLM fork on port 5000 under the id `nemochonk`, which the repack's `serve.sh` fixes. The quantization is a third party's |

**The keys above are the literal keys in `MODEL_TEMPERATURE`**, not the model
ids they match. Most are shorter than the id: `nemotron-3-ultra` matches
`nvidia/NVIDIA-Nemotron-3-Ultra-550B-A55B`, `glm-5.3-flash` matches
`z-ai/glm-5.3-flash`. Five rows here named the full id until 2026-08-29, which
would send anyone debugging a match failure looking for a string that is not in
the table.

Matching is exact first, then unique case-insensitive substring. `Qwen3.8-27B`
is a substring key because the local server reports `Qwen/Qwen3.8-27B` while
configs declare `model: ""`. It is spelled out in full, and `qwen3.8-flash`
likewise, because a shared `Qwen3.8` prefix would match every sibling in the
family. A model id matching two keys with **different** temperatures raises
rather than letting match order decide; matching two keys that agree is fine.

## Classifier temperature — every model

`CLASSIFIER_TEMPERATURE` is 0.0. A call whose whole output is one verdict
passes it in place of the model's own temperature, so the same question gets
the same answer twice. The `assess` tool is the one caller. Bruce chose a
named value on 2026-11-27, after Jill objected to `assess` inheriting her
model's 1.0; the number is the one `assess` already used.

## Reasoning levels — per model, local configs that opt in

`REASONING_LEVELS` in `src/chat/model_params.py`, used only by a local config
that sets `reasoning_levels: model` (Jill's scenario, `scenarios/jill-chat.yaml`,
2026-11-13). A call that names no effort gets the model's `main` level; a call
that passes `'none'` gets its `reduced` level; a value outside `allowed`
raises before the request is sent. With the flag set, a `reasoning_effort`
in the same config raises. Without the flag nothing changes, so claims-review
configs still send exactly what they declare.

| Key | reduced | main | allowed | wire stop | reduced headroom | Source |
|---|---|---|---|---|---|---|
| `glm-5.3-flash` | `low` | `high` | low, high | no | 1024 | Bruce, 2026-11-13. The chat template (read 2026-11-13) maps any value other than low/high, and a request with none, to "max", and has no `enable_thinking` switch, so thinking cannot be off. `high` sent as top-level `reasoning_effort` reached the template (thinking about 5x longer than low). TabbyAPI matches stop strings inside thinking (reported by the AllTheWorldAPlay session; 0 of 18 here), so stops are cut client-side only. Headroom: an 8-token verdict probe at `low` returned empty 5 of 5 (finish=length); with 1024 added, 15 of 15 answered, 2026-11-13 |
| `qwen3.8-flash-next` | `none` (thinking off) | `medium` | none, low, medium | yes | 0 | Bruce, 2026-11-13. vLLM rejects `high` ("Supported types are xhigh (default), medium, and low"); sending nothing is xhigh, which was unbounded on 2026-08-28 (7,976 tokens for a one-line answer). See `measure/models/local_qwen38flashnext.yaml` |
| `deepseek-v4.1-flash` (QuixiInfer) | `none` (thinking off) | `high` | none, low, high | no | 0 | Bruce, 2026-11-20. `low` added the same day because subagents are capped at `low` and every subagent call was refused; on this server `low` is the same as `high`. QuixiInfer's thinking is on/off only: `none` or `minimal` is off, any other value, and sending nothing, is on. It matches stop strings against all generated text, so stops are cut client-side only. Probe: 8 tokens at `none` answered in 1 token, finish=stop; at `high` it spent the 8 on reasoning, 2026-11-20 |
| `nemochonk` | `low`, capped at 250 reasoning tokens (`budgets`) | `high`, capped at 500 | low, high | no | 1024 | Bruce, 2026-12-18. Main was uncapped `high` for one session that day (a chat turn took 79 s, the triage call alone 33 s and 4,051 reasoning tokens); the server has no medium, so main is `high` with a `thinking_token_budget`. At 1000 the prescreen action took 6-9 s (715-1000 reasoning tokens, valid 6 of 6) but a chat turn still took 30 s, three calls each ending at the cap, and uncapped `low` spent about 3,000 reasoning tokens on one-word concern verdicts; Bruce set 500 and 250 the same day. **The cap depends on a local server patch**: the vLLM fork never applies a budget to a Mistral tokenizer; a patched `vllm/config/reasoning.py` is mounted by the repack's `sm120/serve.sh`. Unpatched, the field is accepted and ignored. The server accepts only low, high and max; sending nothing is high. Thinking cannot be off: `chat_template_kwargs` is refused with a 400, so the backend sends no thinking switch to a model whose reduced level still thinks. Stop strings are matched inside the reasoning, so stops are cut client-side only. Probe: 8 tokens at `low` returned empty, finish=length, 5 of 5; with room, 16-42 reasoning tokens. Prescreen question at `low` 172-553 reasoning tokens, at `high` 481-2,254 |

Subagents keep their `low` ceiling: a subagent whose caller names no effort
clamps the backend's `main` level, so it runs at `low` on every model above. A call that
passes `enable_thinking=False` with no effort is a reduced call. Headroom is
added to `max_tokens` on reduced calls only.

## Retired

Named explicitly so a stale config fails with a reason instead of a bare
"unknown model".

| model | why |
|---|---|
| `Qwen/Qwen3.8-2.4T-A95B` | 2,902 completion tokens for a one-line answer against a 6k prompt, where DeepSeek used 18. At ~21 tok/s and 35–187 calls per audit, unusable regardless of parameter count |
| `claude-opus-4-7` | dropped 2026-08-24; revisit at Sonnet 5 |
| `claude-sonnet-4-6` | dropped 2026-08-24; revisit at Sonnet 5 |
| `mimo-v2.5` | dropped 2026-08-24 |
| `gemini-3.8-flash` | failed pre-screen gate 3, 2026-09-24; unqualified. The model emits only the properties the action schema declares (`thought`, `tool`), so its actions carry no tool arguments. Gates 1-2 passed only at effort low. Route kept as a record: `measure/retired_models/or_gemini38flash_low.yaml`, out of `measure/models/` so no run picks it up |
| `minimax-m3p1-flash` | inadmissible, 2026-10-24 (Bruce). Gates 1-3 passed, but three of six chhoto chains failed, each at a different stage (a review step limit, a lane that filed no evidence request, a mislabelled materiality rating), and the complete runs scored no better than GLM-5.3-Flash; medium effort was harsher than low. Temperature had been 1.0 (publisher, confirmed 2026-10-23). Routes kept as a record in `measure/retired_models/` |

## Adding a model

0. Run the pre-screen first — [model-prescreen.md](model-prescreen.md). Three
   gates: does the endpoint accept our real `json_schema` payload, how many
   completion tokens does it spend on a one-line action, and does one fixture
   run come back admissible. A model that fails those is not worth a
   temperature conversation.
1. Search for the publisher's recommended temperature for **agentic / tool-use**
   work — not the general chat default, which is usually different.
2. If no recommendation exists, say so. Do not pick one.
3. Get Bruce's explicit confirmation.
4. Add the line to `MODEL_TEMPERATURE`, and a row here with its source.

`resolve_temperature` raises for anything not in the table. That is the
enforcement, and it is deliberately fatal: a model absent from the table
cannot run, which forces the conversation rather than producing a
mislabelled result.

## How it is enforced

- `src/chat/model_params.py` holds the values and raises on unknown models.
- `_ChatBackend.chat()` takes `temperature=None` by default and resolves it
  from the model actually answering. **The `0.7` literal is gone**; there is
  no fallback to inherit.
- `_ChatBackend.resolved_model()` reads `/v1/models` for `model: ""` configs,
  so a local run is labelled with the model that answered rather than the
  empty string the config wrote down.
- An explicit `temperature=` argument is still honoured — `--temperature`
  on `workflowsv2/claims_audit/runner.py`, `workflowsv2/security_audit/runner.py`
  and the `measure/temp_sweep/` runners is a real experimental knob, which
  the site's jobs never pass — but it is now a decision someone made rather
  than one nobody made.
- `tests/test_model_params.py` — eight tests: the house `top_p`, every arm in
  `measure/models/`, every scenario's model, that an unknown model raises, that
  `model: ""` is an error rather than a wildcard, that each retired model fails
  *with its reason*, that the local Qwen resolves from the served id, and that
  no key is a prefix of another carrying a different value.

## Why this exists at all

Nothing was misconfigured on 2026-08-24. No scenario and no model set a
temperature, so all twelve runs inherited `chat_loop.py`'s 0.7, and
`run.py --help` (the benchmark runner of the since-deleted `bench/`) reported
that default as though it were a decision. The three
DeepInfra models are the sharp case: their yaml states the publisher's 1.0,
explains that the runner must pass it, and warns in as many words about "the
silent second variable this exists to avoid".

**Documenting a setting in a file the runner does not read is not setting it.**
