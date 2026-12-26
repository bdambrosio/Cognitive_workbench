"""Sampling parameters, keyed by model. The single source of truth.

WHY THIS FILE EXISTS. On 2026-08-24 twelve benchmark runs were made at
temperature 0.7 and thrown away. Nothing was misconfigured: no scenario and no
model set a temperature, so every one of them inherited the code default, and
`run.py --help` reported that default as though it were a decision. The three
DeepInfra models are the sharp case — their yaml states the publisher's 1.0,
explains that the runner must pass it, and warns in as many words about "the
silent second variable this exists to avoid". All true, all in the file, none
of it executed.

**Documenting a setting in a file the runner does not read is not setting it.**

So the values live here, in code, on the path every call takes, and
`resolve_temperature` RAISES for a model it does not know. There is
deliberately no fallback: a model absent from the table cannot run at all,
which is what forces the conversation instead of producing a mislabelled row.

ADDING A MODEL IS NOT A CODE CHANGE YOU MAKE ALONE. Search for the
publisher's recommended temperature for agentic/tool-use work, and get
explicit confirmation before adding a line. Where no recommendation exists
(xAI publishes none for grok-4.6), say so and ask rather than picking.
Provenance for every value below is in `docs/model-settings.md`.
"""

from __future__ import annotations

from typing import Dict, List

# ---------------------------------------------------------------------------
# GLOBAL. Every model, every call site: runs, scoring, the grader, chat,
# subagents. Not a per-model setting and not overridable by convention — the
# grader's old `top_p=1.0` pin was removed rather than kept as an exception.
# Route 1 (Anthropic) omits top_p entirely because Opus 4.7 and Opus 5.5
# reject it; that is a protocol limit, not an exemption.
# ---------------------------------------------------------------------------
TOP_P: float = 0.95

# ---------------------------------------------------------------------------
# PER-MODEL TEMPERATURE. Settled 2026-08-24. Sources in docs/model-settings.md.
#
# Keys are matched against the served / configured model id: exact first, then
# unique case-insensitive substring. `Qwen3.8-27B` is a substring key because
# the local server reports `Qwen/Qwen3.8-27B` while models declare
# `model: ""`. It is spelled out in full rather than as `Qwen3.8`, which would
# also match every cloud sibling of that family and hand each one a
# temperature nobody chose.
# ---------------------------------------------------------------------------
MODEL_TEMPERATURE: Dict[str, float] = {
    # Cloud, closed.
    "gpt-5.6-luna": 0.2,
    "gpt-5.6-terra": 0.1,      # the pinned grader; NOT exempt from TOP_P
    # gpt-6-luna (OpenAI, direct). OpenAI publishes no recommendation, and with
    # reasoning on the API accepts only the default temperature 1 and rejects
    # top_p outright (checked 2026-09-22), so 1.0 is what runs at any effort
    # above none. Bruce chose 1.0 on 2026-09-22.
    "gpt-6-luna": 1.0,
    # gpt-6-sol (OpenAI, direct). OpenAI recommends 0.3 with reasoning off; with
    # reasoning on the API accepts only the default 1 (0.3 at medium returned
    # unsupported_value, checked 2026-09-23). Bruce chose 1.0 on 2026-09-23.
    "gpt-6-sol": 1.0,
    # gpt-6.1-sol (OpenAI, direct; released 2026-09-29). OpenAI publishes no
    # recommendation. The API accepts only the default temperature 1 (0.3 at
    # medium returned unsupported_value) and rejects top_p, and reasoning
    # cannot be turned off (effort `none` rejected), checked 2026-09-29.
    # Bruce chose 1.0 on 2026-09-29.
    "gpt-6.1-sol": 1.0,
    "grok-4.6": 0.5,           # xAI publishes no agentic recommendation
    # grok-4.7 (released 2026-09-21). xAI's model page publishes no
    # temperature, as for 4.6; Bruce chose 0.5 on 2026-09-22, the 4.6 value.
    "grok-4.7": 0.5,
    # claude-opus-5-5 (Anthropic, direct). Anthropic publishes no value: the
    # API accepts temperature only at 1.0 and rejects any other value, and
    # rejects top_p and top_k (checked 2026-09-24). The Anthropic route sends
    # neither, so the model runs at 1.0. Bruce chose 1.0 on 2026-09-24.
    "claude-opus-5-5": 1.0,
    # Local.
    #
    # NARROWED 2026-08-26 from the bare `Qwen3.8`. That key matched every
    # cloud sibling — qwen3.8-flash, qwen3.8-max — which then resolved to this
    # 0.25 and never raised. A temperature nobody chose, arriving through a
    # coincidence of spelling, is the exact failure this module exists to
    # prevent, and a matching key does not trip the guard the way a missing
    # one does. Qwen's own card recommends 1.0 for thinking mode, so it was
    # not a near miss either.
    #
    # Still a substring, so it covers both the id the local server reports
    # and the OpenRouter spelling of the same weights (`qwen/qwen3.8-27b`).
    "Qwen3.8-27B": 0.25,
    "gemma-4-31B": 0.25,
    # OSS cloud, at their publishers' agentic recommendation.
    #
    # KEYS ARE PROVIDER-SPELLING-AGNOSTIC ON PURPOSE. The same weights ship
    # under different ids depending on the route — DeepInfra serves
    # `nvidia/NVIDIA-Nemotron-3-Ultra-550B-A55B`, OpenRouter serves
    # `nvidia/nemotron-3-ultra-550b-a55b`. Keying on the full id meant an
    # model that had a temperature under one route had none under another,
    # which the guard test caught on the first run.
    "DeepSeek-V4-Flash": 1.0,
    # DeepSeek-V4.1-Flash on Fireworks (accounts/fireworks/models/
    # deepseek-v4p1-flash). The V4.1 model card (read 2026-09-10) gives
    # temperature 1.0 and top_p 0.95 for its agentic evals. Bruce confirmed
    # 2026-09-12. `v4p1` does not match the V4 key above. The key also
    # matches the 1017 snapshot (deepseek-v4p1-flash-1017); Bruce confirmed
    # on 2026-10-21 that it covers that snapshot too. It also matches the 1214
    # snapshot (deepseek-v4p1-flash-1214), whose card (read 2026-12-26)
    # recommends temperature 1.0 and top_p 1.0; Bruce confirmed 1.0 for it on
    # 2026-12-26, with the global top_p.
    "deepseek-v4p1-flash": 1.0,
    # The same 1017 weights served locally by QuixiInfer (port 5000, unsloth
    # UD-IQ2_XXS GGUF), which reports the id `deepseek-v4.1-flash-1017`; the
    # Fireworks key above does not match it (`p1` is not `.1`). Publisher
    # value as above. Bruce confirmed 1.0 on 2026-11-20. The recommendation
    # was made for full precision, not a 2-bit quant.
    "deepseek-v4.1-flash": 1.0,
    # Ember-1 on Fireworks (accounts/fireworks/models/ember-1), Fireworks'
    # retraining of Kimi K3 for shorter reasoning. NO PUBLISHER RECOMMENDATION
    # EXISTS: the Fireworks announcement and model page give none (checked
    # 2026-09-27). Kimi K3's card reports its evaluations at 1.0, top_p 1.0 for
    # agentic tasks. Bruce chose 1.0 with the global top_p 0.95 on 2026-09-27.
    "ember-1": 1.0,
    # Muse Spark Open on Fireworks (accounts/fireworks/models/muse-spark-open),
    # Meta's open-weights model of 2026-10-15. Its model card recommends
    # temperature 1.0, top_p 1.0, top_k off, one setting for all uses (read
    # 2026-10-21). Bruce confirmed 1.0 with the global top_p 0.95 on
    # 2026-10-21. The key does not match the closed `muse-spark-1.3`.
    "muse-spark-open": 1.0,
    # Inkling 2 Small on Together (thinkingmachines/Inkling-2-Small). The
    # NVIDIA-hosted model card says Thinking Machines ran its evaluations at
    # temperature 1.0; no statement naming an agentic temperature was found
    # (searched 2026-12-19). Bruce confirmed 1.0 with the global top_p 0.95
    # on 2026-12-19. The key does not match Inkling-2-Mini.
    "Inkling-2-Small": 1.0,
    "nemotron-3-ultra": 1.0,
    "nemotron-3-super": 1.0,
    # MiniMax publishes 1.0 / top_p 0.95 as general guidance rather than as a
    # benchmark config. top_p is not recorded here — theirs happens to equal
    # the global, and TOP_P stays a single value with no per-model override.
    "minimax-m3": 1.0,
    # NO PUBLISHER RECOMMENDATION EXISTS for this one. The card gives only
    # per-benchmark configurations and they disagree (1.0/0.95 HLE-with-tools,
    # 1.0/1.0 NL2Repo and Terminal-Bench, 0.95/1.0 DeepSWE). Bruce chose the
    # 1.0 / top_p 0.95 pair on 2026-08-26 — the same category of decision as
    # grok-4.6's 0.5, not a publisher value.
    #
    # The key must stay `glm-5.3-flash` and not shorten to `glm-5.3`: a
    # `glm-5.3` key would ALSO match this model id, and two matching keys with
    # different values raise. Adding the full GLM-5.3 later means keeping both
    # keys spelled out.
    "glm-5.3-flash": 1.0,
    # The same model served by Fireworks under its own id
    # (accounts/fireworks/models/glm-5p3-flash). Bruce confirmed 2026-09-02
    # that the Fireworks route inherits the GLM-5.3-Flash setting.
    "glm-5p3-flash": 1.0,
    # The full GLM-5.3 (not Flash), through Fireworks' fast router
    # (accounts/fireworks/routers/glm-5p3-fast). NO PUBLISHER RECOMMENDATION
    # for agentic work: Fireworks' page gives Z.ai's defaults, 1.0 / top_p
    # 0.95, and the card only per-benchmark configs (1.0/0.95 HLE with tools,
    # 1.0/1.0 Terminal Bench and DeepSWE). Bruce chose 1.0 with the global
    # top_p on 2026-09-27, as for Flash. The key names the router, not
    # `glm-5p3`, which would also match `glm-5p3-flash`.
    "glm-5p3-fast": 1.0,
    # Qwen3.8-Flash on OpenRouter (`qwen/qwen3.8-flash`). Bruce confirmed 1.0
    # on 2026-08-28, for BOTH the reasoning-on and reasoning-off arms.
    #
    # PROVENANCE IS WEAKER THAN THE OTHER OSS ROWS AND THE DIFFERENCE MATTERS.
    # Qwen publishes 1.0 (thinking) and 0.7 (non-thinking) on the
    # Qwen3.8-Flash-Next open-weights card. It is NOT established that the
    # hosted route serves those weights: OpenRouter's entry declares
    # image+video input and the card describes a text stack, and no
    # recommendation for the hosted model was found. So 1.0 is the publisher's
    # number for a model that is probably, not provably, this one.
    #
    # WHY ONE VALUE ACROSS BOTH ARMS rather than the published pair. The arms
    # exist to measure what turning reasoning off costs. Running them at 1.0
    # and 0.7 would vary two things at once and attribute nothing. The
    # reasoning-off arm therefore runs above its recommended 0.7, and that is
    # a deliberate trade recorded in docs/model-settings.md.
    #
    # The key must stay `qwen3.8-flash` and not shorten to `qwen3.8`: that
    # would also match Qwen3.8-27B and qwen3.8-max, which is the exact
    # coincidence-of-spelling failure the 2026-08-26 narrowing above fixed.
    # NARROWED 2026-08-28 from the bare `qwen3.8-flash`, which is a substring
    # of the local `primitive-ai/Qwen3.8-Flash-Next-NVFP4` below and silently
    # captured it. Both wanted 1.0, so nothing raised — which is the worse
    # failure: it would have worked by accident until the day the two models
    # wanted different values. Spelled with the `qwen/` prefix so it matches
    # the OpenRouter id and nothing else.
    "qwen/qwen3.8-flash": 1.0,
    # Qwen3.8-Flash-Next, run locally in vLLM as primitive-ai's NVFP4 repack.
    # Bruce confirmed 1.0 on 2026-08-28.
    #
    # THIS IS THE ONE ROW WHOSE PUBLISHER RECOMMENDATION ACTUALLY APPLIES TO
    # THE MODEL IT NAMES. Qwen's Qwen3.8-Flash-Next card publishes 1.0 /
    # top_p 0.95 / top_k 20 for thinking mode, and these are those weights.
    # The hosted `qwen/qwen3.8-flash` row borrows the same card without it
    # being established that the two serve the same artifact; this one does
    # not have to borrow. The quantization is a third party's, the weights
    # are Qwen's.
    #
    # 1.0 is the THINKING-mode value, which is the mode we run: the audit
    # yaml sets reasoning_effort low, not off. Qwen publishes 0.7 for
    # non-thinking, so a config that ever turns thinking off is at the wrong
    # operating point and needs its own conversation, not a silent reuse of
    # this number.
    "qwen3.8-flash-next": 1.0,
    # Xiaomi MiMo-V2.6-Flash on DeepInfra (XiaomiMiMo/MiMo-V2.6-Flash, fp8).
    # Xiaomi's hyperparameter page (read 2026-09-22, release day) gives
    # temperature 1.0 and top_p 0.95, and says thinking mode forces both to
    # those values whatever is sent. Bruce confirmed 2026-09-22. The key does
    # not match the retired `mimo-v2.5`.
    "mimo-v2.6-flash": 1.0,
    # NemoChonk-Nano 95B (primitive-ai's NVFP4A16 repack of Mistral's weights),
    # run locally in Mistral's vLLM fork on port 5000, which reports the id
    # `nemochonk` (fixed in the repack's serve.sh). The repack's README gives
    # Mistral's recommendation as temperature 1.0, top_p 1.0, min_p 0.005
    # (read 2026-12-18). Bruce confirmed 1.0 with the global top_p 0.95 on
    # 2026-12-18; min_p is not sent. The quantization is a third party's.
    "nemochonk": 1.0,
}

# ---------------------------------------------------------------------------
# NON-THINKING TEMPERATURE. Used only by a caller that turns thinking off and
# says so: resolve_temperature(model_id, thinking=False). Matching is the same
# as MODEL_TEMPERATURE. A model with no entry here raises for a non-thinking
# call rather than borrowing its thinking value.
#
# No existing caller passes thinking=False, so every current call, including
# the chat backend's per-request thinking-off calls, still resolves through
# MODEL_TEMPERATURE as before.
# ---------------------------------------------------------------------------
NONTHINKING_TEMPERATURE: Dict[str, float] = {
    # Qwen's Qwen3.8-Flash-Next open-weights card publishes 0.7 for
    # non-thinking mode (the 1.0 in MODEL_TEMPERATURE is its thinking value).
    # Bruce confirmed 2026-10-31, for the holiday door greeter.
    "qwen3.8-flash-next": 0.7,
}

# ---------------------------------------------------------------------------
# REASONING LEVELS. Used only by a local config that sets
# `reasoning_levels: model` (Jill's scenario, 2026-11-13). Every other config
# keeps sending what it declares, so nothing here changes the claims review.
#
# A call site asks for one of two things: its default (reasoning_effort None),
# which resolves to `main`, or less reasoning (reasoning_effort 'none'), which
# resolves to `reduced`. An explicit level is kept. A resolved value not in
# `allowed` raises, because on these servers an unknown value does not fail:
# it becomes the most expensive setting. `wire_stop` False means stop strings
# are applied only client-side, never sent in the request. `reduced_headroom`
# is added to max_tokens on a reduced call: callers budget those calls for no
# thinking (some for 8 tokens), and a model whose reduced level still thinks
# spends that budget before it answers. `budgets`, where present, maps a
# level to a cap on reasoning tokens, sent as thinking_token_budget when the
# caller names none.
#
# Matching is the same as MODEL_TEMPERATURE. A served model with no entry
# raises when the flag is set. Provenance in docs/model-settings.md.
# ---------------------------------------------------------------------------
# ---------------------------------------------------------------------------
# CLASSIFIER TEMPERATURE. For a call whose whole output is one verdict, such
# as the true/false answer of the `assess` tool. It applies to every model and
# replaces the model's own temperature for that call: a verdict should be the
# same when the same question is asked twice, and a model's agentic
# temperature (1.0 for several above) makes it vary. The caller passes this
# constant; it does not write a number.
#
# Bruce chose a named value here on 2026-11-27, on Jill's objection to
# `assess` inheriting her model's 1.0. The value is the 0.0 `assess` already
# used, so no call changed.
# ---------------------------------------------------------------------------
CLASSIFIER_TEMPERATURE: float = 0.0

REASONING_LEVELS: Dict[str, Dict[str, object]] = {
    # GLM-5.3-Flash, any local quant (first: TabbyAPI, EXL3 sc_2.10bpw,
    # 2026-11-13). Its chat template accepts only low and high; any other
    # value, and sending nothing, become "max". It has no enable_thinking
    # switch, so thinking cannot be turned off. TabbyAPI matches stop strings
    # inside the thinking, so stops are not sent. Bruce chose low/high on
    # 2026-11-13. Headroom: an 8-token probe at low returned empty with
    # finish=length 5 of 5 times (34-47 reasoning chars), 2026-11-13.
    "glm-5.3-flash": {"reduced": "low", "main": "high",
                      "allowed": ("low", "high"), "wire_stop": False,
                      "reduced_headroom": 1024},
    # Qwen3.8-Flash-Next on vLLM. The server rejects high ("Supported types
    # are xhigh (default), medium, and low"), and sending nothing is xhigh.
    # 'none' is sent as enable_thinking false (thinking off). Bruce chose off
    # and medium on 2026-11-13.
    "qwen3.8-flash-next": {"reduced": "none", "main": "medium",
                           "allowed": ("none", "low", "medium"),
                           "wire_stop": True, "reduced_headroom": 0},
    # DeepSeek-V4.1-Flash-1017 on QuixiInfer. Thinking is on or off only:
    # reasoning_effort 'none' or 'minimal' is off, any other value is on, and
    # sending nothing is on. QuixiInfer matches stop strings against all
    # generated text, so stops are not sent. An 8-token probe at 'none'
    # answered in 1 token, finish=stop, 2026-11-20. Bruce confirmed off and
    # on ('high') on 2026-11-20. 'low' is allowed because subagents are capped
    # at 'low' (Subagent.max_reasoning_effort); here it is the same as 'high'.
    # Bruce added it 2026-11-20 after every subagent call was refused.
    "deepseek-v4.1-flash": {"reduced": "none", "main": "high",
                            "allowed": ("none", "low", "high"),
                            "wire_stop": False,
                            "reduced_headroom": 0},
    # NemoChonk-Nano 95B on Mistral's vLLM fork (served id `nemochonk`). The
    # server accepts only low, high and max ("reasoning_effort should be one
    # of ['low', 'high', 'max']"); sending nothing is high. Thinking cannot be
    # turned off: it refuses chat_template_kwargs with a 400 ("chat_template
    # is not supported for Mistral tokenizers"), so the backend sends no
    # thinking switch to a model whose reduced level still thinks. Stop
    # strings are matched inside the reasoning (a stop of "prime" ended a call
    # mid-thought with no content), so stops are not sent. Headroom: an
    # 8-token probe at low returned empty with finish=length 5 of 5 times;
    # with room it used 16-42 reasoning tokens. `max` is left out because
    # no caller can ask for it. Probed and confirmed by Bruce 2026-12-18.
    # Main was uncapped `high` for one session the same day: a chat turn took
    # 79 s (triage alone 33 s, 4,051 reasoning tokens). There is no medium, so
    # Bruce chose `high` capped at 1000 reasoning tokens (`budgets`, sent as
    # thinking_token_budget). With the cap the prescreen action took 6-9 s,
    # reasoning 715-1000 tokens, schema-valid 6 of 6. THE CAP DEPENDS ON A
    # LOCAL SERVER PATCH: this vLLM fork looks for "[THINK]" as text tokens
    # and never applies a budget to a Mistral tokenizer. The patched
    # vllm/config/reasoning.py is mounted by the repack's sm120/serve.sh
    # (reasoning_control_tokens.py). Without it the server accepts the field
    # and ignores it, and main is uncapped high again.
    # Lowered to 500 the same day, and `low` capped at 250 (Bruce): at 1000
    # a chat turn still took 30 s, three calls each ending at the cap, and
    # uncapped `low` spent 2,902 and 3,110 reasoning tokens (25 s each) on
    # one-word concern verdicts.
    "nemochonk": {"reduced": "low", "main": "high",
                  "allowed": ("low", "high"), "wire_stop": False,
                  "reduced_headroom": 1024,
                  "budgets": {"high": 500, "low": 250}},
}

# Retired deliberately, so a stale config naming one fails with a reason
# rather than a bare "unknown model".
RETIRED: Dict[str, str] = {
    "Qwen/Qwen3.8-2.4T-A95B":
        "dropped 2026-08-24: 2,902 completion tokens for a one-line answer; "
        "too slow for a call-heavy agent",
    "claude-opus-4-7":   "dropped 2026-08-24; revisit at Sonnet 5",
    "claude-sonnet-4-6": "dropped 2026-08-24; revisit at Sonnet 5",
    "mimo-v2.5":         "dropped 2026-08-24",
    "gemini-3.8-flash":
        "failed pre-screen gate 3 2026-09-24, unqualified: emits only the "
        "action schema's declared properties, so no tool arguments",
    "minimax-m3p1-flash":
        "inadmissible 2026-10-24 (Bruce): three of six chhoto chains failed, "
        "each at a different stage; no better than GLM-5.3-Flash when complete",
}


class UnknownModel(RuntimeError):
    """Raised for a model with no configured temperature.

    Deliberately fatal. The alternative — falling back to some default — is
    exactly the failure this module was written after.
    """


def _candidates(model_id: str, table: Dict[str, float]) -> List[str]:
    m = (model_id or "").strip()
    if not m:
        return []
    if m in table:
        return [m]
    low = m.lower()
    # Longest key first so a specific key beats a general one.
    return [k for k in sorted(table, key=len, reverse=True)
            if k.lower() in low]


def resolve_temperature(model_id: str, thinking: bool = True) -> float:
    """Temperature for `model_id`. Raises UnknownModel if it is not configured.

    `thinking=False` looks the model up in NONTHINKING_TEMPERATURE instead of
    MODEL_TEMPERATURE, and raises if it has no entry there.

    `model_id` must be a real identity — the configured model for a cloud
    endpoint, or the id the local server reports for `model: ""`. Passing the
    empty string is itself an error: "whatever is being served" is not a model
    and cannot carry a setting.
    """
    m = (model_id or "").strip()
    if not m:
        raise UnknownModel(
            "no model id: a local config with model:\"\" must be resolved "
            "against the server's /v1/models before a temperature can be "
            "chosen. 'Whatever is served' is not a model.")
    for retired, why in RETIRED.items():
        if retired.lower() in m.lower():
            raise UnknownModel(f"{m!r} is retired — {why}")
    table = MODEL_TEMPERATURE if thinking else NONTHINKING_TEMPERATURE
    hits = _candidates(m, table)
    if not hits:
        if not thinking:
            raise UnknownModel(
                f"no non-thinking temperature configured for {m!r}. Add one to "
                f"NONTHINKING_TEMPERATURE (publisher value + Bruce's "
                f"confirmation). Known: {sorted(NONTHINKING_TEMPERATURE)}")
        raise UnknownModel(
            f"no temperature configured for {m!r}. Adding one requires the "
            f"publisher's recommended agentic temperature and Bruce's "
            f"confirmation — see src/chat/model_params.py and "
            f"docs/model-settings.md. Known: {sorted(MODEL_TEMPERATURE)}")
    if len(hits) > 1 and len({table[h] for h in hits}) > 1:
        raise UnknownModel(
            f"{m!r} matches several keys with different temperatures "
            f"({ {h: table[h] for h in hits} }). Make the key "
            f"unambiguous rather than letting match order decide.")
    return table[hits[0]]


def resolve_reasoning_levels(model_id: str) -> Dict[str, object]:
    """REASONING_LEVELS entry for `model_id`. Raises UnknownModel if absent."""
    m = (model_id or "").strip()
    hits = _candidates(m, REASONING_LEVELS)
    if len(hits) != 1:
        raise UnknownModel(
            f"no single reasoning-levels entry for {m!r} (matches: {hits}). "
            f"A config with reasoning_levels: model needs one; add it to "
            f"REASONING_LEVELS with Bruce's confirmation. "
            f"Known: {sorted(REASONING_LEVELS)}")
    return REASONING_LEVELS[hits[0]]


def is_configured(model_id: str) -> bool:
    """True if `model_id` resolves. For tests and pre-flight checks."""
    try:
        resolve_temperature(model_id)
        return True
    except UnknownModel:
        return False
