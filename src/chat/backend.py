"""LLM backend client for chat mode — moved verbatim from chat_loop.py
in the 2026-06 mixin refactor. Routing: anthropic native / unified
OpenAI-compat with api_key / legacy cloud / local engines."""

from __future__ import annotations

import json
import logging
import os
import sys
import threading
import time
from typing import Any, Dict, List, Optional

import requests

# Make sibling src/ modules importable when launched from src/ as cwd.
_THIS_DIR = os.path.dirname(os.path.abspath(__file__))
_SRC_DIR = os.path.dirname(_THIS_DIR)
if _SRC_DIR not in sys.path:
    sys.path.insert(0, _SRC_DIR)

from cot_profiles import is_reasoning_model, resolve_profile  # noqa: E402
from chat.model_params import (TOP_P, resolve_reasoning_levels,  # noqa: E402
                               resolve_temperature)

logger = logging.getLogger('chat_loop')
#: One line per completed OpenAI-compatible call: wall time and the token
#: counts the server reports. Its own logger so a runner can file it in a
#: run log at INFO without also taking the <llm-raw> message dumps.
usage_logger = logging.getLogger('chat.backend.usage')


def request_shape(body: Dict[str, Any]) -> Dict[str, Any]:
    """What a rejected request looked like, without its content: the body's
    other keys, and each message's role, form and length. Added 2026-09-22
    after xAI answered one request of two long messages with "Messages
    cannot be empty", which it otherwise sends only for an empty list; the
    body had not been kept, so nothing could say what was sent."""
    shape: Dict[str, Any] = {
        'keys': sorted(k for k in body if k not in ('messages', 'system')),
        'bytes': len(json.dumps(body, ensure_ascii=False).encode('utf-8'))}
    msgs = []
    for m in body.get('messages') or []:
        c = m.get('content') if isinstance(m, dict) else None
        if isinstance(c, str):
            msgs.append({'role': m.get('role'), 'form': 'text', 'chars': len(c)})
        elif isinstance(c, list):
            msgs.append({'role': m.get('role'), 'form': 'parts', 'parts': len(c),
                         'chars': sum(len(p.get('text') or '') for p in c
                                      if isinstance(p, dict))})
        else:
            msgs.append({'role': (m.get('role') if isinstance(m, dict) else None),
                         'form': type(c).__name__})
    shape['messages'] = msgs
    if 'system' in body:
        shape['system_form'] = type(body['system']).__name__
    return shape

# Client read timeout for a completion call. It bounds QUEUE WAIT plus
# generation, not generation alone: a turn fans out into reflection, claim
# grading and concern triage against the same server, and a call sitting
# behind four others spends that time on the socket. Measured 2026-08-21 on
# the local model — 9k prompt tokens returned in 9.2s idle, while a 19-token
# prompt took 20.6s mid-turn. At 120s the queued call died and the turn came
# back as a degraded reply, twice in two runs.
_HTTP_TIMEOUT_S = 300


# ─── LLM backend ────────────────────────────────────────────────────────────

class _ChatBackend:
    """Thin OpenAI-compatible chat client with structured-CoT support.

    Routes (checked in order):
      1. server == 'anthropic' → POST {base_url}/v1/messages with
         `x-api-key` + `anthropic-version` headers. system is a top-level
         string field; messages contains only user/assistant. temperature
         and top_p are omitted (Opus 4.7 rejects them; defaults are fine
         for other Claude models). stops → stop_sequences. Requires api_key.
      2. `api_key` set → unified OpenAI-compat path. POST to
         {base_url}/v1/chat/completions with `Authorization: Bearer
         <env[api_key]>`. Grammar / chat_template_kwargs are NOT attached
         (cloud endpoints reject them). The api_key field is the NAME of
         an environment variable, not the key itself.
      3. server in ('openrouter', 'openai') → utils.llm_api.LLM (legacy
         cloud shortcut, kept for back-compat).
      4. anything else (local, vllm, llama.cpp, sglang_api_server, lmstudio,
         unset) → POST {base_url}/v1/chat/completions directly, no auth.
         SGLangAPIServer accepts both `grammar` (GBNF, forwarded as ebnf)
         and `ebnf`; llama-server accepts `grammar`.

    `cot_profile` selects a GBNF skeleton for the <think> block. Attached
    only when the model gates as reasoning (auto-detected by name or
    forced via `is_reasoning=True`) AND we're on path 3 (no api_key).
    """

    def __init__(self, server: str, model: str, base_url: str,
                 is_reasoning: Optional[bool] = None,
                 api_key: Optional[str] = None,
                 reasoning_effort: Optional[str] = None,
                 extra_body: Optional[Dict[str, Any]] = None,
                 session_affinity: Optional[str] = None,
                 reasoning_levels: Optional[str] = None,
                 reduced_effort: Optional[str] = None,
                 reduced_headroom: int = 0):
        # Sent as `x-session-affinity` on the OpenAI-compatible route. Fireworks
        # keeps its prompt cache per replica and routes a session to one
        # replica only when the request names it; without it, a ReAct turn's
        # iterations over a byte-identical 25-40k-token prefix all reported
        # cached=0 (Jill on glm-5p3-flash, 2026-10-02). Servers that do not
        # know the header ignore it. Agreed with Jill, 2026-10-02.
        self.session_affinity = (session_affinity or '').strip() or None
        # Verbatim passthrough into the OpenAI-compat request body. Exists
        # for gateway-level fields this class should not have to know about —
        # OpenRouter's `provider` routing being the case that forced it. Four
        # providers serve nemotron-3-ultra at three different quantizations
        # (fp4/fp8/unknown) and one of them does not support response_format,
        # so an unpinned model is four models wearing one name, and 96e03f54 is
        # what a missing response_format costs. Anthropic and legacy-cloud
        # routes ignore this.
        self.extra_body = dict(extra_body or {})
        self.server = (server or 'local').lower()
        self.model = model or ''
        self.base_url = (base_url or 'http://127.0.0.1:5000').rstrip('/')
        if self.base_url.endswith('/v1'):
            self.base_url = self.base_url[:-3]
        # OpenAI-style reasoning effort dial. gpt-oss harmony serving
        # accepts "low"|"medium"|"high"; vLLM with the gpt-oss reasoning
        # parser respects the field. Forwarded only on the local OAI path
        # below — Anthropic and the legacy cloud_llm route ignore it.
        eff = (reasoning_effort or '').strip().lower() or None
        if eff is not None and eff not in ('low', 'medium', 'high'):
            raise RuntimeError(
                f"_ChatBackend: reasoning_effort must be low|medium|high, "
                f"got {reasoning_effort!r}")
        self.reasoning_effort = eff
        # `reasoning_levels: model` takes each call's reasoning effort from
        # the served model's entry in model_params.REASONING_LEVELS instead of
        # from the config (Jill's scenario, 2026-11-13). Local route only. A
        # baseline in the same config would be a second source, so it raises.
        levels = (reasoning_levels or '').strip().lower() or None
        if levels not in (None, 'model'):
            raise RuntimeError(
                f"_ChatBackend: reasoning_levels must be 'model' or unset, "
                f"got {reasoning_levels!r}")
        if levels and eff is not None:
            raise RuntimeError(
                "_ChatBackend: reasoning_levels: model and reasoning_effort "
                "are both set; the levels come from the served model, so "
                "remove reasoning_effort.")
        self.reasoning_levels = levels
        # Hosted route only: what a call that asks for no thinking sends, and
        # how many tokens are added to its limit. A local server takes both
        # from REASONING_LEVELS. Unset, such a call is sent `low` with nothing
        # added. Agreed with Jill, 2026-12-26.
        reduced = (reduced_effort or '').strip().lower() or None
        if reduced not in (None, 'none', 'low'):
            raise RuntimeError(
                f"_ChatBackend: reduced_effort must be none|low, "
                f"got {reduced_effort!r}")
        self.reduced_effort = reduced
        self.reduced_headroom = int(reduced_headroom or 0)
        # Learned per-endpoint parameter adaptations (see _post_adapting).
        self._param_renames: Dict[str, str] = {}
        self._param_drops: set = set()
        # New unified path: api_key field is the NAME of an env var. We
        # resolve it once at init so a missing env var fails loudly here
        # (with the var name) instead of silently 401-ing on first call.
        self._api_key_value: Optional[str] = None
        self._api_key_var: Optional[str] = None
        if api_key:
            api_key = str(api_key).strip()
            if api_key:
                self._api_key_var = api_key
                resolved = os.environ.get(api_key)
                if not resolved:
                    raise RuntimeError(
                        f"_ChatBackend: api_key env var {api_key!r} is not set. "
                        f"Either export {api_key} or remove the api_key field.")
                self._api_key_value = resolved
        # Anthropic native route requires api_key. Validate up front so
        # the failure is loud at scenario load instead of on first turn.
        if self.server == 'anthropic' and self._api_key_value is None:
            raise RuntimeError(
                "_ChatBackend: server='anthropic' requires api_key "
                "(name of env var holding the Anthropic API key).")

        # Legacy cloud shortcut — only used when api_key is NOT set, so
        # the new unified path takes precedence for any config that
        # specifies api_key (even if server happens to be openrouter/openai).
        self._cloud_llm = None
        if self._api_key_value is None and self.server in ('openrouter', 'openai'):
            from utils.llm_api import LLM
            self._cloud_llm = LLM(server_name=self.server, model_name=self.model)
        # Cloud routing flag, exposed for callers that need to vary
        # behavior by backend kind (e.g. ChatLoop's per-profile token
        # floors, which must be looser on local engines that lump
        # reasoning + visible output into one budget).
        self.is_cloud = (self._api_key_value is not None
                         or self._cloud_llm is not None
                         or self.server == 'anthropic')
        if self.reasoning_levels and self.is_cloud:
            raise RuntimeError(
                "_ChatBackend: reasoning_levels: model applies to a local "
                "server only; a cloud config sets reasoning_effort instead.")
        if is_reasoning is None:
            self.is_reasoning = is_reasoning_model(self.model)
        else:
            self.is_reasoning = bool(is_reasoning)
        # Stop/finish reason of the most recent chat() call. Surfaced so the
        # ReAct loop can tell a token-limit truncation (finish='length' /
        # stop_reason='max_tokens') apart from genuinely malformed output
        # when an emission fails to parse. Set on every chat() return path.
        # Per thread: see the last_finish_reason property.
        self._finish_by_thread = threading.local()
        # EVERY truncated completion on this backend, from any caller. It lives
        # here rather than on the loop because the subagents share this object
        # and do not hold a reference to the loop: counting in the ReAct loop
        # recorded 0 for the ChatterMate run while its `inspect_external`
        # subagent truncated twice, which is exactly the invisibility the
        # counter exists to remove.
        self.finish_length_events: int = 0
        # EVERY transient upstream status this backend retried, by code, and
        # how many calls spent the whole retry budget. Same reason as above:
        # counted here so the subagents' calls count too. Until 2026-09-02
        # the only record of a throttled route was WARNING lines in a log,
        # and a route's reliability had to be re-read from logs each time.
        self.transient_events: Dict[int, int] = {}
        self.transient_exhausted: int = 0
        # Chars on the reasoning channel of the most recent emission, or None
        # if the engine reported none. Field name differs by engine: vLLM
        # returns `reasoning`, SGLang returns `reasoning_content` — checking
        # only one gives a false "thinking is off" on the other.
        self.last_reasoning_chars: Optional[int] = None
        # Server context window, fetched lazily from /v1/models on the
        # first local call. Sentinel None = not yet asked; 0 = asked and
        # the server did not say, so stop asking.
        self._server_max_model_len: Optional[int] = None
        # Resolved model identity and its temperature, both lazy. For a
        # cloud model the identity IS self.model; for a local one declaring
        # model:"" it is whatever /v1/models reports, so it cannot be known
        # until the server is reachable. Resolved on the first chat() call
        # and cached — late enough not to make construction depend on a
        # running server, early enough that an unconfigured model kills the
        # run before it does any work.
        self._resolved_model: Optional[str] = None
        self._resolved_temperature: Optional[float] = None

    @property
    def supports_image_input(self) -> bool:
        """True when the active route can carry image_url content parts.
        Route 4 (unified OpenAI-compat: vLLM, llama-server, xAI, OpenAI
        with api_key) handles them natively. Anthropic uses a different
        content-block shape; the legacy cloud_llm path may not handle
        list content. Both rejected for v1."""
        if self.server == 'anthropic':
            return False
        if self._cloud_llm is not None:
            return False
        return True

    # Providers differ on which chat-completions parameters they accept, and
    # the differences move: OpenAI's reasoning models reject `max_tokens` in
    # favour of `max_completion_tokens`, xAI's grok-4.3 rejects `stop`. Rather
    # than carry a table of model names — guesswork that rots — read the
    # provider's own 400. It is structured for exactly this:
    #   {"error": {"code": "unsupported_parameter", "param": "max_tokens",
    #              "message": "... Use 'max_completion_tokens' instead."}}
    # so the offending field is named in a machine-readable slot. Rename it if
    # we know an equivalent, otherwise drop it, retry, and remember for the
    # rest of the session — one wasted request per endpoint, once.
    _PARAM_EQUIVALENTS = {'max_tokens': 'max_completion_tokens'}

    # Bound the loop: each pass must name a parameter still in the body, and
    # each pass removes or renames one, so it terminates well inside the cap.
    _PARAM_ADAPT_MAX = 4

    # Rough chars-per-token for the prompt estimate. Deliberately low so
    # the estimate over-counts tokens and the clamp errs toward reserving
    # less output — an answer that is shorter than asked beats a 400.
    _CHARS_PER_TOKEN = 3.0
    # Slack for the chat template's own scaffolding (role headers, the
    # generation prompt, a thinking-channel opener) which the character
    # count above does not see.
    _CLAMP_MARGIN_TOKENS = 512
    # What one attached image is taken to cost when a prompt is sized. A
    # 1024px image cost about 1,000 tokens on 2026-10-05, one observation.
    _IMAGE_TOKENS = 1500

    def _server_window(self) -> int:
        """Context window of the served model, or 0 if unknown.

        Asked once, from /v1/models. The window belongs to whichever model
        the server currently holds — not to any scenario — which is why
        this is discovered here rather than declared in YAML. A scenario
        cannot know it, and on a rig where the backend is swapped several
        times a day, a hand-copied value is wrong the moment it changes.
        """
        if self._server_max_model_len is not None:
            return self._server_max_model_len
        self._server_max_model_len = 0
        try:
            resp = requests.get(f'{self.base_url}/v1/models', timeout=10)
            if resp.ok:
                for m in (resp.json() or {}).get('data') or []:
                    win = m.get('max_model_len')
                    if isinstance(win, int) and win > 0:
                        self._server_max_model_len = win
                        logger.info(
                            "_ChatBackend: server context window is %d tokens",
                            win)
                        break
        except Exception as e:
            logger.warning(f"_ChatBackend: could not read /v1/models: {e}")
        return self._server_max_model_len

    def resolved_model(self) -> str:
        """The model actually answering, not the one the config wrote down.

        A local model declares model:"" and takes whatever is served, so its
        identity has to be read off /v1/models. Recording the config value
        instead is how a Qwen row gets labelled Gemma.
        """
        if self._resolved_model:
            return self._resolved_model
        if self.model:
            self._resolved_model = self.model
            return self._resolved_model
        served = []
        try:
            resp = requests.get(f'{self.base_url}/v1/models', timeout=10)
            if resp.ok:
                served = [m.get('id', '') for m in
                          (resp.json() or {}).get('data') or []]
        except Exception as e:
            raise RuntimeError(
                f"_ChatBackend: this config declares model:\"\" and "
                f"{self.base_url}/v1/models is unreachable ({e}), so the model "
                f"answering cannot be identified and no temperature can be "
                f"chosen for it.")
        if len(served) != 1:
            raise RuntimeError(
                f"_ChatBackend: model:\"\" needs exactly one served model to "
                f"resolve against; {self.base_url} reports {served}.")
        self._resolved_model = served[0]
        logger.info("_ChatBackend: resolved served model %r",
                    self._resolved_model)
        return self._resolved_model

    def temperature_for_model(self) -> float:
        """Configured temperature for the model actually answering.

        Raises for a model with no entry. There is no fallback ON PURPOSE —
        see src/chat/model_params.py for the twelve runs that bought this.
        """
        if self._resolved_temperature is None:
            self._resolved_temperature = resolve_temperature(
                self.resolved_model())
        return self._resolved_temperature

    def _model_levels(self) -> Optional[Dict[str, Any]]:
        """The served model's REASONING_LEVELS entry, or None when this
        config does not use them. Raises for a served model with no entry."""
        # Read through __dict__ because test doubles built with
        # object.__new__ (tests/test_reasoning_effort_routing.py) have no
        # such attribute; they use no levels.
        if self.__dict__.get('reasoning_levels') != 'model':
            return None
        return resolve_reasoning_levels(self.resolved_model())

    def main_reasoning_effort(self) -> Optional[str]:
        """Effort a call gets when it names none, or None when the config
        does not use model levels. Subagents clamp this to their ceiling."""
        levels = self._model_levels()
        return levels['main'] if levels else None

    @property
    def last_finish_reason(self) -> Optional[str]:
        """finish_reason of the last call made on the calling thread.

        Per thread, not per backend: the post-turn pass shares this backend
        with the turn loop, and a reader that checked a shared attribute
        after its own call could see another thread's result. The companion
        update guards on this value to refuse a model cut off at the token
        ceiling (2026-11-05); with a shared attribute that guard could have
        stored the runaway it exists to refuse."""
        return getattr(self._finish_store(), 'value', None)

    @last_finish_reason.setter
    def last_finish_reason(self, value: Optional[str]) -> None:
        self._finish_store().value = value

    #: Where the model's reasoning goes, or None for the run log. When set, it
    #: is called with one record per call that produced reasoning, and the
    #: <llm-raw> line leaves the reasoning out. OpenAI-compatible route only.
    reasoning_sink: Optional[Any] = None

    @property
    def last_reasoning(self) -> Optional[str]:
        """Reasoning text of the last chat() call made on the calling thread
        over the OpenAI-compatible route, or None if the model produced
        none. It is the server's reasoning field when there is one,
        otherwise the <think> block that chat() removed from the content.
        A call that raised leaves the previous value. Per thread for the
        reason given on last_finish_reason."""
        return getattr(self._finish_store(), 'reasoning', None)

    def _finish_store(self) -> threading.local:
        # Created on first use as well as in __init__: test doubles subclass
        # this class without calling __init__.
        store = self.__dict__.get('_finish_by_thread')
        if store is None:
            store = self.__dict__['_finish_by_thread'] = threading.local()
        return store

    def _clamp_max_tokens(self, messages: List[Dict[str, Any]],
                          max_tokens: int) -> int:
        """Shrink the output reservation so prompt + output fits the window.

        vLLM rejects at admission when prompt_tokens + max_tokens exceeds
        max_model_len — no tokens generated, whole turn lost to fallback
        synthesis. Observed 2026-08-15 at 57,145 + 8,192 against 65,336:
        over by one token.

        Clamping beats retrying: nothing is spent discovering the limit.
        It cannot rescue a prompt that alone exceeds the window — that
        needs history trimming, which is _cap_turn's job — but it removes
        the failure mode where a reservation the caller chose blindly is
        what tips it over.
        """
        window = self._server_window()
        if not window or self.is_cloud:
            # Cloud providers meter reasoning separately and max_tokens
            # caps visible output only, so this arithmetic does not apply.
            return max_tokens
        # An attached image is counted as _IMAGE_TOKENS, not by the length
        # of its base64 text: the server turns it into image tokens by its
        # resolution. Counted as text, a 1.5 MB picture read as 730,000
        # tokens and left the turn a 256-token output (2026-10-05).
        chars = images = 0
        for m in messages:
            content = m.get('content', '') or ''
            for part in content if isinstance(content, list) else [content]:
                if isinstance(part, dict) and part.get('type') == 'image_url':
                    images += 1
                elif isinstance(part, dict):
                    chars += len(str(part.get('text', '') or ''))
                else:
                    chars += len(str(part))
        est_prompt = (int(chars / self._CHARS_PER_TOKEN) + images * self._IMAGE_TOKENS
                      + self._CLAMP_MARGIN_TOKENS)
        room = window - est_prompt
        if room >= max_tokens:
            return max_tokens
        if room < 256:
            # Nothing useful left to reserve. Send the floor and let the
            # server decide — a 400 here is honest, and the caller's
            # fallback path handles it. Silently emitting a 20-token reply
            # would look like the model had nothing to say.
            logger.warning(
                "_ChatBackend: estimated prompt %d tokens leaves %d of a "
                "%d-token window; output reservation cannot be met",
                est_prompt, room, window)
            return max(room, 256)
        # WARNING, not INFO: run logs are WARNING-level, so a clamp at INFO
        # is invisible — and run_meta records the max_tokens we ASKED for,
        # not the one that was used. A measurement that quietly ran at a
        # lower ceiling than the one it reports is worse than a loud one.
        logger.warning(
            "_ChatBackend: clamping max_tokens %d -> %d (est prompt %d, "
            "window %d)", max_tokens, room, est_prompt, window)
        return room

    # Transient upstream refusals. A gateway serving a popular model from a
    # shared rate pool returns these under load, and they clear in seconds —
    # but an audit turn is call-dense (subagent loop + ReAct loop + post-turn
    # reflection), so one 429 killed two whole runs on 2026-08-22 with
    # "engine_overloaded, limit_source: upstream_provider_shared_pool".
    # Retrying is right here and clamping is not: nothing is wrong with the
    # request.
    def _note_finish(self) -> None:
        """Count a completion the token ceiling cut off."""
        if self.last_finish_reason in ('length', 'max_tokens'):
            self.finish_length_events += 1

    _TRANSIENT_STATUS = (429, 500, 502, 503, 504)
    _TRANSIENT_MAX_RETRIES = 4
    _TRANSIENT_BASE_SLEEP_S = 2.0

    # A CONNECTION THAT NEVER ANSWERED IS A TRANSIENT UPSTREAM FAILURE TOO, and
    # until 2026-08-30 it was the one class this helper did not cover. A read
    # timeout raises before `resp` is assigned, so the status loop below never
    # saw it and the exception ran all the way to react.py's degraded-reply
    # handler. One OpenRouter read timeout on leg 3 voided an 18-minute
    # ChatterMate run that had already closed a 47-claim surface.
    #
    # SMALLER BUDGET THAN THE STATUS RETRIES, because these are not free. A
    # status arrives at once and costs only the backoff; every transport
    # attempt can burn the full _HTTP_TIMEOUT_S before it fails. At four the
    # worst case passes twenty minutes inside a single leg.
    _TRANSPORT_MAX_RETRIES = 2

    def _post_transient_retrying(self, url: str, headers: Dict[str, str],
                                 body: Dict[str, Any],
                                 timeout_s: Optional[float] = None):
        """POST, retrying transient upstream failures with backoff.

        Two kinds, with separate budgets: a transient STATUS, where the gateway
        answered unhappily, and a transport failure, where no answer arrived at
        all. Honours the gateway's own `retry_after_seconds` when it sends one,
        since it knows more than a fixed schedule does; otherwise doubles from
        a 2s base.

        Returns the final response for a status failure — the caller still
        decides what a persistent one means — and re-raises the last transport
        exception once its budget is spent, which is the path react.py turns
        into a degraded reply.
        """
        import time as _time

        # ONE BUDGET FOR THE WHOLE CALL, not one per status attempt: the two
        # loops would otherwise multiply into eight possible timeouts.
        transport_left = self._TRANSPORT_MAX_RETRIES

        def _post():
            nonlocal transport_left
            while True:
                try:
                    return requests.post(url, headers=headers, json=body,
                                         timeout=timeout_s or _HTTP_TIMEOUT_S)
                except (requests.exceptions.Timeout,
                        requests.exceptions.ConnectionError) as e:
                    if transport_left <= 0:
                        raise
                    transport_left -= 1
                    logger.warning(
                        "_ChatBackend: %s %s; transport retry %d/%d",
                        self.model or self.base_url, type(e).__name__,
                        self._TRANSPORT_MAX_RETRIES - transport_left,
                        self._TRANSPORT_MAX_RETRIES)
                    _time.sleep(self._TRANSIENT_BASE_SLEEP_S)

        delay = self._TRANSIENT_BASE_SLEEP_S
        resp = _post()
        for attempt in range(self._TRANSIENT_MAX_RETRIES):
            if resp.ok or resp.status_code not in self._TRANSIENT_STATUS:
                return resp
            wait = delay
            # OpenRouter sends the hint as {"error": {"metadata":
            # {"retry_after_seconds": N}}}. Other providers shape the body
            # differently (xAI sends "error" as a string), so each link is
            # read only when it is a dict; any other shape falls through to
            # the backoff. `or {}` guards were not enough: a non-empty string
            # is truthy, and .get on it raised AttributeError (2026-09-22).
            try:
                body = resp.json()
                err = body.get('error') if isinstance(body, dict) else None
                meta = err.get('metadata') if isinstance(err, dict) else None
                hinted = meta.get('retry_after_seconds') if isinstance(meta, dict) else None
                if isinstance(hinted, (int, float)) and hinted > 0:
                    wait = float(hinted)
            except ValueError:
                pass
            self.transient_events[resp.status_code] = \
                self.transient_events.get(resp.status_code, 0) + 1
            logger.warning(
                "_ChatBackend: %s returned %s; retry %d/%d in %.1fs",
                self.model or self.base_url, resp.status_code,
                attempt + 1, self._TRANSIENT_MAX_RETRIES, wait)
            _time.sleep(wait)
            delay *= 2
            resp = _post()
        if not resp.ok and resp.status_code in self._TRANSIENT_STATUS:
            self.transient_exhausted += 1
        return resp

    def _post_adapting(self, url: str, headers: Dict[str, str],
                       body: Dict[str, Any],
                       timeout_s: Optional[float] = None):
        resp = self._post_transient_retrying(url, headers, body,
                                             timeout_s=timeout_s)
        for _ in range(self._PARAM_ADAPT_MAX):
            if resp.ok or resp.status_code != 400:
                return resp
            # Same rule as the retry-after lookup above: read a link only
            # when it is a dict. xAI sends "error" as a string, and
            # err.get on it raised AttributeError where the 400 itself
            # should have reached the caller (2026-09-22).
            try:
                payload = resp.json()
            except ValueError:
                return resp
            err = payload.get('error') if isinstance(payload, dict) else None
            if not isinstance(err, dict):
                return resp
            # unsupported_parameter: the field itself is rejected — rename it
            # if we know an equivalent, else drop it.
            # unsupported_value: the field is fine but our value is not (e.g.
            # reasoning models pin temperature to 1). Dropping it lets the
            # provider's default apply, which is what those models want.
            code = err.get('code')
            if code not in ('unsupported_parameter', 'unsupported_value'):
                return resp
            param = err.get('param')
            if not param or param not in body:
                return resp
            new = (self._PARAM_EQUIVALENTS.get(param)
                   if code == 'unsupported_parameter' else None)
            if new:
                body[new] = body.pop(param)
                self._param_renames[param] = new
                logger.info(
                    "_ChatBackend: %s rejects %r; using %r for this session",
                    self.model or self.base_url, param, new)
            else:
                body.pop(param, None)
                self._param_drops.add(param)
                logger.info(
                    "_ChatBackend: %s rejects %r; dropping it for this session",
                    self.model or self.base_url, param)
            resp = self._post_transient_retrying(url, headers, body,
                                                 timeout_s=timeout_s)
        return resp

    def chat(self, messages: List[Dict[str, Any]],
             max_tokens: int = 600,
             # None means "the model's configured temperature", which is the
             # only correct default. The old literal 0.7 here was inherited
             # by every scenario and every model, silently, and cost a whole
             # campaign. An explicit value is still honoured — run.py's
             # --temperature is a real experimental knob — but it is now a
             # decision someone made rather than one nobody made.
             temperature: Optional[float] = None,
             # 0.95, not 1.0. A mild nucleus cut is what the publishers of
             # the models this talks to actually specify — Qwen, DeepSeek
             # and NVIDIA all say 0.95 for agentic work, and nothing in
             # this codebase was passing any value, so every call went out
             # at 1.0 by omission rather than by choice. Route 1
             # (Anthropic) omits top_p entirely and is unaffected.
             #
             # GLOBAL as of 2026-08-24: every model, every call site,
             # including the grader, which used to pin 1.0 and no longer
             # does. The value lives in model_params.TOP_P so there is one
             # place to change it.
             top_p: float = TOP_P,
             stops: Optional[List[str]] = None,
             is_json: bool = False,
             cot_profile: Optional[str] = None,
             enable_thinking: Optional[bool] = None,
             reasoning_effort: Optional[str] = None,
             response_schema: Optional[Dict[str, Any]] = None,
             # A read timeout for THIS call, when the caller knows its
             # generation can outlast _HTTP_TIMEOUT_S: a schema-constrained
             # emission with a 32k budget on the local route runs ~385s at
             # 85 tok/s, and the 300s constant voided a ChatterMate
             # enumeration on 2026-09-02. None keeps the constant.
             timeout_s: Optional[float] = None,
             # Most thinking tokens this call may use, local route only;
             # vLLM ends the thinking there and the answer follows. None
             # sends nothing. Used by research workers (2026-12-01).
             thinking_token_budget: Optional[int] = None) -> str:
        # THE DEFAULT COMES FROM THE MODEL, NOT FROM THIS SIGNATURE. Raises
        # for a model with no configured temperature, which is the point:
        # a run that cannot name its own sampling settings must not start.
        if temperature is None:
            temperature = self.temperature_for_model()

        # Per-call reasoning_effort override, plus the one value __init__
        # does not take: 'none', meaning this call opts OUT of a baseline
        # the scenario declared.
        #
        # Passing None cannot express that — None means "defer", and the
        # resolution below then fills in the baseline. So until now no call
        # site could decline one, which is not academic: the two one-word
        # probes (process_text source, memory relation) budget 8 tokens for
        # a verdict, and under coord_search_luna's `low` or the gpt-oss
        # bench's `medium` they were being handed a thinking channel to
        # spend it on. Both fail open — allow the call, keep both memories
        # — so the guard would go quiet rather than loud.
        if reasoning_effort is not None:
            eff = str(reasoning_effort).strip().lower()
            if eff not in ('low', 'medium', 'high', 'none'):
                raise RuntimeError(
                    f"_ChatBackend.chat: reasoning_effort must be "
                    f"low|medium|high|none, got {reasoning_effort!r}")
            reasoning_effort = eff
        stops = stops or []
        # Model levels: 'none' means "the model's reduced level" and None
        # means its main level, both resolved here, so what reaches the wire
        # below is always a value the served model's template accepts. On
        # GLM 'none' is therefore sent as `low`, never as thinking off.
        wire_stop = True
        levels = self._model_levels()
        if levels:
            # enable_thinking=False is the older way a caller asks for no
            # thinking (voice address check, assess); it is a reduced call.
            reduced = (reasoning_effort == 'none'
                       or (reasoning_effort is None and enable_thinking is False))
            if reduced:
                reasoning_effort = levels['reduced']
                max_tokens += int(levels['reduced_headroom'])
            elif reasoning_effort is None:
                reasoning_effort = levels['main']
            if reasoning_effort not in levels['allowed']:
                raise RuntimeError(
                    f"_ChatBackend.chat: reasoning_effort {reasoning_effort!r} "
                    f"is not allowed for {self.resolved_model()!r} "
                    f"(allowed: {levels['allowed']}); this server would treat "
                    f"it as its most expensive setting.")
            wire_stop = bool(levels['wire_stop'])
            # A level may carry a cap on reasoning tokens (NemoChonk: high
            # capped at 1000, its stand-in for a medium the server lacks).
            # A caller's own budget wins.
            budget = (levels.get('budgets') or {}).get(reasoning_effort)
            if budget is not None and thinking_token_budget is None:
                thinking_token_budget = int(budget)
        if self._cloud_llm is not None:
            from Messages import SystemMessage, UserMessage, AssistantMessage
            cls_by_role = {'system': SystemMessage, 'user': UserMessage, 'assistant': AssistantMessage}
            prompt_msgs = [cls_by_role.get(m['role'], UserMessage)(content=m['content']) for m in messages]
            response = self._cloud_llm.ask(
                input={}, prompt_msgs=prompt_msgs,
                temp=temperature, top_p=top_p, max_tokens=max_tokens,
                stops=stops if stops else None, is_json=is_json, log=False, trace=False,
            )
            if response is None:
                raise RuntimeError(f'cloud LLM ({self.server}) returned None')
            self.last_finish_reason = None  # legacy cloud route doesn't expose it
            return response if isinstance(response, str) else json.dumps(response)

        # Anthropic native Messages API. Different endpoint, headers, and
        # body shape than OpenAI chat completions. temperature/top_p are
        # omitted: Opus 4.7 rejects temperature outright, and other Claude
        # models work fine on defaults. cot_profile / enable_thinking /
        # is_json are local-engine concepts and don't apply here.
        if self.server == 'anthropic':
            sys_parts: List[str] = []
            convo: List[Dict[str, str]] = []
            for m in messages:
                role = m.get('role')
                content = m.get('content', '')
                if role == 'system':
                    if content:
                        sys_parts.append(content)
                else:
                    convo.append({'role': role, 'content': content})
            body = {
                'model': self.model,
                'max_tokens': max_tokens,
                'messages': convo,
            }
            if sys_parts:
                # Mark the system block as cacheable. Cuts per-call input
                # cost ~90% on cache hits (5-min ephemeral TTL); pays a 25%
                # write premium on the first call. Wins are largest for
                # the judge (12 sequential calls share an identical rubric)
                # and the ReAct inner loop (same system across 2-3 iters
                # within a turn). Below ~1024 tokens the marker is ignored
                # and we just pay base price, so no downside on short calls.
                body['system'] = [{
                    'type': 'text',
                    'text': "\n\n".join(sys_parts),
                    'cache_control': {'type': 'ephemeral'},
                }]
            if stops:
                body['stop_sequences'] = stops
            headers = {
                'Content-Type': 'application/json',
                'x-api-key': self._api_key_value,
                'anthropic-version': '2023-06-01',
            }
            # Same transient-retry treatment as the OpenAI-compat route;
            # rate limits are not a property of the wire format.
            resp = self._post_transient_retrying(
                f'{self.base_url}/v1/messages', headers, body)
            if not resp.ok:
                logger.warning('_ChatBackend: %s rejected a request (%s): %s',
                               self.model or self.base_url, resp.status_code,
                               json.dumps(request_shape(body)))
            resp.raise_for_status()
            data = resp.json()
            self.last_finish_reason = data.get('stop_reason')
            self._note_finish()
            blocks = data.get('content') or []
            text = ''.join(
                b.get('text', '') for b in blocks
                if isinstance(b, dict) and b.get('type') == 'text'
            )
            try:
                usage = data.get('usage') or {}
                logger.info(
                    "<llm-raw> route=anthropic stop=%s "
                    "in=%s cache_write=%s cache_read=%s out=%s text=%s",
                    data.get('stop_reason'),
                    usage.get('input_tokens'),
                    usage.get('cache_creation_input_tokens'),
                    usage.get('cache_read_input_tokens'),
                    usage.get('output_tokens'),
                    json.dumps(text, ensure_ascii=False),
                )
            except Exception:
                pass
            return text

        url = f'{self.base_url}/v1/chat/completions'
        max_tokens = self._clamp_max_tokens(messages, max_tokens)
        body: Dict[str, Any] = {
            'messages': messages,
            'temperature': temperature,
            'top_p': top_p,
            'max_tokens': max_tokens,
        }
        if self.model:
            body['model'] = self.model
        # Config-declared gateway fields. Set before the tuned parameters
        # below so a caller cannot silently override temperature et al.
        for _k, _v in self.extra_body.items():
            body.setdefault(_k, _v)
        # Wire-level `stop` field. xAI grok-4.3 hard-rejects this
        # parameter (400 "Model grok-4.3 does not support parameter
        # stop"); the rest of the OpenAI-compat ecosystem accepts it.
        # Skip on cloud paths and rely on (a) prompt-level discipline —
        # the reflection templates explicitly require an "</end>" marker
        # and forbid postscripts — plus (b) the client-side stop-marker
        # truncation just before return below, which replicates the
        # server-side cutoff for any model whose compliance slips.
        # Local engines (llama-server, SGLang) keep the safety belt.
        if stops and not self.is_cloud and wire_stop:
            body['stop'] = stops
        # Reasoning effort: scenario-declared baseline, optionally
        # overridden per call. Sent whenever either is set, so a call site
        # can opt into reasoning without the scenario declaring a baseline
        # — vLLM maps this into chat_template_kwargs and derives
        # enable_thinking from it, which lets a server launched with
        # enable_thinking=false stay off everywhere except these calls.
        effective = (reasoning_effort if reasoning_effort is not None
                     else self.reasoning_effort)
        # 'none' is not forwarded as a literal: engines whose schema only
        # knows low|medium|high would return 400. Locally it is expressed
        # as chat_template_kwargs enable_thinking=false below. Omitting
        # the field is NOT off: it means the server's default, and on
        # Jill's vLLM container that default is "xhigh" (its own 400
        # message, 2026-11-05). A call that wants no thinking must say so.
        # Under reasoning_levels: model the value was resolved above and is
        # never None here.
        #
        # ON A CLOUD ROUTE, OFF IS NOT AVAILABLE. chat_template_kwargs is
        # local-only, and omitting the field there means the provider's
        # default — on GLM at Fireworks that is MORE reasoning than
        # `medium` (measure/models/fw_glm53flash.yaml, 2026-09-02). So a
        # call that declines on a cloud route whose model file declares a
        # baseline sends `low`, the smallest value the route accepts. A
        # cloud model with no baseline is left alone: it may not accept
        # the field at all. (Bruce, 2026-09-07.)
        #
        # A caller declines in one of two ways: reasoning_effort 'none', or
        # the older enable_thinking=False with no effort named (assess,
        # filter-semantic, the voice address check). Both are sent `low` on
        # such a route. Before 2026-12-20 the second kind was sent the
        # baseline; at `medium` with an 8-token limit, 1 of 5 probes on GLM
        # at Fireworks came back empty, and those callers fail open on an
        # empty result. Agreed with Jill, 2026-12-20.
        #
        # `low` still thinks, so a model file may name another value with
        # `reduced_effort` and add room with `reduced_headroom`.
        declined = (reasoning_effort == 'none'
                    or (reasoning_effort is None and enable_thinking is False))
        if declined and self.is_cloud and self.reasoning_effort:
            body['reasoning_effort'] = self.reduced_effort or 'low'
            body['max_tokens'] = max_tokens + self.reduced_headroom
        elif effective is not None and effective != 'none':
            body['reasoning_effort'] = effective

        # Skip grammar / chat_template_kwargs when going to a cloud endpoint
        # (signaled by api_key being set). Cloud providers reject those
        # fields; locally-served engines (llama-server, SGLangAPIServer)
        # accept them.
        if not self.is_cloud:
            grammar = resolve_profile(cot_profile) if self.is_reasoning else None
            if grammar:
                # llama-server accepts `grammar`; SGLangAPIServer (our wrapper)
                # accepts both `grammar` and `ebnf`. Send `grammar` for both.
                body['grammar'] = grammar

            # Structured-output constraint passed by the caller (the ReAct
            # loop sends REACT_ACTION_SCHEMA). vLLM 0.21 / SGLang honor the
            # OpenAI-style response_format=json_schema; it forces complete,
            # schema-valid JSON and enforces the thought's maxLength, so a
            # runaway thought can't burn the token budget before the tool
            # field is emitted. The bench's vLLM confirmed it works
            # alongside MTP speculative decoding. Cloud gets a different
            # shape — see the is_cloud branch below.
            if response_schema is not None:
                body['response_format'] = {
                    'type': 'json_schema',
                    'json_schema': {'name': 'react_action', 'schema': response_schema},
                }

            if thinking_token_budget is not None:
                body['thinking_token_budget'] = int(thinking_token_budget)

            # Per-request thinking suppression for Qwen3.x and similar jinja
            # templates that auto-prefix <think>. Setting enable_thinking=False
            # tells the chat template NOT to open the thinking block, so the
            # model goes straight to the answer. Soft `/think` `/nothink`
            # directives don't work on Qwen3.6 — only this template kwarg does.
            # reasoning_effort='none' means the call declined a baseline,
            # so say so positively rather than by omission. Omitting only
            # falls back to the server default, which was off on both
            # engines on 2026-08-17 and is the maximum on Jill's container
            # on 2026-11-05 — a pin that depends on how someone launched
            # vllm is not a pin. Measured 2026-08-17 against
            # Qwen3.8-27B served with enable_thinking=false: nothing sent →
            # 0 reasoning chars, reasoning_effort=low alone → 256, so the
            # request kwarg does beat --default-chat-template-kwargs in
            # both directions.
            #
            # Not sent to a model whose reduced level still thinks (GLM,
            # NemoChonk): it has no such switch, the call above already
            # carries its reduced level, and Mistral's vLLM fork refuses the
            # field outright with a 400 (2026-12-18).
            has_switch = not levels or levels['reduced'] == 'none'
            if (enable_thinking is False or reasoning_effort == 'none') and has_switch:
                body['chat_template_kwargs'] = {'enable_thinking': False}

        elif response_schema is not None:
            # Cloud gets the same schema, minus strict mode.
            #
            # Grammar and chat_template_kwargs are genuinely local-only —
            # cloud rejects them. response_format is not, and bundling all
            # three behind one guard left cloud as the only route with no
            # structured-output constraint at all. What that produced on
            # gpt-5.6-luna, measured 2026-08-16 across two runs: 160
            # `ERROR: unknown tool None` against 57 OK observations — the
            # model emitting its ANSWER as JSON (`{"text": ...}`,
            # `{"creation_occurrences": ...}`) rather than an action.
            # required:[thought,tool] is exactly the constraint against
            # that, and local, which has always had it, produced zero such
            # emissions in 51 calls.
            #
            # strict=true is not available: it demands
            # additionalProperties=false, and this schema allows extras
            # precisely so each tool's own args (text, query, x, radius)
            # pass through. Non-strict is best-effort rather than
            # guaranteed — 3/3 compliant when probed against the real
            # subagent prompt, where json_object dropped `tool` 1/3.
            body['response_format'] = {
                'type': 'json_schema',
                'json_schema': {'name': 'react_action',
                                'schema': response_schema},
            }

        headers: Dict[str, str] = {'Content-Type': 'application/json'}
        if self._api_key_value:
            headers['Authorization'] = f'Bearer {self._api_key_value}'
        if self.session_affinity:
            headers['x-session-affinity'] = self.session_affinity
        # Apply whatever this endpoint taught us on an earlier call.
        for old, new in self._param_renames.items():
            if old in body:
                body[new] = body.pop(old)
        for dead in self._param_drops:
            body.pop(dead, None)

        _t0 = time.monotonic()
        resp = self._post_adapting(url, headers, body, timeout_s=timeout_s)
        if not resp.ok:
            logger.warning('_ChatBackend: %s rejected a request (%s): %s',
                           self.model or self.base_url, resp.status_code,
                           json.dumps(request_shape(body)))
            # Surface the provider's actual error reason (xAI/OpenAI return
            # JSON like {"error":{"message":"...","type":"..."}}); requests'
            # default HTTPError only carries the status line.
            raise RuntimeError(
                f'{resp.status_code} {resp.reason} for {url}: '
                f'{resp.text[:1000]}')
        data = resp.json()
        choices = data.get('choices') or []
        if not choices:
            raise RuntimeError(f'no choices in chat response: {data}')

        # Raw-response diagnostic. Captures content + reasoning_content
        # (the latter only present when llama-server has
        # --reasoning-format set, or SGLang has reasoning_parser set).
        # Lets us see what the engine actually emitted before any
        # client-side <think> stripping or grammar-related contortions.
        choice = choices[0]
        self.last_finish_reason = choice.get('finish_reason')
        self._note_finish()
        _m = choice.get('message') or {}
        _r = _m.get('reasoning_content') or _m.get('reasoning')
        self.last_reasoning_chars = len(_r) if isinstance(_r, str) and _r else None
        try:
            _u = data.get('usage') or {}
            _cd = _u.get('completion_tokens_details') or {}
            _pd = _u.get('prompt_tokens_details') or {}
            usage_logger.info(
                '<llm-usage> elapsed=%.1fs prompt=%s cached=%s completion=%s '
                'reasoning=%s finish=%s model=%s temp=%s limit=%s session=%s',
                time.monotonic() - _t0, _u.get('prompt_tokens'),
                _pd.get('cached_tokens'), _u.get('completion_tokens'),
                _cd.get('reasoning_tokens'), choice.get('finish_reason'),
                self.model, body.get('temperature'),
                body.get('max_tokens') or body.get('max_completion_tokens'),
                self.session_affinity)
        except Exception as e:                                   # noqa: BLE001
            logger.warning('usage line not written: %s', e)
        try:
            logger.info(
                "<llm-raw> profile=%s grammar=%s finish=%s message=%s",
                cot_profile or '(none)',
                'on' if grammar else 'off',
                choice.get('finish_reason'),
                json.dumps(_m if self.reasoning_sink is None else
                           {k: v for k, v in _m.items() if k not in ('reasoning', 'reasoning_content')},
                           ensure_ascii=False),
            )
        except Exception:
            pass

        msg = choice.get('message') or {}
        text = msg.get('content', '')
        if isinstance(text, list):
            text = ''.join(p.get('text', '') for p in text if isinstance(p, dict))
        # Strip leftover reasoning blocks if the server didn't already
        # (SGLangAPIServer with reasoning_parser does; llama-server does not).
        reasoning_text = _r if isinstance(_r, str) and _r else None
        if isinstance(text, str):
            if '</think>' in text:
                inline, text = text.split('</think>', 1)
                text = text.lstrip()
                reasoning_text = reasoning_text or inline
            elif text.lstrip().startswith('<think>'):
                reasoning_text = reasoning_text or text
                text = ''
        self._finish_store().reasoning = reasoning_text
        if self.reasoning_sink is not None and reasoning_text:
            self.reasoning_sink({'limit': max_tokens, 'seconds': round(time.monotonic() - _t0, 1),
                                 'reasoning': reasoning_text, 'output': str(text)[:4000]})
        # Client-side stop emulation. On cloud paths we suppressed
        # body['stop'] above (xAI grok-4.3 rejects it); on local paths
        # the server already truncated and the markers won't appear
        # here — so this loop is idempotent. Replicates the server's
        # truncate-at-first-stop behavior so the prompt's "</end>"
        # anchor still drops trailing prose regardless of whether the
        # provider honored the wire field.
        if stops and isinstance(text, str):
            earliest = -1
            for s in stops:
                if not s:
                    continue
                idx = text.find(s)
                if idx != -1 and (earliest == -1 or idx < earliest):
                    earliest = idx
            if earliest != -1:
                text = text[:earliest]
        return text or ''


def backend_from_llm_config(llm_cfg: Dict[str, Any],
                            session_affinity: Optional[str] = None) -> _ChatBackend:
    """A chat backend from an `llm_config` mapping, as written in a scenario
    or in a file under measure/models/."""
    return _ChatBackend(
        server=llm_cfg.get('server', 'local'),
        model=llm_cfg.get('model', ''),
        base_url=llm_cfg.get('vllm_url') or llm_cfg.get('base_url') or 'http://127.0.0.1:5000',
        is_reasoning=llm_cfg.get('is_reasoning_model'),
        api_key=llm_cfg.get('api_key'),
        reasoning_effort=llm_cfg.get('reasoning_effort'),
        extra_body=llm_cfg.get('extra_body'),
        session_affinity=session_affinity,
        reasoning_levels=llm_cfg.get('reasoning_levels'),
        reduced_effort=llm_cfg.get('reduced_effort'),
        reduced_headroom=llm_cfg.get('reduced_headroom') or 0,
    )
