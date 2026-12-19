"""run-prompts — send a fixed list of prompts to a local model server and
return each completion unedited.

Exists so that "is model B better than model A" can be answered by reading
what each model wrote for the same prompts. Requested by Jill, 2026-12-19.

Three limits, each deliberate:

- The server is chosen by NAME from _BACKENDS, never by URL. A URL argument
  would make this a general POST tool and would let prompts leave the
  machine.
- There is no temperature or top_p argument. Both come from
  src/chat/model_params.py, as for every other call, so a comparison
  measures each model at its configured setting. A served model with no
  entry there raises.
- Prompts per call and tokens per completion are capped, because every
  completion is returned into the caller's context.
"""

import json
import logging

from chat.backend import _ChatBackend
from chat.model_params import TOP_P

logger = logging.getLogger(__name__)

# name -> base URL. None means the server that is answering this turn.
_BACKENDS = {
    "main": None,
    "second": "http://127.0.0.1:5001",
}
_MODES = ("chat", "completion")
_MAX_PROMPTS = 10
_MAX_TOKENS = 1000


def _backend_for(name, turn_backend):
    """A new backend object for a name in _BACKENDS.

    It has the settings of the turn's own backend, so a model is called the
    way it would be if it were answering turns; a second server differs in
    the URL only. It is a separate object even for `main`, because the
    turn's backend counts truncated completions and records the size of
    its last reasoning, and a probe must not change either.
    """
    url = _BACKENDS[name]
    return _ChatBackend(
        server=turn_backend.server,
        model=turn_backend.model if url is None else "",
        base_url=url or turn_backend.base_url,
        is_reasoning=turn_backend.is_reasoning,
        reasoning_effort=turn_backend.reasoning_effort,
        reasoning_levels=turn_backend.reasoning_levels)


def react_invoke(args, *, character_name=None, backend=None, logger=logger):
    """ReAct entry-point — see Skill.md for the args contract."""
    prompts = args.get("prompts")
    if (not isinstance(prompts, list) or not prompts
            or not all(isinstance(p, str) and p.strip() for p in prompts)):
        return {"status": "error",
                "text": "run-prompts: `prompts` must be a non-empty list of "
                        "non-empty strings"}
    if len(prompts) > _MAX_PROMPTS:
        return {"status": "error",
                "text": f"run-prompts: {len(prompts)} prompts given; the "
                        f"limit is {_MAX_PROMPTS} per call. Send the rest in "
                        f"another call."}
    name = str(args.get("backend") or "main").strip().lower()
    if name not in _BACKENDS:
        return {"status": "error",
                "text": f"run-prompts: unknown backend {name!r}; use one of "
                        f"{', '.join(_BACKENDS)}"}
    mode = str(args.get("mode") or "chat").strip().lower()
    if mode not in _MODES:
        return {"status": "error",
                "text": f"run-prompts: unknown mode {mode!r}; use one of "
                        f"{', '.join(_MODES)}"}
    max_tokens = args.get("max_tokens", _MAX_TOKENS)
    if (isinstance(max_tokens, bool) or not isinstance(max_tokens, int)
            or not 1 <= max_tokens <= _MAX_TOKENS):
        return {"status": "error",
                "text": f"run-prompts: `max_tokens` must be a whole number "
                        f"from 1 to {_MAX_TOKENS}"}
    stop = args.get("stop") or []
    if not isinstance(stop, list) or not all(isinstance(s, str) and s
                                             for s in stop):
        return {"status": "error",
                "text": "run-prompts: `stop` must be a list of non-empty "
                        "strings"}

    if backend is None:
        return {"status": "error",
                "text": "run-prompts: no backend was given to this tool call"}
    if backend.is_cloud:
        return {"status": "error",
                "text": "run-prompts: this turn is answered by a hosted "
                        "model, and this tool sends prompts to local servers "
                        "only"}
    target = _backend_for(name, backend)
    # Resolved before any prompt is sent: an unreachable server or a served
    # model with no configured temperature stops the call here.
    try:
        model = target.resolved_model()
        temperature = target.temperature_for_model()
        effort = target.main_reasoning_effort() or target.reasoning_effort
    except Exception as e:
        logger.warning(f"run-prompts: backend {name!r} not usable: {e}")
        return {"status": "error",
                "text": f"run-prompts: backend {name!r} cannot be used: {e}"}

    results = []
    for prompt in prompts:
        entry = {"prompt": prompt}
        try:
            if mode == "chat":
                entry["completion"] = target.chat(
                    [{"role": "user", "content": prompt}],
                    max_tokens=max_tokens, stops=stop)
                entry["reasoning"] = target.last_reasoning
            else:
                entry["completion"] = target.complete(
                    prompt, max_tokens=max_tokens, stops=stop)
            entry["finish_reason"] = target.last_finish_reason
        except Exception as e:
            logger.warning(f"run-prompts: a prompt failed on {name!r}: {e}")
            entry["error"] = str(e)
        results.append(entry)

    report = {
        "backend": name,
        "model": model,
        "mode": mode,
        "temperature": temperature,
        "top_p": TOP_P,
        "max_tokens": max_tokens,
        "results": results,
    }
    if mode == "chat":
        report["reasoning_effort"] = effort or "(none sent: the server's default)"
    if all("error" in r for r in results):
        return {"status": "error",
                "text": "run-prompts: every prompt failed. "
                        + json.dumps(report, indent=2, ensure_ascii=False)}
    return {"status": "ok",
            "text": json.dumps(report, indent=2, ensure_ascii=False)}
