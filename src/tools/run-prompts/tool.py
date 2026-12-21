"""run-prompts — send a fixed list of prompts to a configured model and
return each completion unedited.

Exists so that "is model B better than model A" can be answered by reading
what each model wrote for the same prompts. Requested by Jill, 2026-12-19.

Three limits, each deliberate:

- The model is chosen by NAME, never by URL: `main`, or the name of a
  hosted model's file under measure/models/. Those files are the routes
  Bruce has already set up, each with its provider, model id and reasoning
  effort. A URL argument would make this a general POST tool. The local
  model files there are left out: they all point at the server `main`
  already reaches, some with settings that server's model does not accept.
- There is no temperature or top_p argument. Both come from
  src/chat/model_params.py, as for every other call, so a comparison
  measures each model at its configured setting. A model with no entry
  there raises.
- Prompts per call and tokens per completion are capped, because every
  completion is returned into the caller's context and a hosted model
  bills for it.

A hosted model is also behind an allowance that Bruce sets from the CLI
(`/prompts N`, utils/prompt_allowance.py): each prompt sent to one takes
one from it, and with none left the call is refused. `main` is counted
only if the turn's own backend is hosted; in Jill's scenario it is local.
"""

import json
import logging
from pathlib import Path

import yaml

from chat.backend import _ChatBackend, backend_from_llm_config
from chat.model_params import TOP_P
from utils import prompt_allowance

logger = logging.getLogger(__name__)

_MODELS_DIR = Path(__file__).resolve().parents[3] / "measure" / "models"
_MAX_PROMPTS = 10
_MAX_TOKENS = 4000
_DEFAULT_MAX_TOKENS = 1000
_ARGS = ("prompts", "model", "max_tokens", "stop")


def _hosted_models():
    """name -> llm_config for every hosted model file under measure/models/.
    A file is hosted when its llm_config names an api_key."""
    found = {}
    for path in sorted(_MODELS_DIR.glob("*.yaml")):
        cfg = (yaml.safe_load(path.read_text()) or {}).get("llm_config") or {}
        if cfg.get("api_key"):
            found[path.stem] = cfg
    return found


def _backend_for(name, turn_backend):
    """A new backend object for `main` or for a hosted model file's name.

    `main` gets the settings of the turn's own backend, so the model is
    called the way it is when it answers turns. It is a separate object
    because the turn's backend counts truncated completions and records the
    size of its last reasoning, and a probe must not change either.
    """
    if name == "main":
        return _ChatBackend(
            server=turn_backend.server,
            model=turn_backend.model,
            base_url=turn_backend.base_url,
            is_reasoning=turn_backend.is_reasoning,
            api_key=turn_backend._api_key_var,
            reasoning_effort=turn_backend.reasoning_effort,
            extra_body=turn_backend.extra_body,
            reasoning_levels=turn_backend.reasoning_levels)
    return backend_from_llm_config(_hosted_models()[name])


def react_invoke(args, *, character_name=None, backend=None, logger=logger):
    """ReAct entry-point — see Skill.md for the args contract."""
    unknown = [k for k in args if k not in _ARGS]
    if unknown:
        return {"status": "error",
                "text": f"run-prompts: unknown argument(s) "
                        f"{', '.join(map(str, unknown))}; this tool takes "
                        f"only {', '.join(_ARGS)}"}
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
    name = str(args.get("model") or "main").strip()
    names = ["main"] + list(_hosted_models())
    if name not in names:
        return {"status": "error",
                "text": f"run-prompts: unknown model {name!r}; use one of "
                        f"{', '.join(names)}"}
    max_tokens = args.get("max_tokens", _DEFAULT_MAX_TOKENS)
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

    # Resolved before any prompt is sent: a missing key, an unreachable
    # server or a model with no configured temperature stops the call here.
    try:
        target = _backend_for(name, backend)
        model = target.resolved_model()
        temperature = target.temperature_for_model()
        effort = target.main_reasoning_effort() or target.reasoning_effort
    except Exception as e:
        logger.warning(f"run-prompts: model {name!r} not usable: {e}")
        return {"status": "error",
                "text": f"run-prompts: model {name!r} cannot be used: {e}"}

    if target.is_cloud and not prompt_allowance.spend(len(prompts)):
        return {"status": "error",
                "text": f"run-prompts: this call would send {len(prompts)} "
                        f"prompt(s) to a hosted model and Bruce's allowance "
                        f"has {prompt_allowance.remaining()} left. Nothing "
                        f"was sent. Only Bruce can raise it: tell him what "
                        f"you want to compare and how many prompts it needs."}

    results = []
    for prompt in prompts:
        entry = {"prompt": prompt}
        try:
            entry["completion"] = target.chat(
                [{"role": "user", "content": prompt}],
                max_tokens=max_tokens, stops=stop)
            entry["reasoning"] = target.last_reasoning
            entry["finish_reason"] = target.last_finish_reason
        except Exception as e:
            logger.warning(f"run-prompts: a prompt failed on {name!r}: {e}")
            entry["error"] = str(e)
        results.append(entry)

    report = {
        "model": name,
        "model_id": model,
        "hosted": bool(target.is_cloud),
        "temperature": temperature,
        "top_p": TOP_P,
        "reasoning_effort": effort or "(none sent)",
        "max_tokens": max_tokens,
        "results": results,
    }
    if target.is_cloud:
        report["hosted_prompts_left"] = prompt_allowance.remaining()
    if target.extra_body:
        # A model file may set reasoning or provider routing here instead.
        report["extra_request_fields"] = target.extra_body
    text = json.dumps(report, indent=2, ensure_ascii=False)
    if all("error" in r for r in results):
        return {"status": "error",
                "text": "run-prompts: every prompt failed. " + text}
    return {"status": "ok", "text": text}
