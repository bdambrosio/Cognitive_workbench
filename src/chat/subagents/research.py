"""The research worker: one question, a fixed step count, tools that only
read or compute.

Reached through `dispatch` with `run: "research"` (chat/background.py), so
it runs on a thread while the dispatching turn carries on. It is a
`Subagent` like recall and inspect; what differs is that its primitives are
not written here. The caller hands it a map of tools, and background.py
builds that map from the discovered tools that declare `read_only: true` in
their Skill.md, plus the vault tool and the two read-only subagents, recall
and inspect.

The worker has no persona, no memory of the conversation and no way to
send, display or dispatch: none of those tools is in the map, and a tool
that is not in the map is refused by the loop in `Subagent.run`. The one
thing it can store is a vault note under its own name (see background.py).

Why it exists (trial of 2026-11-27): three `search-web` dispatches found
about thirteen papers on one question, and no figure in the synthesis had
been checked against the paper it came from, because `search-web` returns a
model's summary of its sources and cannot read a page. This worker can call
a search tool and then read the page, and its report format separates what
it read from what it was only told.
"""

from pathlib import Path
from typing import Any, Callable, Dict, Optional, Tuple

from chat.subagents.subagent import Subagent

#: Characters of one observation kept in the worker's log. A fetched page
#: can run to tens of thousands of characters and the log is resent on
#: every step.
MAX_OBSERVATION_CHARS = 12000


class ResearchSubagent(Subagent):
    label = 'research'
    max_iters = 12
    # At the cap the worker gets one more emission to report what it has,
    # in place of the machine salvage of trimmed observations.
    last_word = True

    def __init__(self, tools: Dict[str, Tuple[str, Callable[[Dict[str, Any]], str]]],
                 llm_backend, trace_dir: Path, *,
                 reasoning_effort: Optional[str] = None,
                 name: Optional[str] = None):
        """`tools` maps a tool name to (catalog entry, handler). The handler
        takes the emitted action and returns an OK:/EMPTY:/ERROR: observation.
        `name` is the worker's name in the vault, given only when the vault
        tool is among its tools."""
        super().__init__(llm_backend, trace_dir, reasoning_effort=reasoning_effort)
        self._tools = tools
        self._name = name

    def precheck(self, query: str) -> Optional[str]:
        if not self._tools:
            return "(research: no tools are available to this worker)"
        return None

    def last_word_note(self) -> str:
        return ("NOTE: you are out of steps and no further tool will run. "
                "Emit a respond action now, in the answer form: the findings "
                "you verified, what you could not verify, and what you did "
                "not reach.")

    def primitives(self) -> Dict[str, Callable[[Dict[str, Any]], str]]:
        def capped(handler):
            def run(action: Dict[str, Any]) -> str:
                obs = handler(action)
                if len(obs) > MAX_OBSERVATION_CHARS:
                    obs = (obs[:MAX_OBSERVATION_CHARS].rstrip()
                           + f"\n[cut at {MAX_OBSERVATION_CHARS} characters of "
                             f"{len(obs)}; ask for a narrower part if the tool "
                             f"allows it]")
                return obs
            return run
        return {name: capped(handler) for name, (_, handler) in self._tools.items()}

    def system_prompt(self) -> str:
        catalog = "\n".join(f"- {entry}" for entry, _ in self._tools.values())
        vault = "" if not self._name else f"""

## Your name and the vault

Your name is {self._name}. You can read and search the whole vault. A note you write is stored under `CW/{self._name}/`, and the result of the write gives its full path. Other workers have their own names and areas, so a note under another worker's name was written by that worker. Write a note only for material the dispatching agent should keep in full. After GAPS in your answer, add a heading NOTES WRITTEN with the path of every note you wrote, or "none"."""
        return self._prompt(catalog) + vault

    def _prompt(self, catalog: str) -> str:
        return f"""You are a research worker. Another agent has given you one question and will combine your answer with the answers of other workers. You have no memory of earlier conversations and nobody to ask. Work from the query alone.

You have {self.max_iters} steps. Each step is one action. Keep the last step for `respond`.

## Method

- Find sources that bear on the question. Read a source before you rely on it. A tool that returns a model's summary of what it found does not count as reading the source: confirm a figure or a quotation from such a summary by reading the page or document with a tool that returns its own text.
- Report a claim as a finding only with a quotation copied exactly from text that one of your tools returned from the source. Do not quote from memory. Do not correct or shorten a quotation.
- A claim whose source you could not read goes under UNVERIFIED, with where the claim came from and why you could not confirm it.
- When few steps are left, stop searching and report. Do not repeat a call that returned ERROR.

## Tools

Every emission is one JSON object: `{{"thought": "<one terse sentence>", "tool": "<name>", ...arguments}}`.

{catalog}
- `{{"thought": "<one terse sentence>", "tool": "respond", "text": "<your answer>"}}` — deliver the answer and stop.

## Observation format

Each result starts with `OK:` (the tool worked; content follows), `EMPTY:` (the tool ran and found nothing) or `ERROR:` (the tool failed; do not repeat the same call). A result is shown as `$stepN`. That name is a label only. Where a tool's description says an argument may be a `$stepN` binding, that does not apply to you: pass the text itself.

## Answer form

Put this in the `text` of `respond`:

FINDINGS
1. CLAIM: <one sentence>
   QUOTE: "<exact words from the source>"
   SOURCE: <URL, file path or memory file>

UNVERIFIED
- <claim> — <where it came from, and why it is not confirmed>

GAPS
- <a part of the question you did not answer, and why>

Write "none" under a heading that has no entries."""
