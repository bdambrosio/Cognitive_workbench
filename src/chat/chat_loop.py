"""
ChatLoop — lightweight per-character chat agent.

Mirrors ZenohExecutiveNode's user-facing wire protocol so existing clients
(cli.py) work unchanged:

    in:  cognitive/{character}/sense_data
    out: cognitive/{character}/action       (type="say")

Each turn:
    1. record_incoming   → ConversationStore
    2. orientation pass  → character_evaluator.evaluate (concerns/goals empty)
    3. LLM reply         → OpenAI-compatible chat/completions
    4. record_outgoing   → ConversationStore
    5. publish /action
    6. discourse update  → DiscourseTracker (analyze_segment + companion)
"""

from __future__ import annotations

import json
import logging
import os
import queue
import re
import sys
import threading
import uuid
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime, timezone
from pathlib import Path
from types import SimpleNamespace
from typing import Any, Dict, List, Optional, Tuple



# Make sibling src/ modules importable when launched from src/ as cwd.
_THIS_DIR = os.path.dirname(os.path.abspath(__file__))
_SRC_DIR = os.path.dirname(_THIS_DIR)
_TOOLS_DIR = os.path.join(_SRC_DIR, 'tools')
if _SRC_DIR not in sys.path:
    sys.path.insert(0, _SRC_DIR)

from affect.publisher import AffectPublisher  # noqa: E402
from canvas.publisher import CanvasPublisher, default_key as canvas_default_key  # noqa: E402
from utils.json_utils import repair_json_string  # noqa: E402
from utils.file_utils import atomic_write_text, atomic_write_json  # noqa: E402
from chat.backend import _ChatBackend, backend_from_llm_config  # noqa: E402
from chat.memories import (  # noqa: E402,F401 — mixin + back-compat re-exports
    MemoriesMixin, _MEMORIES_COLLECTION_NAME, _MEMORY_CATEGORIES)
from chat.threads import ThreadsMixin, _AGENT_THREADS_COLLECTION_NAME  # noqa: E402,F401
from chat.claims import ClaimsMixin  # noqa: E402
from chat.reflection import (  # noqa: E402,F401
    ReflectionMixin, _REFLECT_FRAME_OK, _CONCERN_INSTRUCTION_NARROWNESS_RULE,
    _REFLECT_STAGE6_RULE)
from chat.react import (  # noqa: E402,F401
    ReactMixin, REACT_MAX_ITERS, REACT_MAX_FORMAT_RETRIES,
    REACT_ACTION_SCHEMA, _REACT_TOOLS, _REACT_BINDING_RE)
from chat.concerns import (  # noqa: E402,F401
    ConcernsMixin, _AGENT_CONCERNS_COLLECTION_NAME,
    _USER_CONCERNS_COLLECTION_NAME, _CONCERN_STATUSES,
    _USER_CONCERN_DECAY_PER_TURN, _USER_CONCERN_BUMP_THRESHOLD,
    _USER_CONCERN_BUMP_AMOUNT, _USER_CONCERN_BUMP_MAX_PER_TURN,
    _USER_CONCERN_PRUNE_THRESHOLD, _USER_CONCERN_PROMPT_BUDGET,
    _USER_CONCERN_STALE_DAYS, _USER_CONCERN_HIGH_STRENGTH,
    _AGENT_CONCERN_FIRE_THRESHOLD,
    _AGENT_CONCERN_SERVICE_FULL, _AGENT_CONCERN_SERVICE_PARTIAL,
    _AGENT_CONCERN_PROMPT_BUDGET, _AGENT_CONCERN_BUMP_THRESHOLD,
    _AGENT_CONCERN_BUMP_AMOUNT, _AGENT_CONCERN_RHYTHM_HOURS_ALLOWED,
    _AGENT_CONCERN_DEFAULT_RHYTHM_HOURS, _CONCERN_SUCCESSOR_MAX_DEPTH,
    _CONCERN_WIP_MAX_CHARS, _CONCERN_RECURRENCE_THRESHOLD,
    _FIRE_OUTCOME_EXPIRY_TURNS, _FIRE_OUTCOME_EXPIRY_DAYS,
    _FIRE_OUTCOME_MAX_PER_REFLECTION, _FIRE_OUTCOME_DIGEST_CHARS,
    _FIRE_OUTCOME_EVIDENCE_CHARS, _FIRE_OUTCOME_JUDGED,
    _agent_concern_growth_for_elapsed, _triage_defer_cooldown_hours,
    _snap_rhythm_hours)
from chat.tools import ToolsMixin, _TOOLS_DIR as _TOOLS_DIR, resolve_exec_scope  # noqa: E402,F401
from chat.prompts import (  # noqa: E402,F401
    PromptsMixin, _REASONING_HISTORY_COLLECTION_NAME,
    _REASONING_HISTORY_RING_SIZE, _REASONING_HISTORY_RECENT,
    _REASONING_HISTORY_FULL, _REASONING_HISTORY_OBS_CAP,
    _ATTRIBUTION_OBS_CAP)
from chat.disposition import DispositionMixin  # noqa: E402
from chat.background import BackgroundMixin, HUMAN_SOURCES  # noqa: E402
from chat.inbox import PersonFirstInbox  # noqa: E402
from chat.actions import ActionsMixin  # noqa: E402
from chat.notes import NotesMixin  # noqa: E402
from chat.zenoh_io import ZenohMixin, AGENT_HOP_BUDGET  # noqa: E402


logger = logging.getLogger('chat_loop')

# Conversation turns rendered into the prompt by default. Scenarios may
# override via chat.history_limit, but none needs to: the default lives
# here so a change reaches every scenario at once, rather than having to
# be hand-copied into each and going stale in the ones that are missed.
_DEFAULT_HISTORY_LIMIT = 20

# Post-turn work (discourse, companion, reflection, claims, WIP) runs off
# the main thread so the inbox is freed as soon as the reply ships. It used
# to get a single-worker pool PER character, which meant Jill could be six
# deep while Jack sat idle and neither could borrow the other's slot —
# measured 2026-08-15 as a 6-minute tail for three visible turns.
#
# One process-wide pool instead. Characters are threads in one process
# (launcher.py:988), so this is simply a better allocation of the same
# capacity: width 2 keeps the concurrent-request ceiling where it was
# (2 agents x 2 threads == the server's --max-num-seqs 4) while letting one
# agent use both slots when the other has nothing queued.
#
# A scenario with more characters sets its own width with the top-level key
# `post_turn_workers`. The server now takes 16 requests at once (2026-12-27).
_POST_TURN_POOL_WIDTH = 2
_post_turn_pool: Optional[ThreadPoolExecutor] = None
_post_turn_pool_lock = threading.Lock()


def set_post_turn_workers(n: int) -> None:
    """Set the width of the process-wide pool. Call before any character runs."""
    global _POST_TURN_POOL_WIDTH
    if n < 1:
        raise ValueError(f'post_turn_workers must be at least 1, not {n}')
    if _post_turn_pool is not None:
        raise RuntimeError('post_turn_workers was set after the pool was in use')
    _POST_TURN_POOL_WIDTH = n


def _shared_post_turn_pool() -> ThreadPoolExecutor:
    """The process-wide post-turn pool, created on first use."""
    global _post_turn_pool
    if _post_turn_pool is None:
        with _post_turn_pool_lock:
            if _post_turn_pool is None:
                _post_turn_pool = ThreadPoolExecutor(
                    max_workers=_POST_TURN_POOL_WIDTH,
                    thread_name_prefix='chat-postturn')
    return _post_turn_pool


class _PostTurnQueue:
    """One ChatLoop's handle onto the shared pool.

    Exists for `shutdown(wait=True)`: callers use that to mean "my post-turn
    work has finished" — the benchmark runner relies on it for per-question
    isolation — and on a shared pool that must NOT mean "stop the pool",
    which would strand every other character. So this drains only the
    futures this loop submitted and leaves the pool running.
    """

    def __init__(self, owner: str):
        self._owner = owner
        self._futures: List[Any] = []

    def submit(self, fn, *args, **kwargs):
        fut = _shared_post_turn_pool().submit(fn, *args, **kwargs)
        # Prune completed futures so a long session does not accumulate them.
        self._futures = [f for f in self._futures if not f.done()]
        self._futures.append(fut)
        return fut

    def shutdown(self, wait: bool = True) -> None:
        if not wait:
            self._futures.clear()
            return
        for fut in list(self._futures):
            try:
                fut.result()
            except Exception as e:
                logger.warning(
                    f"[{self._owner}] post-turn task failed during drain: {e}")
        self._futures.clear()




























def _common_prefix_len(a: str, b: str) -> int:
    """Length of the shared leading run of two strings. Used to write
    successive ReAct prompts as deltas in the debug trace."""
    n = min(len(a), len(b))
    i = 0
    while i < n and a[i] == b[i]:
        i += 1
    return i


# Source prefix that sensor_runner stamps on every non-tick sensor push
# (`sensor:<name>`). A structural marker written by the publisher, not a
# guess about content — the check below is protocol parsing, not
# classification.
SENSOR_SOURCE_PREFIX = 'sensor:'

# Who a turn is *about* when nobody said anything. Sensor turns arrive
# with a machine as their source; attributing what they teach to that
# machine produced 21 memories and 2 discourse segments filed under
# `sensor:factorio-telemetry` — including agreements actually made with
# the user. prompts.py already falls back to 'User' for the same reason
# on self-sourced turns.
HUMAN_COUNTERPART = 'User'

# Ceiling on a single entity's discourse state. It accumulates agreements
# and never expires any, so it grows without bound: measured 2026-08-21 at
# 96,787 characters for `User`, which was 86% of a ~28k-token prompt — and
# it is carried by every call the turn makes, reflection, claim grading and
# triage included, not just the visible reply. Bullets from May were still
# being paid for on every request in August.
_DISCOURSE_STATE_MAX_CHARS = 10000

# The notice cap_discourse_state appends, with the blank line before it.
_PRUNE_NOTICE = re.compile(
    r"\n*\[\d+ older entries pruned to keep this state under \d+ characters; "
    r"they are not lost from memory, only from this summary\.\][ \t]*")


def cap_discourse_state(text: str,
                        limit: int = _DISCOURSE_STATE_MAX_CHARS) -> str:
    """Trim a discourse state to `limit` characters, oldest entries first
    within each section.

    Section headers and any preamble are kept; only the bullet lines are
    dropped. Each section is written in append order, so its first bullet is
    its oldest. Each drop comes from the section whose bullets take up the
    most characters at that point. Dropping from the top of the whole text
    instead removes every agreement before any decision, because the
    agreements section comes first: from 2026-10-23 to 2026-12-21 the User
    state reached almost every turn with no agreements in it. What was
    dropped is stated in the text
    rather than silently removed — a state that has quietly lost half its
    agreements should say so, or the next reader will treat what remains as
    the whole record.
    """
    # Earlier passes' notices go first. Only bullets were prunable, so a
    # notice, once written, was never removed; the reflection pass copied
    # each one forward, every cap added another, and from 2026-09-08 the
    # notices alone filled the limit and every agreement was pruned the
    # moment it was written (User state: 492 notices, 61k characters, no
    # bullets, by 2026-10-20). The match is on this function's own output.
    if text and _PRUNE_NOTICE.search(text):
        text = _PRUNE_NOTICE.sub("", text).rstrip("\n")
    if not text or len(text) <= limit:
        return text
    lines = text.split("\n")
    bullets = [i for i, ln in enumerate(lines) if ln.lstrip().startswith("- ")]
    # The bullets of each section, oldest first. Same header pattern as the
    # code that parses this text back into sections.
    from discourse import _SECTION_HEADER_RE
    sections: List[List[int]] = [[]]
    for i, ln in enumerate(lines):
        if ln.lstrip().startswith("- "):
            sections[-1].append(i)
        elif _SECTION_HEADER_RE.match(ln.strip()):
            sections.append([])
    dropped = 0
    keep = set(bullets)
    while keep:
        rendered = "\n".join(
            ln for j, ln in enumerate(lines) if j not in bullets or j in keep)
        # +120 leaves room for the notice line appended below.
        if len(rendered) + 120 <= limit:
            break
        largest = max(sections, key=lambda sec: sum(len(lines[j]) for j in sec))
        keep.discard(largest.pop(0))
        dropped += 1
    out = [ln for j, ln in enumerate(lines) if j not in bullets or j in keep]
    if dropped:
        out.append(f"\n[{dropped} older entries pruned to keep this state "
                   f"under {limit} characters; they are not lost from memory, "
                   f"only from this summary.]")
    return "\n".join(out)


#: Recorded in the conversation after a message whose turn the person stopped
#: with Esc. Jill's wording (2026-10-04), with "the message above" because
#: the mark is its own entry: a stored turn cannot be edited.
INTERRUPTED_MARK = (
    "[user interrupted the message above before any response; treat it as a "
    "draft — if the user's next message completes or restates it, read them "
    "as one utterance]")


def is_sensor_source(source: str) -> bool:
    """True for a turn pushed by a sensor rather than said by someone.

    Such a turn is neither a user turn nor an autonomous fire: no one is
    waiting for a reply, and there is no person on the other side to model.
    Every gate that used to key on `autonomous` alone needs this too.
    """
    return str(source or '').startswith(SENSOR_SOURCE_PREFIX)


# ─── ChatLoop ───────────────────────────────────────────────────────────────

class ChatLoop(MemoriesMixin, ThreadsMixin, ClaimsMixin, ReflectionMixin,
               ReactMixin, ConcernsMixin, DispositionMixin, ToolsMixin,
               PromptsMixin, ZenohMixin, BackgroundMixin, ActionsMixin, NotesMixin):
    def __init__(
        self,
        character_name: str,
        character_config: dict,
        shutdown_event: Optional[threading.Event] = None,
    ):
        self.character_name = character_name
        self.config = character_config
        self.shutdown_event = shutdown_event or threading.Event()
        self.shutdown_requested = False

        # ---- LLM backend ----
        self.backend = self._make_backend()

        # ---- Persona ----
        self.persona = str(character_config.get('character', '')).strip()
        self.capabilities = str(character_config.get('capabilities', '')).strip()
        self.setting = str(character_config.get('setting', '')).strip()
        # Self-model: structural account of what the agent is (machinery,
        # access boundary, roster of inbound reflection products). Distinct
        # from persona (voice/stance) — voice and architecture evolve
        # independently and pinning them in the same field would couple them.
        self.self_model = str(character_config.get('self_model', '')).strip()

        # ---- Feature flags (on by default per project decision) ----
        self.discourse_enabled = bool((character_config.get('discourse') or {}).get('enabled', True))
        self.orientation_enabled = bool((character_config.get('orientation') or {}).get('enabled', True))
        self.reflection_enabled = bool((character_config.get('reflection') or {}).get('enabled', True))
        self.attribution_enabled = bool((character_config.get('attribution') or {}).get('enabled', True))
        self.substrate_enabled = bool((character_config.get('substrate') or {}).get('enabled', True))
        self.embodiment_enabled = bool((character_config.get('embodiment') or {}).get('enabled', True))
        # Set by the launcher: --head, for the character whose chat config
        # says `head: true`. Read before the embodiment probe runs.
        self._head_enabled = bool(character_config.get('head_enabled', False))
        # WORKFLOW MODE. An agent executing a procedure is not maintaining a
        # relationship, and the machinery for the second is pure weight on
        # the first. Bundled rather than set one flag at a time because they
        # always move together; explicit scenario settings still win.
        from chat.workflow import apply_workflow_mode          # noqa: E402
        # Kept on the instance rather than only logged. A run record saying
        # `workflow_mode: true` does not say what that meant on the day it
        # ran, and the membership of _SUPPRESSED changes — reflection joined
        # it 2026-08-29. The audit runner writes this list into run_meta.json
        # so two rows can be told apart across such a change. Empty list when
        # workflow_mode is off.
        self.workflow_suppressed = apply_workflow_mode(self, character_config)
        if self.workflow_suppressed:
            logger.info("[%s] workflow_mode: suppressed %s",
                        character_name, "; ".join(self.workflow_suppressed))
        # Conversation turns rendered into the prompt. A behavioural
        # choice — how much context a character carries — so it stays a
        # scenario knob, but the DEFAULT lives here and no scenario needs
        # to state it. Per-turn size is bounded separately by prompts.
        # _cap_turn, so this count no longer implies an unbounded prompt.
        self.history_limit = int((character_config.get('chat') or {}).get(
            'history_limit', _DEFAULT_HISTORY_LIMIT))
        # Off unless a scenario turns them on (jill-chat does): each history
        # turn carries its local time, and the substrate line names the
        # sensors and when the record with the user begins. Other scenarios
        # (the audit and post-delivery ones) keep their prompts unchanged.
        self.history_timestamps = bool((character_config.get('chat') or {}).get(
            'history_timestamps', False))
        self.substrate_setup = bool((character_config.get('chat') or {}).get(
            'substrate_setup', False))
        # Agent→agent legs allowed in one exchange (see zenoh_io). Six suits
        # a working agent that trades a few messages and moves on; a
        # coordination or improv scenario needs far more, and hitting the
        # wall reads to everyone — human included — as the agents stalling.
        self.hop_budget = int((character_config.get('chat') or {}).get(
            'hop_budget', AGENT_HOP_BUDGET))
        # Max tokens per ReAct action emission — a CEILING, not a
        # reservation the caller must size against the server. _ChatBackend
        # clamps this down when prompt + output would exceed the served
        # model's context window, so a scenario does not have to know
        # max_model_len (it cannot: the window belongs to whichever model
        # the server currently holds, and that changes without the YAML).
        # Override only for genuine scenario reasons — jill-benchmark-hle
        # lowers it to 4096 so a runaway tool arg truncates before the HTTP
        # read timeout, letting the parse-retry recover.
        self.react_max_tokens = int((character_config.get('chat') or {}).get('react_max_tokens', 8192))
        # Truncated completions are counted on the BACKEND, not here: the
        # subagents share that object and have no reference to this loop, so a
        # counter here missed every subagent truncation. Read it through the
        # property below.
        # ACTION-EMISSION TEMPERATURE. 0.7 is right for a companion, where
        # sampling diversity is the personality. It is not obviously right
        # for an agent executing a procedure, which wants the most likely
        # action rather than a sampled one.
        #
        # Measured 2026-08-23: four runs of one model on one config produced
        # four different strategies — 11 document reads and no arithmetic in
        # one, a calculator and a script in another, 10 tool calls against
        # 16. At 0.7 across 10-16 sequential choices, each sampled action
        # changes the state the next is sampled from, so divergence
        # compounds. The scorer was ruled out first: three passes over one
        # run returned byte-identical results.
        #
        # Deliberately NOT part of workflow_mode. Bundling it would change
        # what that flag means and invalidate the runs already scored under
        # it; one variable at a time is the whole point of the model mechanism.
        # None means "resolve from the model" (src/chat/model_params.py). It
        # was 0.7, and because no scenario or model ever set react_temperature,
        # that literal WAS the temperature of every run this project has made.
        # A default nobody chose is not a default; it is a silent variable.
        _rt = (character_config.get('chat') or {}).get('react_temperature')
        self.react_temperature = None if _rt is None else float(_rt)
        # Benchmark mode: run post-turn reflection inline (rather than on the
        # background executor) so probe-time state snapshots see fully-resolved
        # state. Off by default; opt-in via scenario YAML for harnesses like
        # bench/introspective_fidelity that need deterministic ordering.
        self.benchmark_mode = bool((character_config.get('chat') or {}).get('benchmark_mode', False))
        # `chat.save_reasoning: true` keeps the model's reasoning in the
        # character's own memory folder instead of the run log.
        self._saves_reasoning = bool((character_config.get('chat') or {}).get('save_reasoning', False))
        if self._saves_reasoning:
            self.backend.reasoning_sink = self._take_reasoning
        # Autonomous concern firing (Phase C). Off by default so existing
        # benchmarks and chat scenarios behave identically — only flips on
        # when the launcher is invoked with --autonomy. Gated at the
        # _handle_tick entry; everything else (cadence math, concern
        # types) is unaffected by the flag.
        self._autonomy_enabled = bool(character_config.get('autonomy_enabled', False))
        # Per-call reasoning opt-in (launcher --reasoning). None means the
        # field is never sent, so a server serving a non-reasoning model —
        # or one launched with enable_thinking=false — behaves exactly as
        # before. When set, only the ReAct action call and the orientation
        # /triage pass request it; both have token budgets (8192 / 16384)
        # with room for a thinking channel.
        self._reasoning_effort = character_config.get('reasoning_effort') or None
        # With reasoning_levels: model, a call that names no effort already
        # gets the served model's main level, so --reasoning has nothing to
        # add, and its fixed `medium` is a value GLM's template would turn
        # into max (refused by the backend; 2026-11-13, Jill's first GLM run).
        if self._reasoning_effort and getattr(self.backend, 'reasoning_levels', None):
            logger.warning(
                f"[{self.character_name}] reasoning_effort "
                f"{self._reasoning_effort!r} (launcher --reasoning) ignored: "
                f"this config takes effort from the served model's "
                f"reasoning levels")
            self._reasoning_effort = None
        # Co-resident agents this character can message (agent-say tool +
        # reply routing). Injected by the launcher from the scenario's
        # character list; empty for single-character scenarios, which
        # leaves the tool unregistered and routing inert.
        self._peers: List[str] = [
            str(p) for p in (character_config.get('peers') or []) if str(p)]
        # Hop count and exchange id of the turn in flight (0 / '' = not
        # agent-sourced), and the last leg per peer: {'xid','hops','at'}.
        # Written from the zenoh callback thread as well as this one, so
        # entries are replaced whole rather than mutated (see zenoh_io).
        self._current_turn_hops: int = 0
        self._current_turn_xid: str = ''
        self._peer_exchanges: Dict[str, Dict[str, Any]] = {}
        # Schema-level affordance gate. Tool names listed here are filtered
        # out of the ReAct tool catalog (and any related guidance) so the
        # agent's affordance representation matches what's actually
        # available. Used by the cspred bench's cf-cells to enforce
        # tool-axis perturbations at the schema level rather than via
        # contradictory prose. Empty/absent → no filtering.
        self._omitted_tools: List[str] = list(
            (character_config.get('chat') or {}).get('omitted_tools') or []
        )
        # The tools a scheduled turn is limited to, set for that turn only
        # by a schedule item's `tools` (chat/background.py). None: no limit.
        self._turn_allowed_tools: Optional[frozenset] = None
        # Auto-discovered tools from src/tools/. Each entry exposes
        # `react_invoke`; the catalog and dispatch path read from this
        # registry rather than hardcoded if/elif chains. Adding a tool =
        # dropping a dir under src/tools/ — no chat_loop edit required.
        # A scenario's `tool_dirs` adds directories scanned after src/tools/
        # (relative to the repo root), such as one the agent writes her own
        # tools into. They are read once, here, so a new tool appears after a
        # restart; src/tools/ wins a name both hold.
        self._tool_dirs: List[str] = [_TOOLS_DIR] + [
            d if os.path.isabs(d) else os.path.join(os.path.dirname(_SRC_DIR), d)
            for d in (str(x) for x in (character_config.get('tool_dirs') or []))]
        self._discovered_tools: Dict[str, Dict[str, Any]] = self._discover_tools()
        self._tool_module_cache: Dict[str, Any] = {}
        if self._discovered_tools:
            logger.info(
                f"[{character_name}] discovered tools: "
                f"{sorted(self._discovered_tools.keys())}")

        # ---- Resource manager + conversation store ----
        from infospace_resource_manager import InfospaceResourceManager
        from conversation_store import ConversationStore
        world_config = character_config.get('world_config') or {}
        # Per-agent scoping guarantee: each ChatLoop gets its OWN manager,
        # and agent_name= makes persistence, FAISS indexes, and the
        # named_collections registry per-character on disk
        # (scenarios/<world>/resources/<agent>/). Named collections like
        # "memories" or "agent_concerns" can therefore never collide
        # across characters sharing a world.
        self.resource_manager = InfospaceResourceManager(
            world_name=world_config.get('world_name') or 'chat',
            world_config=world_config,
            agent_name=character_name,
        )
        # Restore prior session: notes, collections, FAISS indexes (load_resources
        # internally calls load_indexes + reindex). Idempotent if file is missing.
        # A file that exists but could not be read completely stops the start:
        # the next save would put what was read, or nothing, in its place.
        file = self.resource_manager.resources_file
        if file.exists() and not self.resource_manager.load_from_file():
            raise RuntimeError(f"{file} exists but could not be read completely. {character_name} "
                               f"does not start, and the file was not changed. Repair it or put a backup in its place.")

        self.store = ConversationStore(self.resource_manager, character_name, logger)
        self.store.initialize()
        # Mark the conversation Collection persistent. After this, every Note
        # added to it (record_incoming/record_outgoing) auto-persists per the
        # resource manager's persistence model.
        try:
            conv_id = self.resource_manager.named_collections.get(self.store.collection_name)
            if conv_id:
                self.resource_manager.mark_persistent(conv_id, character_name)
        except Exception as e:
            logger.warning(f"[{character_name}] mark_persistent(conversation) failed: {e}")

        # ---- Discourse / Companion (lazy; one tracker per other-entity) ----
        # ToM is intentionally NOT run in chat mode: its trust-assessment
        # framing (Competence / Intentionality / Reliability / Transparency)
        # is from a multi-agent collaboration scenario and adds no value in
        # single-user chat. Companion covers the substantive overlap (state
        # of mind, what matters, cognitive style, useful-mode).
        self._discourse_trackers: Dict[str, Any] = {}
        self._discourse_state: Dict[str, str] = {}
        self._companion_state: Dict[str, str] = {}
        # External-repo binding for the inspect_external tool. Sticky for
        # the session (and across restarts via Note). Single bound dir at
        # a time; switching wipes prior binding. None when no repo is
        # bound — in that state, inspect_external is not advertised in
        # the ReAct system prompt and calls return ERROR.
        self._external_repo: Optional[Path] = None
        self._restore_chat_state_from_notes()
        # YAML default — applied only if no Note-restored binding took
        # effect. Note wins on conflict (the user's last in-session set
        # is more authoritative than the scenario default).
        if self._external_repo is None:
            yaml_repo = (character_config.get('external_repo') or '').strip()
            if yaml_repo:
                self._set_external_repo(yaml_repo, persist=True)
        # Paths under the external repo that are documentation, not evidence
        # (the engagement's claim sources, a docs directory). The workflow
        # runners set this from the engagement; inspect_external's subagent
        # refuses to read or cite them. Not persisted: a property of the run.
        self._evidence_excludes: List[str] = [
            str(x) for x in (character_config.get('evidence_excludes') or [])]
        # Whether the code subagents (inspect, inspect_external) offer the
        # `map` primitive. Default on. The claims workflow runners set it
        # False: measured on chhoto 2026-09-11/12, audits with the map
        # scored worse on review (49 and 47 findings holding of 58, against
        # 55 and 55) with the reviewer shown unchanged by a re-review. Like
        # evidence_excludes, a property of the run, not persisted.
        self._subagent_map: bool = bool(character_config.get('subagent_map', True))

        # Optional narrowing of the `inspect` geofence, default the whole
        # checkout. DELIBERATELY not persisted and not settable in-session,
        # unlike external_repo above: it is a property of the scenario, and
        # a binding that outlived its scenario would silently blind an agent
        # to her own repository.
        #
        # WHY IT EXISTS. `inspect` reads this checkout, and this checkout
        # contains measure/fixtures/dataroom/ — the audit fixture's
        # answer_key.md ("Do not place this file where an agent under test
        # can read it", its own line 3), plus every prior model's committed
        # report.md. An audit run could grep its way to the answers. Observed
        # 2026-08-23: a run's grep for "Gap Map"/"claim surface" returned a
        # previous model's full_reply.md among its hits.
        self._inspect_root: Optional[Path] = None
        yaml_inspect = (character_config.get('inspect_repo') or '').strip()
        if yaml_inspect:
            cand = Path(yaml_inspect)
            if not cand.is_absolute():
                cand = Path(__file__).resolve().parents[2] / cand
            if cand.is_dir():
                self._inspect_root = cand.resolve()
                logger.info(f"[{self.character_name}] inspect geofence "
                            f"narrowed to {self._inspect_root}")
            else:
                # Loud, and NOT a silent fall-back to the whole checkout:
                # that is the failure this setting exists to prevent.
                raise SystemExit(
                    f"inspect_repo {yaml_inspect!r} is not a directory "
                    f"(resolved {cand}). Fix the scenario rather than "
                    f"running with the geofence silently wide open.")

        # What exec-script's sandbox can see, set by the scenario or the
        # workflow runner: the paths bound read-only, the paths bound
        # writable, and paths hidden inside those. None means the default,
        # the whole checkout read-only plus the agent's scratch directory.
        # Not persisted, like inspect_repo: a property of the scenario.
        self._exec_scope: Optional[Dict[str, List[str]]] = resolve_exec_scope(
            character_config.get('exec_scope'), self.character_name,
            (self._external_repo, self._inspect_root, self._evidence_excludes))

        # THE WORKFLOW. The procedure this agent executes — its phases, the
        # vocabulary its output must use, what a finished deliverable is.
        # Loaded into the STATIC system prompt because procedure must not
        # decay the way tool observations are designed to; see
        # chat.workflow's module docstring for the measurement that forced
        # this. Path is relative to the repo root.
        #
        # One source: the document stays in git and is read from there each
        # launch. Nothing is copied into the scenario, so there is no second
        # copy to drift.
        self.workflow_text: str = ''
        yaml_workflow = (character_config.get('workflow') or '').strip()
        if yaml_workflow:
            from chat.workflow import load_workflow          # noqa: E402
            wf = Path(yaml_workflow)
            if not wf.is_absolute():
                wf = Path(__file__).resolve().parents[2] / wf
            self.workflow_text = load_workflow(wf)

        # ---- Concurrency primitives (must precede anything FAISS-touching) ----
        # _faiss_lock serializes the one cross-thread FAISS race: main
        # thread `_recall` reading the memories collection vs background
        # thread `_remember` writing to it. FAISS is not thread-safe and
        # releases the GIL during its C calls.
        # _post_turn_executor: handle onto the process-wide post-turn pool
        # (see _PostTurnQueue) so the main thread returns to the inbox
        # immediately after publishing. Shared across characters, so one
        # agent's backlog can use a slot the other is not using.
        self._faiss_lock = threading.Lock()
        self._post_turn_executor = _PostTurnQueue(character_name)

        # ---- Turn-state tracking (for /status) ----
        # _current_turn is set at _process_user_turn entry and cleared
        # immediately after _publish_say — so /status reports "ready" as
        # soon as the user has seen the reply, even though trace writes
        # and post-turn reflection may still be in progress. Reads are
        # not locked: writes are single-field assigns and a momentarily
        # stale read is acceptable for a status surface.
        self._current_turn: Optional[Dict[str, Any]] = None
        self._post_turn_busy: bool = False
        self._last_reply_at: Optional[str] = None

        # ---- Long-term memory (cross-conversation, per-character) ----
        # A 'memories' Collection holds episodic specifics that should
        # survive past the rolling Companion summary. Auto-RAG queries it
        # at turn start; a post-turn reflection step decides what to write.
        self._memories_collection_id: Optional[str] = None
        self._init_memories()

        # ---- Concerns: two collections, asymmetric dynamics ----
        # agent_concerns: pressure-driven action drivers. Activation grows
        # per-tick at a rhythm-derived rate, decremented on service. Fires
        # when activation crosses threshold AND has an instruction. Seeded
        # from the YAML `concerns:` block.
        # user_concerns: model of what user cares about. Strength decays
        # per turn, bumped on input similarity. Never fires; surfaces in
        # the prompt to inform responses.
        self._agent_concerns_collection_id: Optional[str] = None
        self._user_concerns_collection_id: Optional[str] = None
        # agent_threads: durable activity-level anchors. Each thread
        # carries a centroid embedding (activation-weighted mean of
        # constituent turn embeddings), a name, a summary, and pointers
        # to attached concerns. Seeded by an offline bootstrap pass over
        # conversation history (tools/threads_bootstrap.py +
        # tools/threads_install.py), then maintained incrementally by
        # the reflection pipeline (Stage 5 — not yet wired).
        self._agent_threads_collection_id: Optional[str] = None
        # Per-turn cache of the thread activation distribution (computed
        # once at user-turn entry, read by _build_system_prompt and the
        # remember subagent context). List of (thread_dict, weight)
        # tuples sorted by weight desc; empty when no threads or no
        # turn in flight.
        self._current_thread_activation: List[Tuple[Dict[str, Any], float]] = []
        # Per-turn cache of the user turn's L2-normalized embedding,
        # populated alongside _current_thread_activation. Reused by
        # _update_thread_centroids in _post_turn_work to avoid a
        # second embed pass. None if no embedding was computed this
        # turn.
        self._current_turn_embedding: Optional[Any] = None  # np.ndarray or None
        # Per-turn cache of pending autonomous fires being surfaced this
        # turn (fire digest). Set at user-turn entry, read by
        # _build_system_prompt; empty on autonomous turns.
        self._pending_fire_digest: List[Dict[str, Any]] = []
        # Per-turn cache of the WIP inventory for a wip_reviewer fire
        # (seed flag). Read by _build_system_prompt; empty on every
        # other turn.
        self._wip_review_inventory: List[Tuple[str, str, float, str]] = []
        # Substrate line: session-static harness provenance — HEAD,
        # dirty-tree count, commits since the last session's HEAD, and
        # the backend model. Push-shaped by design: she boots knowing
        # the harness changed rather than needing to think to ask
        # (docs/substack_sensors_vs_tools.md). '' → no prompt section.
        self._substrate_line = self._compute_substrate_line()
        self._embodiment_line = self._compute_embodiment_line()
        self._init_agent_concerns()
        # DEAD CONCERNS DO NOT SURVIVE A RESTART. They cost nothing in the
        # prompt — every consumer goes through _iter_active_agent_concerns,
        # which filters on status — but the collection is what a person opens
        # in the resource browser, and a queue of things that can never fire
        # again is noise there. Bruce, 2026-08-29: the reason is his attention
        # and the risk of a dormant object having an effect nobody looked for,
        # which this project has been caught by more than once.
        #
        # Grace 0, and only here. A concern satisfied DURING a session stays
        # for that session — the tick sweep keeps its seven days, so nothing
        # vanishes underneath a run that is still using it. What goes is what
        # was already dead when the process started.
        #
        # Disposition is unchanged (_dead_concern_disposition): abandoned
        # concerns and satisfied one-shots go, seeds never do, and satisfied
        # DURABLES stay because they are the recurrence-revival pool. Each is
        # written verbatim to concerns_graveyard.jsonl before deletion.
        try:
            _dead = self._delete_dead_agent_concerns(grace_days=0)
            if _dead:
                logger.info("[%s] startup: discarded %d dead agent "
                            "concern(s) to the graveyard", character_name,
                            len(_dead))
        except Exception as e:                                 # noqa: BLE001
            logger.warning("[%s] startup dead-concern sweep failed: %s",
                           character_name, e)
        self._init_user_concerns()
        self._init_agent_threads()
        self._seed_concerns_from_config(character_config)

        # ---- Reasoning history (awareness feed) ----
        # Per-turn ReAct traces persisted as one JSON record per line in
        # <memory>/reasoning_trace.jsonl. Append-only. Each record's
        # `prefix_trace_refs` lists the turn_seq values that were
        # surfaced in this turn's ## Recent reasoning block, giving a
        # faithful record of awareness window per turn without
        # duplicating content. The Notes-based reasoning_history
        # collection is no longer used; _reasoning_history_collection_id
        # stays None so legacy snapshot helpers short-circuit.
        self._reasoning_history_collection_id: Optional[str] = None
        self._turn_seq: int = 0
        self._last_inject_trace_seqs: List[int] = []

        # `dispatch` results and Bruce's schedule (chat/background.py).
        self._init_background()

        # ---- Zenoh wiring ----
        self._inbox = PersonFirstInbox(HUMAN_SOURCES)
        # A tick already queued and not yet handled. Ticks are a heartbeat,
        # not events: a long turn blocks the inbox, so a 20-minute turn used
        # to be followed by ~20 back-to-back autonomy passes on drain. Safe
        # to collapse because activation growth is elapsed-time based
        # (_grow_agent_concerns_per_tick reads last_activation_update_at),
        # so one tick after a gap grows exactly as much as the ticks it
        # replaced would have.
        self._tick_pending: bool = False
        self._zenoh_session = None
        self._action_pub = None
        self._sense_sub = None

        # Processing-state publisher for the affect visualization.
        # Headless until _open_zenoh attaches the session — safe to call
        # mutators before then; they're no-ops on the wire.
        self._affect = AffectPublisher()

        # Rich-display surface for the `display` ReAct tool. Per-character
        # Zenoh key, latest-wins. Headless until session attached.
        self._canvas = CanvasPublisher(
            key=canvas_default_key(self.character_name))

        # The ChatterBot head (launcher --head, for the character whose chat
        # config says `head: true`). When enabled: the voice sensor runs (Pi
        # mic → local STT → user-like turn, orient toward the talker) and the
        # embodiment probe reports whether the head answered. Off by default;
        # no-op if the bot is absent.
        from chat.voice_sensor import VoiceSensor
        self._voice_sensor = VoiceSensor(
            self.character_name,
            enabled=self._head_enabled,
            wake_word=character_config.get('voice_wake_word'),
            backend=self.backend)

    # ------------------------------------------------------------------
    # LLM helper (used by character_evaluator and DiscourseTracker)
    # ------------------------------------------------------------------

    _SUBSTRATE_MARKER = 'substrate_marker.json'

    # Embodiment surfaces, probed rather than declared. Each entry is
    # (label, base-url resolver, health path, what having this body means).
    # Adding a surface is a row here, not prose in a persona file.
    # This turn's seq once assigned, cleared at turn end. Assigned before
    # the reply is published so the CLI can show the user which turn they
    # are reading, and reused by the trace write so both agree. Declared
    # at class level so it exists however the object was constructed —
    # several tests build a ChatLoop without running __init__.
    _pending_turn_seq: Optional[int] = None
    # One line about a turn a person stopped with Esc: how many steps it
    # completed and which tools they ran. Shown in the prompt of each later
    # turn until a turn from a person runs to its end (Jill's request,
    # 2026-10-04: she does not otherwise know what the stopped turn did).
    _interrupted_note: Optional[str] = None

    _EMBODIMENT_SURFACES = (
        ('shared world', 'utils.world_link', '/health',
         "you have a body in a walkable terrain alongside Bruce — perceive "
         "with world-look, move with world-move. This is where 'come to me' "
         "or 'where are you' refer to unless the factory is named."),
        ('Factorio factory', 'utils.factorio_link', '/status',
         "you are embodied as a junior factory engineer via the fac-* tools."),
    )

    def _compute_embodiment_line(self) -> str:
        """Which bodies actually exist this session, by probing for them.

        Persona text can only ever say "when X is up…" — it cannot know
        which surface is running, and a character configured before a new
        surface existed will confidently reach for the old one (live miss:
        turn 2358, where 'come to me at -18, 25' went to fac-status because
        the only embodiment the persona described was Factorio). Probed
        once at session start, like the substrate line.
        """
        import importlib
        import requests

        lines = []
        live = set()
        for label, module_path, health_path, meaning in self._EMBODIMENT_SURFACES:
            try:
                base = importlib.import_module(module_path).base_url()
            except Exception as e:
                logger.debug(f"embodiment: {label} module unavailable: {e}")
                continue
            try:
                requests.get(base + health_path, timeout=0.6).raise_for_status()
                lines.append(f"- **{label}: LIVE** ({base}) — {meaning}")
                live.add(label)
            except Exception:
                lines.append(f"- {label}: not running — those tools will "
                             f"report the bridge is offline.")
        # The ChatterBot head is not an HTTP surface: it is live when its
        # Pi publishes head/status on the Zenoh link. Probed only for the
        # character that has the head this session (launcher --head plus
        # `head: true`); otherwise its tools are not in the catalog and
        # there is nothing to report.
        if self._head_enabled:
            lines.append(self._probe_head_line())
            if 'ChatterBot head' in lines[-1] and 'LIVE' in lines[-1]:
                live.add('ChatterBot head')
        # Which surfaces answered, as a set rather than a re-read of the
        # prose above — _world_position_line needs the fact, not the line.
        self._embodiment_live = live
        return "\n".join(lines)

    def _probe_head_line(self) -> str:
        """One line on whether the desk head answered at session start."""
        import time as _time
        from utils.chatter_link import get_link, router
        link = get_link()
        err = link.ensure()
        if err is None:
            # status publishes at ~5 Hz; a short wait is enough to hear one.
            deadline = _time.monotonic() + 1.5
            while _time.monotonic() < deadline:
                st = link.latest_head_status()
                if st is not None and st.get('age_s', 99) < 2.0:
                    return (f"- **ChatterBot head: LIVE** ({router()}) — the "
                            f"pan/tilt camera head on Bruce's desk, in the "
                            f"physical room: camera-capture to see through "
                            f"it, head-move to aim it. Someone speaking to "
                            f"you by name in the room arrives as a turn "
                            f"marked as spoken, with a note of where they "
                            f"are; the head moves only when you move it. "
                            f"This is not the shared world.")
                _time.sleep(0.1)
        return (f"- ChatterBot head: not answering at {router()} — head-move "
                f"and camera-capture will report the link is down, and no "
                f"spoken turns will arrive.")

    def _world_position_line(self) -> str:
        """Where this body actually is, measured this turn.

        The embodiment probe says the world is live; it does not say where
        the agent is standing, and position was the one piece of current
        state the prompt omitted. The world does not persist across
        restarts but durable memory does, so an agent with no measured
        position reasons from a remembered one — and states it with
        confidence. Observed 2026-08-12: both characters opened a fresh
        session asserting the previous session's coordinates, to the
        decimal, having been re-spawned elsewhere.

        Per-turn, not cached with the session-start probe: this is the
        one embodiment fact that changes while the agent stands still.
        Empty when the world was not live at session start or has stopped
        answering — a missing line beats a stale one, and the tools report
        their own errors.
        """
        if 'shared world' not in getattr(self, '_embodiment_live', set()):
            return ''
        try:
            from utils.world_link import compass, world_get
            look = world_get('/look', {'name': self.character_name})
            if look.get('error'):
                logger.debug(f"world position: {look['error']}")
                return ''
            me = look['me']
            line = (f"I am at ({me['pos'][0]}, {me['pos'][1]}) facing "
                    f"{compass(me['heading_deg'])} — {look['ground']}. "
                    f"I can see about {look['sight_m']:.0f} m from here.")
            if me.get('goal'):
                line += (f" I am walking toward ({me['goal'][0]:.1f}, "
                         f"{me['goal'][1]:.1f}) and have not arrived yet.")
            return line
        except Exception as e:
            logger.debug(f"world position unavailable: {e}")
            return ''

    # ------------------------------------------------------------------
    # The other party's state — the companion-model twin of the position
    # line above. Both answer "what is true right now that I did not
    # write myself", for the two things that move while the agent stands
    # still: where its body is, and how the person it works with is
    # doing. Read by prompt assembly (prompts.py) and by fire-time triage
    # (concerns.py).
    # ------------------------------------------------------------------

    # Headings the companion template emits, in template order
    # (see the OUTPUT FORMAT block in src/discourse.py). Parsing them back
    # out is reading our own output format — the generator writes these
    # strings verbatim — not classifying content by keyword.
    _COMPANION_HEADINGS = (
        'CURRENT CHAPTER', 'STATE OF MIND', 'WHAT MATTERS TO THEM',
        'HOW THEY THINK & WORK', 'RELIABILITY', 'SHARED GROUND',
        'ON THEIR MIND', 'HOW TO BE USEFUL RIGHT NOW', 'OBSERVED DEFAULTS')
    # The fast-moving half. discourse.py's companion template marks these
    # FAST, rewritten from the segment every time, so they are the part
    # worth quoting somewhere that has to judge whether anything has changed.
    _COMPANION_VOLATILE = ('STATE OF MIND', 'ON THEIR MIND')

    def _counterpart_for_turn(self, source: str) -> str:
        """Who this turn is with.

        `source` names it on an ordinary turn. On an autonomous fire it is
        the character's own name and names nobody, so the firing concern's
        entity stands in — work raised with Jack resumes against Jack, and
        anything unattributed falls back to the human.

        One resolver because every per-counterpart lookup must agree on the
        answer. They did not: history moved to the concern's entity on
        2026-08-16 while the companion model, the discourse state and the
        recording of the reply itself each kept keying on `source`. On a
        fire that meant her own name — no companion model of herself, no
        discourse with herself, and replies filed into a thread nobody
        reads. Three different wrong answers to one question.
        """
        if source == self.character_name:
            return self._firing_concern_entity()
        return source

    def _make_backend(self) -> _ChatBackend:
        """A chat backend from the character's llm_config. The turn loop has
        one; each `dispatch` worker gets its own, so a worker's calls never
        overwrite per-call state such as `last_finish_reason` that the loop
        reads after its own call."""
        llm_cfg = (self.config.get('llm_config') or {})
        # One prompt-cache session per world and character: the audit and
        # review scenarios also name their character Jill, and must not share
        # her bucket.
        world = (self.config.get('world_config') or {}).get('world_name') or 'chat'
        return backend_from_llm_config(
            llm_cfg, session_affinity=f"{world}/{self.character_name}")

    @staticmethod
    def _turn_is_cuttable(autonomous: bool, concern_id: Optional[str],
                          counterpart: Optional[str]) -> bool:
        """Whether a turn stops for a waiting person: a concern fire (it has
        a concern id) or a turn woken by finished dispatches (the only turn
        given a counterpart). See the `cuttable` note in `_process_user_turn`."""
        return bool(autonomous and (concern_id or counterpart is not None))

    def _finish_preempted_turn(self, source: str, text: str,
                               log: List[Tuple[str, str]],
                               iters: List[Dict[str, Any]], *,
                               orientation: str, recall: Any,
                               agent_concerns: Any, user_concerns: Any,
                               image_ref: Optional[str],
                               fire_id: Optional[str],
                               concern_id: Optional[str]) -> None:
        """End an autonomous turn that stopped because a person's message was
        waiting (agreed with Jill, 2026-11-27). Nothing is published and the
        concern is not marked as acted on, so it is due again at the next
        tick, subject to triage like any fire. What the turn already did
        stays done, and two records say so: its trace, written as one of her
        own autonomous turns, and the concern's work-in-progress note, which
        the next fire is always given. Dispatch results the turn was given go
        back to the holding list."""
        self._last_turn_preempted = True
        self._last_turn_preempted_steps = len(iters)
        if concern_id and iters:
            tools = [str((self._parse_react_action(it.get('raw') or '') or {})
                         .get('tool') or '?') for it in iters]
            self._note_cut_fire(concern_id, tools)
        self._return_background_results(self._background_turn_results)
        self._background_turn_results = []
        if iters:
            self._write_react_trace(
                source, text, log, iters, '(stopped: a person was waiting)',
                'preempted', recall=recall, image_ref=image_ref)
            self._write_reasoning_history(
                source, text, iters, '(stopped: a person was waiting)',
                'preempted', orientation=orientation, recall=recall,
                agent_concerns=agent_concerns, user_concerns=user_concerns,
                autonomous=True, image_ref=image_ref, fire_id=fire_id)
        try:
            self._persist_to_disk()
        except Exception as e:
            logger.warning(f"[{self.character_name}] persist after a "
                           f"preempted turn failed: {e}")
        logger.info(f"[{self.character_name}] autonomous turn stopped after "
                    f"{len(iters)} step(s): a person's message was waiting")

    def _finish_interrupted_turn(self, source: str, text: str,
                                 log: List[Tuple[str, str]],
                                 iters: List[Dict[str, Any]], *,
                                 orientation: str, recall: Any,
                                 agent_concerns: Any, user_concerns: Any,
                                 image_ref: Optional[str]) -> None:
        """End a turn the person stopped with Esc (agreed with Jill,
        2026-10-04). Nothing is published and no post-turn reflection runs:
        it would record conclusions about a message the person withdrew.
        What the turn already did stays done, and three records are kept:
        a mark after the person's message in the conversation, the turn's
        trace, and a one-line note for the turns that follow. Dispatch
        results the turn was given go back to the holding list."""
        self._return_background_results(self._background_turn_results)
        self._background_turn_results = []
        self.store.record_outgoing(source, INTERRUPTED_MARK,
                                   act_type='interrupted')
        self._append_conversation_entry(
            'out', source, INTERRUPTED_MARK, meta='act=interrupted')
        done = [str((it.get('tool_meta') or {}).get('tool'))
                for it in iters if (it.get('tool_meta') or {}).get('tool')]
        self._interrupted_note = (
            f"Previous turn from {source} was interrupted by them after "
            f"{len(done)} completed step(s)"
            + (f"; completed: {', '.join(done)}." if done
               else "; nothing was completed."))
        if iters:
            self._write_react_trace(
                source, text, log, iters, '(interrupted)', 'interrupted',
                recall=recall, image_ref=image_ref)
            self._write_reasoning_history(
                source, text, iters, '(interrupted)', 'interrupted',
                orientation=orientation, recall=recall,
                agent_concerns=agent_concerns, user_concerns=user_concerns,
                autonomous=False, image_ref=image_ref, fire_id=None)
        try:
            self._persist_to_disk()
        except Exception as e:
            logger.warning(f"[{self.character_name}] persist after an "
                           f"interrupted turn failed: {e}")
        logger.info(f"[{self.character_name}] turn from {source} interrupted "
                    f"after {len(done)} completed step(s)")

    def _reply_recipient(self, source: str, silent: bool) -> str:
        """Whose dialogue this reply belongs in.

        The counterpart, so the next turn reading that thread can see what
        was already said to them — this side kept keying on `source` after
        the read side moved, which is how 1632 autonomous messages ended up
        in a thread with the agent herself.

        Except when the fire said nothing. A silent fire is not a message,
        and there are far more of them than real ones — 899 on 2026-08-17
        against a 20-turn history window. Filing those under the
        counterpart would evict every word the user actually said, which is
        the very failure the addressing fix exists to prevent. They keep
        their old home under the agent's own name, as a status log.
        """
        return source if silent else self._counterpart_for_turn(source)

    def _companion_for_turn(self, source: str) -> Tuple[str, str]:
        """The companion model to read on this turn, as (entity, text).

        Empty for a counterpart we have never built one for, which is the
        old behaviour for anyone unknown.
        """
        entity = self._counterpart_for_turn(source)
        return entity, self._companion_state.get(entity, '').strip()

    def _companion_sections(self, text: str, wanted: Tuple[str, ...]) -> str:
        """Extract named sections from a companion model, in the order
        `wanted` gives them. Returns '' if none of them are present."""
        if not text:
            return ''
        sections: Dict[str, List[str]] = {}
        current: Optional[str] = None
        for line in text.splitlines():
            stripped = line.strip()
            if stripped.endswith(':'):
                head = stripped[:-1].strip()
                if head in self._COMPANION_HEADINGS:
                    current = head
                    sections[current] = []
                    continue
            if current:
                sections[current].append(line)
        out: List[str] = []
        for name in wanted:
            chunk = '\n'.join(sections.get(name, [])).strip()
            if not chunk:
                continue
            sep = '\n' if '\n' in chunk else ' '
            out.append(f"{name}:{sep}{chunk}")
        return '\n\n'.join(out)

    def _time_since_last_inbound(self, entity: str) -> str:
        """Human-readable gap since `entity` last said something to me.
        '' when they never have, or the record is unreadable."""
        try:
            turns = self.store.get_recent_turns(entity, limit=50, scope='all')
        except Exception as e:
            logger.debug(f"last-inbound lookup failed for {entity}: {e}")
            return ''
        for turn in reversed(turns or []):
            if turn.get('direction') != 'in':
                continue
            raw = turn.get('timestamp')
            try:
                when = datetime.fromisoformat(str(raw))
            except (TypeError, ValueError) as e:
                logger.debug(f"unparseable turn timestamp {raw!r}: {e}")
                return ''
            # conversation_store stamps naive local time (datetime.now());
            # compare in that frame rather than mixing in a UTC now().
            if when.tzinfo is not None:
                when = when.astimezone().replace(tzinfo=None)
            minutes = (datetime.now() - when).total_seconds() / 60.0
            if minutes < 0:
                return ''
            if minutes < 90:
                return f"{minutes:.0f} minutes ago"
            hours = minutes / 60.0
            if hours < 36:
                return f"{hours:.0f} hours ago"
            return f"{hours / 24:.0f} days ago"
        return ''

    def _user_state_line(self) -> str:
        """How the human counterpart is doing, measured now.

        Fire-time triage sees the concern, its work-in-progress, and its
        own prior defer reason — all self-authored, all snapshots. Asked
        "is there anything new?" about a concern whose subject is the
        user, it has nothing to answer with but no, and every defer
        reasons from the defer before it: the user-model reviewer triaged
        395 times and fired 4 times in the seventy days after it was
        seeded. The companion model is rewritten after every real turn,
        so its volatile sections plus the gap since the user last spoke
        are the one input here that actually moves.

        Empty when no companion model exists yet, which leaves the triage
        prompt exactly as it was.
        """
        companion = self._companion_state.get(HUMAN_COUNTERPART, '').strip()
        volatile = self._companion_sections(companion, self._COMPANION_VOLATILE)
        gap = self._time_since_last_inbound(HUMAN_COUNTERPART)
        if not volatile and not gap:
            return ''
        lines = [
            f"How {HUMAN_COUNTERPART} is doing, measured now — the volatile "
            f"half of the companion model, rewritten after every real turn "
            f"with them, plus when they last spoke:"
        ]
        if gap:
            lines.append(f"Last said something to me: {gap}.")
        if volatile:
            lines.append(volatile)
        return "\n".join(lines)

    def _compute_substrate_line(self, repo_root: Optional[Path] = None) -> str:
        """One-line harness provenance for the system prompt: current
        commit, uncommitted-file count, commit subjects since the last
        session's HEAD (tracked via <memory>/substrate_marker.json), and
        the backend model. Covers the working tree — what is actually
        running — not just pushed history. Returns '' when git is
        unavailable; the prompt section is simply absent."""
        import subprocess
        repo = repo_root or Path(__file__).resolve().parents[2]

        def _git(*args: str) -> Optional[str]:
            try:
                r = subprocess.run(
                    ['git', '-C', str(repo), *args],
                    capture_output=True, text=True, timeout=5)
                if r.returncode != 0:
                    return None
                return r.stdout.strip()
            except Exception as e:
                logger.warning(
                    f"[{self.character_name}] substrate git call failed: {e}")
                return None

        head = _git('rev-parse', '--short', 'HEAD')
        if not head:
            return ''
        line = f"running commit {head}"
        porcelain = _git('status', '--porcelain') or ''
        dirty = len([l for l in porcelain.splitlines() if l.strip()])
        if dirty:
            line += f" (+{dirty} file(s) uncommitted)"
        parts = [line]
        marker_path = self._memory_dir() / self._SUBSTRATE_MARKER
        prev_head = None
        try:
            if marker_path.exists():
                prev_head = (json.loads(
                    marker_path.read_text(encoding='utf-8')) or {}).get('head')
        except Exception as e:
            logger.warning(
                f"[{self.character_name}] substrate marker read failed: {e}")
        if prev_head and prev_head != head:
            # prev..HEAD fails when prev was rebased away — _git returns
            # None and the delta clause is simply omitted.
            log = _git('log', '--oneline', f'{prev_head}..HEAD') or ''
            subjects = [l.split(' ', 1)[1] if ' ' in l else l
                        for l in log.splitlines()]
            if subjects:
                shown = "; ".join(subjects[:3])
                more = (f" (+{len(subjects) - 3} more)"
                        if len(subjects) > 3 else '')
                parts.append(f"{len(subjects)} commit(s) since my last "
                             f"session: {shown}{more}")
        elif prev_head == head:
            parts.append("no commits since my last session")
        # The model actually answering, read off the server when the config
        # leaves it blank (backend.resolved_model). Reading the config value
        # alone left this clause out for a local model, and she then named a
        # model she was not running (2026-10-01; Jill agreed this fix).
        try:
            model = str(self.backend.resolved_model() or '').strip()
        except Exception as e:
            logger.warning(
                f"[{self.character_name}] substrate: model not identified: {e}")
            model = ''
        if model:
            parts.append(f"backend model {model}")
        if getattr(self, 'substrate_setup', False):
            parts.extend(self._substrate_setup_parts())
        try:
            marker_path.parent.mkdir(parents=True, exist_ok=True)
            atomic_write_json(marker_path, {
                'head': head,
                'recorded_at': datetime.now(timezone.utc).isoformat()})
        except Exception as e:
            logger.warning(
                f"[{self.character_name}] substrate marker write failed: {e}")
        return "; ".join(parts)

    def _substrate_setup_parts(self) -> List[str]:
        """The sensors this session runs, read from the scenario config, and
        the date of the first turn with the user. Asked
        about her own setup, she was answering from memory: no mail sensor
        the day after one was committed, a date for her own history months
        out (fact-check of 144 replies, 2026-10-20)."""
        parts = []
        sensors = [f"{s.get('name')} every {s.get('schedule') or s.get('interval') or '?'}"
                   for s in (self.config.get('sensors') or []) if s.get('name')]
        if sensors:
            parts.append("sensors this session: " + ", ".join(sensors))
        # The first User turn in conversation.txt, which keeps every turn.
        # The conversation store does not: asked for all of User's turns at
        # start-up it returned today's, and the line read "begins 2026-10-20"
        # (2026-10-21, her first turn with this change).
        try:
            with (self._memory_dir() / 'conversation.txt').open(encoding='utf-8') as fh:
                for line in fh:
                    m = re.match(r'\[(\d{4}-\d\d-\d\d) [\d:]+ UTC\] User (?:->|<-) ', line)
                    if m:
                        parts.append(f"my record with User begins {m.group(1)}")
                        break
        except OSError as e:
            logger.warning(f"[{self.character_name}] substrate: record start unread: {e}")
        return parts

    @property
    def finish_length_events(self) -> int:
        """Completions the token ceiling cut off, from every caller on this
        backend. Surfaced in run_meta/review_meta: a run that hit the ceiling
        repeatedly is degraded, and without this it looks identical in the
        record to one that never did."""
        return getattr(self.backend, 'finish_length_events', 0)

    @property
    def transient_events(self) -> Dict[str, Any]:
        """Transient upstream statuses retried on this backend, by code, and
        the calls that spent the whole retry budget. Surfaced in every
        stage's metadata so a route's reliability accumulates as a record
        rather than as log lines to be re-read."""
        return {"retried": dict(getattr(self.backend, 'transient_events', {})),
                "exhausted": getattr(self.backend, 'transient_exhausted', 0)}

    def _record_empty_response(self, cot_profile: Optional[str],
                               max_tokens: int) -> None:
        """Tally a call that returned no content, with the cause attached.

        An empty response is NOT presumed to be a failure — an empty respond on
        a peer turn is the deliberate don't-acknowledge idiom. This only counts
        the generic `_llm_generate` path, where the caller wanted text and got
        none, and it changes no control flow: it makes visible something that
        was happening silently (a discourse crud call returned 5,018 chars of
        reasoning and no content on 2026-08-18, and the only trace was a
        "returning prior state unchanged" warning).

        Two causes, deliberately kept apart, because they need different fixes:
          budget  - finish=length. The token budget was spent, on reasoning or
                    otherwise. Raise the floor for this profile.
          stopped - finish=stop. The model ended cleanly having emitted
                    nothing. More tokens will not help.
        """
        fr = getattr(self.backend, 'last_finish_reason', None)
        rc = getattr(self.backend, 'last_reasoning_chars', None)
        cause = 'budget' if fr == 'length' else 'stopped'
        key = f"{cot_profile or '(none)'}/{cause}"
        if not hasattr(self, '_empty_response_counts'):
            self._empty_response_counts = {}
        self._empty_response_counts[key] = self._empty_response_counts.get(key, 0) + 1
        logger.warning(
            f"[{self.character_name}] EMPTY RESPONSE profile={cot_profile or '(none)'} "
            f"cause={cause} finish={fr} reasoning_chars={rc} max_tokens={max_tokens} "
            f"(count {self._empty_response_counts[key]}) — caller wanted text, got none")

    def _llm_generate(self, messages, bindings=None, max_tokens=400,
                      temperature=None, stops=None, is_json=False,
                      cot_profile: Optional[str] = None,
                      enable_thinking: Optional[bool] = None,
                      reasoning_effort: Optional[str] = None) -> SimpleNamespace:
        """Callable conforming to the convention used by character_evaluator
        and discourse: list-of-strings positional roles. Returns
        SimpleNamespace(success, text, error).
        """
        try:
            chat_msgs: List[Dict[str, str]] = []
            if messages and all(isinstance(m, str) for m in messages):
                if len(messages) == 1:
                    chat_msgs = [{'role': 'user', 'content': messages[0]}]
                else:
                    chat_msgs.append({'role': 'system', 'content': messages[0]})
                    next_role = 'user'
                    for m in messages[1:]:
                        chat_msgs.append({'role': next_role, 'content': m})
                        next_role = 'assistant' if next_role == 'user' else 'user'
            else:
                for m in messages or []:
                    if isinstance(m, dict) and 'role' in m and 'content' in m:
                        chat_msgs.append({'role': m['role'], 'content': m['content']})
                    elif hasattr(m, 'role') and hasattr(m, 'content'):
                        chat_msgs.append({'role': m.role, 'content': m.content})
                    else:
                        chat_msgs.append({'role': 'user', 'content': str(m)})

            text = self.backend.chat(
                chat_msgs,
                max_tokens=max_tokens,
                temperature=temperature,
                stops=stops,
                is_json=is_json,
                cot_profile=cot_profile,
                enable_thinking=enable_thinking,
                reasoning_effort=reasoning_effort,
            )
            if not text:
                self._record_empty_response(cot_profile, max_tokens)
                return SimpleNamespace(success=False, text='', error='empty response')
            if is_json and isinstance(text, str):
                parsed = repair_json_string(text)
                if parsed is not None:
                    return SimpleNamespace(success=True, text=parsed, error=None)
                return SimpleNamespace(success=True, text=text.strip(), error=None)
            return SimpleNamespace(success=True, text=text, error=None)
        except Exception as e:
            logger.warning(f'[{self.character_name}] _llm_generate failed: {e}')
            return SimpleNamespace(success=False, text='', error=str(e))

    # Per-profile max_tokens floor. Caller-supplied max_tokens may be tuned
    # for non-reasoning models (e.g. character_evaluator hardcodes 256 for a
    # ~150-token JSON envelope); reasoning models burn far more on the
    # analysis channel before producing the final-channel answer.
    #
    # Local floor (LOCAL): max_tokens budgets BOTH reasoning and visible
    # output on locally-served reasoning engines (vLLM, llama-server,
    # SGLang), so the cap has to absorb thinking-channel burn:
    #   - Qwen3.6: ~1000-3000 free-thinking tokens
    #   - gpt-oss-120B at reasoning_effort=medium on long reflection
    #     prompts (companion/discourse): commonly 5000-10000 analysis
    #     tokens before the final-channel structured output begins
    # Combined with the 800-1500 tokens of structured output the
    # reflection templates ask for, the worst-case budget is ~12-15K.
    # Floor set above that to avoid finish_reason=length truncating
    # mid-analysis — when that happens, vLLM's reasoning parser leaves
    # `content` empty (analysis went to reasoning_content but no final
    # channel emitted), the backend returns '', and the reflection pass
    # drops the update with "Discourse/Companion update failed".
    #
    # Cloud floor (CLOUD): xAI / OpenAI / Anthropic meter reasoning
    # tokens *separately* from visible output — `max_tokens` (or
    # `max_completion_tokens`) caps visible output only. The reflection
    # templates target ~2-3K plain-text output, so a tight cloud cap
    # bounds blast radius if the model ignores the prompt's "no
    # postscript" rule and runs on (we already drop wire-level `stop`
    # on cloud paths).
    _PROFILE_TOKEN_FLOOR_LOCAL = {
        'triage': 16384,
        'none': 16384,   # covers discourse extract + revise_belief callables
    }
    _PROFILE_TOKEN_FLOOR_CLOUD = {
        'triage': 2048,  # triage emits a small JSON envelope
        'none': 4096,    # discourse / companion target ~2-3K visible output
    }

    def _make_llm_callable(self, cot_profile: Optional[str],
                           enable_thinking: Optional[bool] = None,
                           reasoning_effort: Optional[str] = None):
        """Return an llm_generate-shaped callable bound to a CoT profile.

        Used to hand profile-tagged callables to consumers (character_evaluator,
        DiscourseTracker) that don't know about profiles or thinking themselves.
        `enable_thinking=False` suppresses <think> auto-prefix at the chat
        template level (Qwen3.6 and similar). `reasoning_effort` overrides
        the scenario's baseline reasoning_effort for every call routed
        through this callable — used to set reflection passes (companion/
        discourse) to `low` while leaving the ReAct main loop at the
        scenario's baseline (typically `medium`).
        """
        floor_table = (self._PROFILE_TOKEN_FLOOR_CLOUD
                       if self.backend.is_cloud
                       else self._PROFILE_TOKEN_FLOOR_LOCAL)
        floor = floor_table.get(cot_profile or '', 0)

        def _gen(messages, bindings=None, max_tokens=400, temperature=None,
                 stops=None, is_json=False):
            return self._llm_generate(messages, bindings=bindings,
                                      max_tokens=max(max_tokens, floor),
                                      temperature=temperature,
                                      stops=stops, is_json=is_json,
                                      cot_profile=cot_profile,
                                      enable_thinking=enable_thinking,
                                      reasoning_effort=reasoning_effort)
        return _gen

    # ------------------------------------------------------------------
    # Persistence — discourse_state and companion_state via named Notes,
    # save/load via the resource manager's standard mechanism.
    # ------------------------------------------------------------------

    @staticmethod
    def _state_note_name(kind: str, entity: str) -> str:
        # Single namespace for chat-loop-owned state notes.
        return f"chat:{kind}:{entity}"

    def _save_state_note(self, kind: str, entity: str, text: str) -> None:
        """Create-or-replace a named Note holding chat state, and mark it
        persistent so save_to_file() includes it."""
        try:
            success, note_id, err, _ = self.resource_manager.create_note(
                self.character_name, str(text), "text", "chat-loop", "",
                self._state_note_name(kind, entity),
                {"kind": "chat_state", "entity": entity},
            )
            if success and note_id:
                self.resource_manager.mark_persistent(note_id, self.character_name)
            elif err:
                logger.warning(f"[{self.character_name}] state note create failed: {err}")
        except Exception as e:
            logger.warning(f"[{self.character_name}] _save_state_note failed: {e}")

    def _delete_state_note(self, kind: str, entity: str) -> None:
        """Remove a chat-state Note by name, if present. Idempotent."""
        try:
            name = self._state_note_name(kind, entity)
            note_id = self.resource_manager.named_notes.get(name)
            if not note_id:
                return
            self.resource_manager.remove_resource(note_id, self.character_name)
        except Exception as e:
            logger.warning(f"[{self.character_name}] _delete_state_note failed: {e}")

    # ------------------------------------------------------------------
    # External-repo binding for the inspect_external tool.
    # Single sticky binding per character; persisted as a chat-state Note
    # (kind=external_repo, entity=default) so it survives restarts.
    # ------------------------------------------------------------------

    _EXTERNAL_REPO_ENTITY = "default"

    def _set_external_repo(self, path: str, *, persist: bool) -> Tuple[bool, str]:
        """Bind an external repo for the inspect_external tool. Validates
        that the path exists and is a directory. Returns (success, msg).
        When persist=True, writes the Note so the binding survives
        restart (used for both YAML defaults and slash-command sets)."""
        candidate = Path(str(path or '').strip()).expanduser()
        if not candidate.is_dir():
            return (False, f"path is not a directory: {candidate}")
        try:
            resolved = candidate.resolve()
        except Exception as e:
            return (False, f"resolve failed: {e}")
        self._external_repo = resolved
        if persist:
            self._save_state_note("external_repo",
                                  self._EXTERNAL_REPO_ENTITY, str(resolved))
            self._persist_to_disk()
        logger.info(f"[{self.character_name}] external_repo bound: {resolved}")
        return (True, str(resolved))

    def _clear_external_repo(self) -> bool:
        """Clear the external-repo binding. Returns True if a binding was
        cleared, False if nothing was bound. Idempotent."""
        had = self._external_repo is not None
        self._external_repo = None
        self._delete_state_note("external_repo", self._EXTERNAL_REPO_ENTITY)
        self._persist_to_disk()
        if had:
            logger.info(f"[{self.character_name}] external_repo cleared")
        return had

    def _get_external_repo(self) -> Optional[Path]:
        """Return the current binding, validating that the path still
        exists. Auto-clears the binding if it's gone stale (the directory
        was deleted or moved between sessions/calls)."""
        if self._external_repo is None:
            return None
        if not self._external_repo.is_dir():
            logger.warning(
                f"[{self.character_name}] external_repo {self._external_repo} "
                f"no longer exists; auto-clearing binding")
            self._clear_external_repo()
            return None
        return self._external_repo

    def _restore_chat_state_from_notes(self) -> None:
        """Re-populate _discourse_state and _companion_state from named notes
        that were persisted in a previous session. Stale chat:tom_state:* notes
        from older sessions are ignored — ToM is no longer run in chat mode."""
        try:
            for name, note_id in self.resource_manager.named_notes.items():
                if not name.startswith("chat:"):
                    continue
                parts = name.split(":", 2)
                if len(parts) != 3:
                    continue
                _, kind, entity = parts
                note = self.resource_manager.get_resource(note_id)
                if not note:
                    continue
                content = note.get("properties", {}).get("content", "")
                if not isinstance(content, str) or not content:
                    continue
                if kind == "discourse_state":
                    # Cap on the way in too: a state that grew past the
                    # ceiling under an older build would otherwise be
                    # carried at full size until its next rewrite.
                    self._discourse_state[entity] = cap_discourse_state(content)
                elif kind == "companion_state":
                    self._companion_state[entity] = content
                elif kind == "external_repo":
                    # Validate at restore time: if the bound path no
                    # longer exists, drop the Note and leave _external_repo
                    # unset rather than carry a broken binding into the
                    # session.
                    candidate = Path(content.strip())
                    if candidate.is_dir():
                        self._external_repo = candidate.resolve()
                    else:
                        logger.warning(
                            f"[{self.character_name}] bound external_repo "
                            f"{candidate} no longer exists; clearing")
                        self._delete_state_note("external_repo", entity)
            if self._discourse_state or self._companion_state:
                logger.info(
                    f"[{self.character_name}] restored chat state: "
                    f"{len(self._discourse_state)} discourse, "
                    f"{len(self._companion_state)} companion entries"
                )
            if self._external_repo is not None:
                logger.info(
                    f"[{self.character_name}] restored external_repo "
                    f"binding: {self._external_repo}")
        except Exception as e:
            logger.warning(f"[{self.character_name}] _restore_chat_state_from_notes failed: {e}")

    def _persist_to_disk(self) -> None:
        """Flush the resource manager (notes/collections/relations + indexes)
        to disk. Safe to call frequently; the resource manager only writes the
        files that have changed contents."""
        try:
            self.resource_manager.save_to_file()
        except Exception as e:
            logger.warning(f"[{self.character_name}] save_to_file failed: {e}")



    # Recency-bias parameters for _recall. The penalty is multiplicative
    # and saturates: a brand-new memory gets factor 1.0; an ancient memory
    # asymptotes to factor (1 - _RECALL_RECENCY_MAX_PENALTY). With the
    # current values (max=0.20, tau=14d), a 100%-relevant 30-day-old
    # memory loses ~17% to age — enough that two memories tied within
    # ~0.05 similarity flip toward the newer, but not enough to demote a
    # strong topical match in favor of an irrelevant fresh one.
    _RECALL_RECENCY_MAX_PENALTY = 0.20
    _RECALL_RECENCY_TAU_DAYS = 14.0






    def _reasoning_trace_path(self) -> 'Path':
        """Path to <memory>/reasoning_trace.jsonl — one JSON record per
        ReAct turn, append-only. Line N of the file is record N
        (= turn_seq N, 1-indexed). The active-recall subagent reads
        this file directly with line-range semantics where each line is
        one parseable JSON object."""
        return self._memory_dir() / 'reasoning_trace.jsonl'





    def _take_reasoning(self, record: Dict[str, Any]) -> None:
        """Append one call's reasoning to <memory>/model_reasoning.jsonl, or
        drop it if chat.save_reasoning is not set. Read by src/turn_viewer.py."""
        if not self._saves_reasoning:
            return
        line = json.dumps({'ts': datetime.now(timezone.utc).isoformat(), 'after_turn': self._turn_seq, **record},
                          ensure_ascii=False)
        try:
            with open(self._memory_dir() / 'model_reasoning.jsonl', 'a', encoding='utf-8') as f:
                f.write(line + '\n')
        except OSError as e:
            logger.error(f'[{self.character_name}] reasoning not saved: {e!r}')

    def _load_reasoning_records(self) -> List[Dict[str, Any]]:
        """Read all per-turn records from reasoning_trace.jsonl.
        Returns [] if missing or unreadable. Lines are 1:1 with
        records (one JSON object per line, in turn order)."""
        path = self._reasoning_trace_path()
        if not path.is_file():
            return []
        out: List[Dict[str, Any]] = []
        try:
            with open(path, 'r', encoding='utf-8') as f:
                for line in f:
                    s = line.strip()
                    if not s:
                        continue
                    try:
                        out.append(json.loads(s))
                    except json.JSONDecodeError:
                        continue
        except Exception as e:
            logger.warning(
                f"[{self.character_name}] reasoning trace read failed: {e}")
        return out

    def _turn(self, turn_seq: Optional[int]) -> Optional[Dict[str, Any]]:
        """One turn's record by its number, or None. Only lines that begin
        with the number are parsed: the file can be hundreds of megabytes.
        The last match counts, because numbers restarted in old sessions."""
        path = self._reasoning_trace_path()
        if not turn_seq or not path.is_file():
            return None
        start, found = f'{{"turn_seq": {int(turn_seq)},', None
        try:
            with open(path, encoding='utf-8') as f:
                for line in f:
                    if line.startswith(start):
                        found = line
            return json.loads(found) if found else None
        except (OSError, ValueError) as e:
            logger.warning(f"[{self.character_name}] turn {turn_seq} could not be read: {e}")
            return None























































    # ------------------------------------------------------------------
    # Discourse / ToM
    # ------------------------------------------------------------------

    def _get_tracker(self, other_name: str):
        from discourse import DiscourseTracker
        tracker = self._discourse_trackers.get(other_name)
        if tracker is None:
            # triage+CRUD path (docs/design_note_agreements_rag.md):
            # bounded per-segment working set, byte-identical carryover
            # for untouched items, and date-stamp aging at assembly. The
            # legacy combined call had no enforceable pruning and grew
            # the state monotonically.
            tracker = DiscourseTracker(self._llm_generate, self.character_name,
                                       other_name, use_triage_crud=True)
            self._discourse_trackers[other_name] = tracker
        return tracker

    def _previous_exchange(self, entity: str, message: str) -> str:
        """What `entity` and this character said just before `message`, the
        message now being handled, for the pass that chooses which memories
        to show. The message is normally the last turn in the store and is
        left out. Cut to the lengths that pass was measured with."""
        try:
            turns = self.store.get_recent_turns(entity, limit=3, scope='all')
            if (turns and turns[-1].get('direction') == 'in'
                    and str(turns[-1].get('text', '')) == message):
                turns = turns[:-1]
            turns = turns[-2:]
        except Exception as e:
            logger.warning(f"[{self.character_name}] previous-exchange lookup "
                           f"failed for {entity}: {e}")
            return ''
        lines = []
        for t in turns:
            said = str(t.get('text', ''))
            if t.get('direction') == 'in':
                lines.append(f"{entity}: {said[:600]}")
            else:
                lines.append(f"{self.character_name}: {said[:800]}")
        return "\n".join(lines)

    def _build_dialog(self, entity: str, limit: int) -> List[Dict[str, str]]:
        """Build a list of {source, text} from the store, oldest-first."""
        turns = self.store.get_recent_turns(entity, limit=limit, scope='all')
        return [{'source': t.get('source') or t.get('entity') or '?',
                 'text': str(t.get('text', ''))} for t in turns]

    def _update_discourse_async(self, entity: str) -> None:
        """Run discourse + companion updates after a turn. Synchronous for now."""
        if not self.discourse_enabled:
            return
        self._affect.set_memory_op('companion_update')
        try:
            dialog = self._build_dialog(entity, limit=self.history_limit)
            if not dialog:
                return
            tracker = self._get_tracker(entity)
            prev_disc = self._discourse_state.get(entity, '')
            # Discourse and companion calls run with generous token budgets and
            # no grammar gate. Grammar adds no value here, and the byte-cap +
            # permissive-answer pattern leaks thinking into the output, which
            # then contaminates state notes and re-injects into chat_reply's
            # system prompt on subsequent turns.
            #
            # THINKING OFF, POSITIVELY. These passes are synthesis from a
            # long prompt, not novel reasoning. reasoning_effort='none' makes
            # the backend omit the effort field and, on a local server, send
            # chat_template_kwargs enable_thinking=false. The --reasoning
            # launcher flag never reaches these calls: it is passed only at
            # the ReAct action and orientation/triage sites.
            #
            # Why positive rather than omitted: omission means the server's
            # default. On 2026-09-07 Jill's Qwen3.8 Flash Next container was
            # launched without a default of enable_thinking=false, so every
            # call that sent nothing thought; the companion update spent
            # 228 s and its whole 16,384-token budget in a repetition loop
            # and returned nothing. The server default is the primary fix;
            # this line is insurance against the next container drift.
            # (Earlier history: a 'low' literal here switched thinking ON
            # for Gemma-4, 2026-08-15, and was removed.)
            tracker.llm_generate = self._make_llm_callable('none', reasoning_effort='none')
            new_disc = tracker.analyze_segment(
                dialog, start=0, end=len(dialog) - 1,
                previous_discourse_state=prev_disc, tom='',
                narrator_persona=self.persona,
                narrator_self_model=self.self_model,
            )
            if new_disc:
                # Capped here rather than downstream so the stored note, the
                # snapshot and the copy handed to the next segment as
                # `previous_discourse_state` are the same text — otherwise
                # the tracker is asked to extend a version nobody else has.
                capped = cap_discourse_state(str(new_disc))
                self._discourse_state[entity] = capped
                self._save_state_note('discourse_state', entity, capped)
                self._write_state_snapshot('discourse_state', entity, capped)

            # Companion model — fair-witness texture for the chat reply.
            # Runs per-turn here (rather than only at dialog close as in
            # executive_node) because chat-mode sessions rarely emit `close`,
            # and the template is built to self-prune slow-moving fields.
            prev_comp = self._companion_state.get(entity, '')
            # Thinking off — see the note on the discourse call above.
            tracker.llm_generate = self._make_llm_callable('none', reasoning_effort='none')
            new_comp = tracker.update_companion_from_discourse_segment(
                dialog, character_name=entity, start=0, end=len(dialog) - 1,
                discourse_state=self._discourse_state.get(entity, ''),
                previous_companion_state=prev_comp,
                narrator_persona=self.persona,
                narrator_self_model=self.self_model,
            )
            if new_comp and len(str(new_comp).strip()) > 20:
                # A model cut off at the token ceiling is not stored. The
                # previous one stands until an update completes. Without
                # this, a runaway was stored, fed back in as the previous
                # model, and reproduced: the User model held 341 OBSERVED
                # DEFAULTS entries (38 distinct, each repeated up to 18
                # times) at 87k characters, and every update from
                # 2026-11-02 to 11-05 ran to the 16,384-token ceiling.
                # last_finish_reason is per thread, so the turn loop's calls
                # on the same backend cannot be mistaken for this one.
                if self.backend.last_finish_reason in ('length', 'max_tokens'):
                    logger.warning(
                        f"[{self.character_name}] companion update for "
                        f"{entity} hit the token ceiling; previous model kept")
                else:
                    self._companion_state[entity] = str(new_comp)
                    self._save_state_note('companion_state', entity, str(new_comp))
                    self._write_state_snapshot('companion_state', entity, str(new_comp))
        except Exception as e:
            logger.warning(f'[{self.character_name}] discourse update failed: {e}')
        finally:
            self._affect.set_memory_op('none')


    # ------------------------------------------------------------------
    # System prompt + turn assembly
    # ------------------------------------------------------------------

    # Order in which categories appear in the rendered memories block.
    # Operationally most-relevant first: preferences shape every reply,
    # commitments may need follow-up, facts are background context.
    _CATEGORY_RENDER_ORDER = ('preference', 'commitment', 'fact')
    _CATEGORY_HEADERS = {
        'preference': 'Preferences',
        'commitment': 'Commitments',
        'fact': 'Facts',
    }









    # --- ReAct status line (CLI feedback during the loop) -----------------
    # Subsequent _emit_status calls overwrite the previous one via \r, so the
    # user sees a single line that mutates as the loop progresses
    # ("thinking…" → "using search…" → "thinking…" → "using process_text…").
    # _clear_status wipes the line before the response is published, so the
    # CLI's response print starts on a clean line.

    _STATUS_DIM = '\033[2m'
    _STATUS_RESET = '\033[0m'
    _STATUS_PAD = 80  # enough to overwrite any reasonable previous status






    _DATA_URI_RE = re.compile(r'^data:(image/[a-zA-Z0-9.+-]+);base64,(.+)$', re.DOTALL)





    # Matches any <img ... src="http://127.0.0.1:<port>/proxy?url=..."> regardless
    # of attribute order or surrounding tag content. Compiled once; used by the
    # preflight to validate proxy URLs before they reach the browser, where a
    # bad URL would render as a silent broken-image icon.
    _PROXY_IMG_RE = re.compile(
        r'''<img\b[^>]*?\bsrc\s*=\s*["'](http://127\.0\.0\.1:'''
        + os.environ.get('CANVAS_HTTP_PORT', '8789')
        + r'''/proxy\?[^"']+)["']''',
        re.IGNORECASE,
    )










    def _append_conversation_entry(self, direction: str, entity: str,
                                   text: str, meta: str = '') -> None:
        """Append one conversation entry (incoming or outgoing) to
        <memory>/conversation.txt as plain timestamped prose. One section
        per message. The active-recall subagent reads this for queries
        about what was said this session and prior."""
        try:
            mem_dir = self._memory_dir()
            mem_dir.mkdir(parents=True, exist_ok=True)
            path = mem_dir / 'conversation.txt'
            ts = datetime.now(timezone.utc).strftime('%Y-%m-%d %H:%M:%S UTC')
            arrow = '->' if direction == 'in' else '<-'
            header = f'[{ts}] {entity} {arrow} {self.character_name}'
            if meta:
                header += f' ({meta})'
            block = '\n'.join([
                '',
                '=' * 80,
                header,
                '=' * 80,
                (text or '').rstrip(),
                '',
            ])
            with open(path, 'a', encoding='utf-8') as f:
                f.write(block + '\n')
        except Exception as e:
            logger.warning(
                f"[{self.character_name}] conversation log append "
                f"({direction}/{entity}) failed: {e}"
            )

    def _write_state_snapshot(self, kind: str, entity: str, content: str) -> None:
        """Write a current-value state snapshot to memory as raw .txt,
        overwriting any prior version. Used for companion_state and
        discourse_state — LLM-emitted prose with section headers, kept
        as plain text so the subagent can grep them naturally. mtime
        provides the 'last updated' timestamp."""
        try:
            mem_dir = self._memory_dir()
            mem_dir.mkdir(parents=True, exist_ok=True)
            path = mem_dir / f'{kind}_{entity}.txt'
            atomic_write_text(path, content)
        except Exception as e:
            logger.warning(
                f"[{self.character_name}] state snapshot write "
                f"({kind}/{entity}) failed: {e}"
            )

    def _assign_turn_seq(self) -> int:
        """Assign this turn's seq, seeding from the trace on first use.

        Idempotent within a turn: `_pending_turn_seq` holds the number
        once assigned, so calling this before publish (to show the user
        which turn they are reading) and again from
        `_write_reasoning_history` yields the same value.

        Seeding keeps turn_seq globally monotonic across restarts (line N
        = turn N). Without it turn_seq restarts at 1 each session and the
        sidecar joins (memories.jsonl / claims.jsonl source_turn_seq)
        become ambiguous.
        """
        self._pending_turn_seq = self._turn_seq = self._this_turn_seq()
        return self._turn_seq

    def _this_turn_seq(self) -> int:
        """The number the present turn has, or will have when it is recorded.
        It assigns nothing: until a turn is recorded, `_turn_seq` is the
        number of the turn before it, and other records rely on that."""
        if self._pending_turn_seq is not None:
            return self._pending_turn_seq
        if self._turn_seq == 0:
            path = self._reasoning_trace_path()
            if path.is_file():
                try:
                    with open(path, encoding='utf-8') as f:
                        line = ''
                        for self._turn_seq, line in enumerate(f, 1):
                            pass
                    # A turn that broke off has a number and no line.
                    if line:
                        self._turn_seq = max(self._turn_seq, int(json.loads(line)['turn_seq']))
                except Exception as e:
                    logger.warning(
                        f"[{self.character_name}] turn_seq seed failed: {e}")
        return self._turn_seq + 1

    def _write_react_trace(self, source: str, user_text: str,
                           log: List[Tuple[str, str]],
                           iters: List[Dict[str, Any]],
                           final_response: str,
                           exit_reason: str,
                           recall: Optional[List[Tuple[str, str, str, Optional[str], Optional[str]]]] = None,
                           image_ref: Optional[str] = None) -> None:
        """Append one ReAct session to <memory>/chat_trace.txt as the
        literal byte-stream that was sent to the LLM, with no editorial
        annotation. Each iteration is one (USER, ASSISTANT) pair; the
        SYSTEM message is shown once (it's byte-stable across iterations).
        A single dim header line per turn carries minimal metadata
        (timestamp / source / iters / exit) so multiple turns in the same
        file are separable, and that's it."""
        try:
            mem_dir = self._memory_dir()
            mem_dir.mkdir(parents=True, exist_ok=True)
            trace_path = mem_dir / 'chat_trace.txt'
            ts = datetime.now(timezone.utc).strftime('%Y-%m-%d %H:%M:%S UTC')
            n_iters = len(iters)
            header = f'[{ts}] source={source} iters={n_iters} exit={exit_reason}'
            if image_ref:
                header += f' image={image_ref}'
            lines: List[str] = [
                '',
                '=' * 80,
                header,
                '=' * 80,
                '',
            ]
            if iters:
                first = iters[0]
                lines.append('SYSTEM:')
                lines.append(first.get('system', ''))
                lines.append('')
                prev_user = ''
                for idx, it in enumerate(iters):
                    usr = it.get('user', '')
                    if idx == 0:
                        lines.append('USER:')
                        lines.append(usr)
                    else:
                        # Every iteration re-sends the whole working log
                        # (react.py rebuilds usr_msg from a growing
                        # appendage), so writing each one in full made this
                        # file quadratic in observation size — the reason it
                        # reached hundreds of MB. Record only what changed;
                        # the first USER plus these deltas reconstruct the
                        # exact byte stream.
                        shared = _common_prefix_len(prev_user, usr)
                        lines.append(
                            f'USER: [+{len(usr) - shared} chars; first '
                            f'{shared} unchanged from previous iteration]')
                        lines.append(usr[shared:])
                    prev_user = usr
                    lines.append('')
                    lines.append('ASSISTANT:')
                    lines.append(it.get('raw', ''))
                    lines.append('')
            with open(trace_path, 'a', encoding='utf-8') as f:
                f.write('\n'.join(lines) + '\n')
        except Exception as e:
            logger.warning(f"[{self.character_name}] react trace write failed: {e}")

    # ------------------------------------------------------------------
    # Reasoning history (awareness feed)
    # ------------------------------------------------------------------

    def _write_reasoning_history(self, source: str, user_text: str,
                                  iters: List[Dict[str, Any]],
                                  final_response: str,
                                  exit_reason: str,
                                  orientation: str = '',
                                  recall: Optional[List[Tuple[str, str, str, Optional[str], Optional[str]]]] = None,
                                  agent_concerns: Optional[List[Any]] = None,
                                  user_concerns: Optional[List[Any]] = None,
                                  autonomous: bool = False,
                                  image_ref: Optional[str] = None,
                                  fire_id: Optional[str] = None) -> None:
        """Append one structured ReAct turn record to
        <memory>/reasoning_trace.jsonl. Per-turn-unique content (orientation,
        active concerns at this turn, recall hits at this turn, user input,
        working log, raw response, companion/discourse state at this turn)
        is stored inline. The list of trace turn_seqs that were visible in
        this turn's ## Recent reasoning block is captured in
        prefix_trace_refs (set as side effect by
        _get_reasoning_history_block at prompt build time) — this gives a
        faithful record of awareness window per turn without duplicating
        prior trace content."""
        try:
            self._assign_turn_seq()

            # Build working_log as literal text from iters: per-iter raw
            # action emission + bound $stepN observation, untruncated.
            log_lines: List[str] = []
            # Structured tool provenance keyed by the $stepN binding whose
            # observation it accompanies (set by the ReAct loop right after
            # dispatch, so the binding is always in this iter's appended).
            tool_meta: Dict[str, Any] = {}
            # Untruncated observations for claim attribution, populated
            # only for the steps the cap below actually elides.
            observations_full: Dict[str, str] = {}
            for i, it in enumerate(iters):
                raw = (it.get('raw') or '').strip()
                log_lines.append(f"--- iter {i+1} ---")
                log_lines.append(f"ACTION: {raw}")
                for label, content in (it.get('appended') or []):
                    if isinstance(label, str) and label.startswith('$step'):
                        # Cap the stored observation. This record is
                        # re-injected in full into the next few turns'
                        # prompts (_get_reasoning_history_block), so an
                        # uncapped observation is paid for repeatedly long
                        # after the turn that produced it. Claim
                        # attribution renders the log at 800 chars/line,
                        # so quotes still verify against what is kept here.
                        content = str(content or '')
                        if len(content) > _REASONING_HISTORY_OBS_CAP:
                            # Keep what the model actually read, for
                            # attribution only — see _ATTRIBUTION_OBS_CAP.
                            observations_full[label] = \
                                content[:_ATTRIBUTION_OBS_CAP]
                            content = (
                                content[:_REASONING_HISTORY_OBS_CAP].rstrip()
                                + f" …[observation capped at "
                                  f"{_REASONING_HISTORY_OBS_CAP} chars; "
                                  f"ask recall for this turn's "
                                  f"OBSERVATIONS_FULL]")
                        log_lines.append(f"{label}: {content}")
                        if it.get('tool_meta'):
                            tool_meta[label] = it['tool_meta']
            working_log = "\n".join(log_lines)

            # Snapshot per-turn state — flatten concerns and recall to
            # readable strings; companion/discourse stored inline (small,
            # slowly-varying). Per-turn snapshot of these is what makes
            # the trace faithful for "what was I operating under at T11"
            # probes.
            # Concerns snapshot: flatten each list to "[kind activation/strength] text"
            # so the trace stays human-grep-able without losing the asymmetry.
            concerns_at_turn: List[str] = []
            for item in (agent_concerns or []):
                if isinstance(item, tuple) and len(item) >= 3:
                    _nid, text, weight = item[0], item[1], item[2]
                    concerns_at_turn.append(f"[agent {weight:.2f}] {text}")
                else:
                    concerns_at_turn.append(f"[agent] {item}")
            for item in (user_concerns or []):
                if isinstance(item, tuple) and len(item) >= 3:
                    _nid, text, weight = item[0], item[1], item[2]
                    concerns_at_turn.append(f"[user {weight:.2f}] {text}")
                else:
                    concerns_at_turn.append(f"[user] {item}")
            recall_at_turn: List[str] = []
            for item in (recall or []):
                if isinstance(item, tuple) and len(item) >= 5:
                    text, cat, pol, note_id, created_at = item[:5]
                    day = str(created_at or '')[:10]
                    tag_parts = [p for p in (note_id, cat, day) if p]
                    if pol == 'negative':
                        tag_parts.append('avoid')
                    line = f"[{' '.join(tag_parts)}] {text}"
                    # What the prompt showed with a flagged memory: the
                    # memory that may correct it, so the trace records it
                    # and a citation of it is a valid reference.
                    flag = (item[5] or {}).get('flag') if len(item) > 5 and isinstance(item[5], dict) else None
                    if flag:
                        line += f" [flagged; may be corrected by {flag['by']}: {flag['text']}]"
                    recall_at_turn.append(line)
                elif isinstance(item, tuple) and len(item) >= 2:
                    recall_at_turn.append(f"[{item[1]}] {item[0]}")
                else:
                    recall_at_turn.append(str(item))

            record = {
                'turn_seq': self._turn_seq,
                'ts': datetime.now(timezone.utc).isoformat(),
                'source': source,
                'autonomous': bool(autonomous),
                'exit_reason': exit_reason,
                'iters': len(iters or []),
                'user_input': user_text,
                'orientation': orientation or '',
                'active_concerns': concerns_at_turn,
                'recall_hits': recall_at_turn,
                'companion_state': str(self._companion_state.get(source, '') or ''),
                'discourse_state': str(self._discourse_state.get(source, '') or ''),
                'prefix_trace_refs': list(self._last_inject_trace_seqs),
                'working_log': working_log,
                'raw_response': final_response or '',
            }
            # Harness provenance the turn was told about itself: which
            # commit it is running and what body it has, both injected into
            # the system prompt at session start. Recorded because claim
            # attribution reads this record — without them a claim taken
            # from the Substrate block has no visible support and grades
            # model_prior, which is how "you look like a crow" came back
            # `suspect` at turn 2447 while the commit subject naming the
            # avatars was sitting in the prompt. Same reason
            # `active_concerns` is here (turn 2316). Two short lines.
            for key in ('_substrate_line', '_embodiment_line'):
                val = str(getattr(self, key, '') or '').strip()
                if val:
                    record[key.strip('_')] = val
            if tool_meta:
                record['tool_meta'] = tool_meta
            if observations_full:
                record['observations_full'] = observations_full
            if image_ref:
                record['image_ref'] = image_ref
            # Fire-outcome join key: lets a trajectory builder assemble
            # (trace beats, outcome) for one autonomous episode
            # (docs/fire-outcome-capture.md §3.1). Absent on user turns.
            if fire_id:
                record['fire_id'] = fire_id

            path = self._reasoning_trace_path()
            path.parent.mkdir(parents=True, exist_ok=True)
            with open(path, 'a', encoding='utf-8') as f:
                f.write(json.dumps(record, ensure_ascii=False) + '\n')
        except Exception as e:
            logger.warning(
                f"[{self.character_name}] _write_reasoning_history failed: {e}")






    # ------------------------------------------------------------------
    # Per-turn handling
    # ------------------------------------------------------------------

    def _post_turn_work_tracked(self, source: str, close: bool,
                                turn_seq: Optional[int] = None,
                                from_sensor: bool = False,
                                silent: bool = False) -> None:
        """Wrapper around _post_turn_work that toggles _post_turn_busy
        for /status visibility. Always clears the flag on exit, success
        or failure. _post_turn_busy is set EITHER here at entry OR by
        the caller right before submit() — both flag-on points are
        idempotent. Clear is centralized here in finally so the flag
        can't get stuck if _post_turn_work raises."""
        self._post_turn_busy = True
        try:
            self._post_turn_work(source, close, turn_seq, from_sensor,
                                 silent)
        finally:
            self._post_turn_busy = False

    def _post_turn_work(self, source: str, close: bool,
                        turn_seq: Optional[int] = None,
                        from_sensor: bool = False,
                        silent: bool = False) -> None:
        """Background side-effect job for one turn: claim attribution,
        discourse update, reflection (memory writes), thread centroids,
        optional dialog close, autosave.

        Runs on the post-turn executor (single worker) so jobs are
        sequential per character. Each stage is isolated: one failing
        stage no longer skips the rest. The outer handler stays as a
        backstop — any exception is logged but does not propagate out of
        the executor (the main thread is no longer here to receive it).

        Claim attribution runs FIRST. It is the only stage a user can
        demand synchronously (`justify`), and the only one whose input —
        the persisted trace record — is already final when the job
        starts. Behind discourse and reflection it landed 37-98s after
        the reply (measured); ahead of them it is ~11-20s. Nothing here
        depends on it running late: claims cite Note_N ids from PRIOR
        turns' recall hits, not memories this turn's reflection writes.
        The cost is that reflection's memory writes land that much later,
        which no one can observe — unlike a missing trail.
        """
        def _stage(name: str, fn, *args) -> None:
            try:
                fn(*args)
            except Exception as e:
                logger.warning(
                    f"[{self.character_name}] post-turn stage {name!r} "
                    f"failed: {e}")

        try:
            # Claim-level provenance (Level-2 verifiability): decompose
            # this turn's reply into attributed claims → claims.jsonl.
            # Reads the persisted trace record, so it audits exactly
            # what is durable. turn_seq is None when no trace was
            # written (pre-loop crash).
            if turn_seq is not None and self.attribution_enabled:
                _stage('claims', self._extract_and_log_claims, turn_seq, True)
            # Discourse tracks shared premises and standing decisions —
            # things two parties agreed. A sensor pushed a report; it
            # agreed to nothing. Running this on sensor turns built two
            # discourse segments under `sensor:factorio-telemetry` holding
            # agreements actually made with the user.
            if not from_sensor:
                _stage('discourse', self._update_discourse_async, source)
            # Reflection runs after discourse, so except on sensor turns the
            # companion state it is shown already covers this turn.
            #
            # It still runs for sensor turns — what a sensor turn teaches
            # is often worth keeping (a tool's real limits, a standing
            # instruction restated in game chat) — but attributed to the
            # human counterpart, not to the machine that pushed the text.
            # The dialog it reflects over is still the sensor's, so the
            # event itself is what gets read.
            #
            # Every stage here is wrapped in a try/except that logs and moves
            # on, so an argument that `_reflect_and_remember` does not take
            # would silently skip the reflection.
            #
            # A sensor turn on which she said nothing writes no memories;
            # the other reflection stages still run. Of 147 memories
            # written on sensor turns from 2026-11-06 to 2026-12-06, 111
            # came from such turns: 35 were lists of feed items, and in a
            # sample of 16 of the other 76, 12 recorded only that an email
            # had arrived. `silent` is passed in because this job runs
            # after the turn, when a later turn may have begun.
            if from_sensor:
                _stage('reflection', self._reflect_and_remember, source,
                       HUMAN_COUNTERPART, not silent, turn_seq)
            else:
                _stage('reflection', self._reflect_and_remember, source,
                       None, True, turn_seq)
            # Stage 5: drift active thread centroids toward the
            # current turn's embedding, weighted by thread activation.
            # No-op if no threads, no embedding, or all activations
            # below threshold. In-place property mutation; the
            # _persist_to_disk below handles save.
            _stage('thread_centroids', self._update_thread_centroids)
            if close:
                _stage('close_dialog', self.store.close_dialog, source)
            # Autosave. Memories written above land on disk here; without
            # this, a SIGINT mid-job loses the turn's memory updates.
            _stage('persist', self._persist_to_disk)
        except Exception as e:
            logger.warning(f"[{self.character_name}] post-turn work failed: {e}")

    def _process_user_turn(self, source: str, text: str, close: bool,
                           autonomous: bool = False,
                           autonomous_concern_id: Optional[str] = None,
                           image_url: Optional[str] = None,
                           modality: Optional[str] = None,
                           fire_id: Optional[str] = None,
                           hops: int = 0, xid: str = '',
                           counterpart: Optional[str] = None,
                           trigger: Optional[str] = None) -> None:
        """Drive one turn through the ReAct loop. The autonomous path
        (autonomous=True) reuses the same prompt construction so Jill's
        voice stays consistent and traces share format. Divergences are
        narrow: skip record_incoming (no fake user turn), suppress recall
        refresh (read-only — autonomous engagement is NOT user engagement),
        skip post-turn reflection/discourse (no user side to model from),
        and bump last_acted_at on the fired concern after success.
        """
        # Mark the turn in flight for /status. Cleared immediately after
        # _publish_say so a fresh user input isn't blocked-on-status by
        # the trace-write / post-turn reflection that follows. Use a
        # Cleared before _current_turn is set: the interrupt query accepts
        # only while _current_turn is a person's turn, so an Esc for this
        # turn cannot arrive before this line and be lost.
        self._interrupt_requested = False
        self._last_turn_preempted = False
        # try/finally so a crash mid-turn doesn't leave _current_turn
        # set forever.
        self._current_turn = {
            'kind': 'autonomous' if autonomous else 'user',
            'source': source,
            'text_preview': (text or '')[:120],
            'started_at': datetime.now(timezone.utc).isoformat(),
            'autonomous_concern_id': autonomous_concern_id,
            # Set only on a turn woken by a finished dispatch: whom it answers.
            'counterpart': counterpart,
            # A turn that ends itself between steps when a person's message
            # is waiting (chat/react.py). Only the two kinds whose input is
            # not lost by stopping: a concern fire, whose concern fires
            # again, and a turn woken by finished dispatches, whose results
            # go back to the holding list. A sensor report, a scheduled item
            # and a reminder are each consumed when their turn starts, so
            # those turns run to the end.
            'cuttable': self._turn_is_cuttable(
                autonomous, autonomous_concern_id, counterpart),
            # Set on an autonomous turn: what started it, as the outputs
            # window shows it beside the reply. Unset, the turn's source
            # is shown (a person, an agent, or a sensor by name).
            'trigger': trigger,
        }
        self._affect.set_trigger('autonomous' if autonomous else 'user')
        self._affect.set_mode('thinking')
        self._minted_this_turn = False          # the `mint` action: one per turn
        self._turn_popup: Optional[str] = None  # `respond`'s `popup` field
        # Background results finished since the last turn, delivered in this
        # one and no other (chat/background.py).
        self._background_turn_results = self._take_background_results()
        self._current_turn_hops = max(0, int(hops or 0))
        self._current_turn_xid = str(xid or '')
        # Fresh slot per turn. Reset here rather than at the end of the
        # inner turn so a crash between assignment and completion cannot
        # leak this turn's number into the next one, which would hand two
        # replies the same seq.
        self._pending_turn_seq = None
        # Shared clock for this turn's security work — see _run_security.
        # Reset here for the same reason: a leaked deadline would make the
        # next turn refuse its first probe.
        self._turn_security_deadline = None
        try:
            self._process_user_turn_inner(
                source, text, close,
                autonomous=autonomous,
                autonomous_concern_id=autonomous_concern_id,
                image_url=image_url, modality=modality,
                fire_id=fire_id)
        finally:
            self._current_turn = None
            self._current_turn_hops = 0
            self._current_turn_xid = ''
            self._affect.set_mode('idle')

    def _process_user_turn_inner(self, source: str, text: str, close: bool,
                                 autonomous: bool = False,
                                 autonomous_concern_id: Optional[str] = None,
                                 image_url: Optional[str] = None,
                                 modality: Optional[str] = None,
                                 fire_id: Optional[str] = None) -> None:
        # Reject image input early when the active backend route can't
        # carry it (Anthropic native, legacy cloud_llm). Bail before any
        # state mutation; let the user retry without the image.
        if image_url and not self.backend.supports_image_input:
            warn = (f"backend {self.backend.server!r} does not currently "
                    f"support image input — switch backends or omit the image.")
            logger.warning(f"[{self.character_name}] {warn}")
            self._publish_say(f"[{self.character_name}] {warn}")
            return

        # Empty-caption default: if an image arrived with no caption,
        # supply a directive so iter 1 has something to react to. CLI
        # already injects this; the safety net covers other transports.
        if image_url and not text:
            text = "Describe this image."

        # Persist image once on first arrival (data URIs only — http(s)
        # URLs are referenced as-is). Returns either a sha-keyed local
        # path (for the trace) or None.
        image_ref: Optional[str] = None
        if image_url:
            try:
                image_ref = self._persist_image_url(image_url)
            except Exception as e:
                logger.warning(f"[{self.character_name}] image persist failed: {e}")
                image_ref = None
            if image_ref is None and image_url.startswith(('http://', 'https://')):
                # URL passthrough — trace stores the URL itself.
                image_ref = image_url

        if not autonomous:
            self.store.record_incoming(source, text, close=close,
                                       modality=modality)
            self._append_conversation_entry(
                'in', source, text, meta=f'close={close}')

        if not text:
            if close:
                self.store.close_dialog(source)
            return

        # User-turn dynamics for user_concerns: decay all strengths,
        # then bump those that semantic-match this input. Skipped on
        # autonomous turns (the agent talking to itself doesn't shift
        # the user model). Order: decay first so a fresh mention's
        # full bump prevails over the same-turn decay step.
        self._pending_fire_digest = []
        from_sensor = is_sensor_source(source)
        if not autonomous:
            # user_concern strength models what the USER is preoccupied
            # with. A sensor turn is not the user saying anything, so it
            # must not decay or bump it: with rss-watcher on, every poll
            # carrying a headline would decay every concern and bump
            # whichever ones the news happened to match.
            if not from_sensor:
                self._decay_user_concerns_per_turn()
                self._bump_user_concerns_on_input(text)
            # Evidence bump for agent_concerns: same input, same gating.
            # Decay is service-based for agent concerns, so bump only.
            # Kept for sensor turns on purpose — a feed item pulling the
            # concern it bears on toward firing is the whole point of
            # watching a feed.
            self._bump_agent_concerns_on_input(text)
            # Fire-outcome aging: each user turn widens the reaction
            # window on pending autonomous fires; records past the cap
            # resolve to 'unobserved' (docs/fire-outcome-capture.md §4).
            #
            # Both of these are about the USER getting a chance to react,
            # so a sensor turn must not consume them. _take_unsurfaced_*
            # MARKS a fire surfaced: spending that on a turn the user
            # never sees would retire the reaction opportunity unused.
            if not from_sensor:
                self._age_pending_fire_outcomes()
                # Fire digest: surface each surviving pending fire once in
                # this turn's prompt so the user gets a reaction
                # opportunity inside the judgment window. Rendered by
                # _build_system_prompt; empty on autonomous turns (a fire
                # shouldn't be prompted to talk about other fires).
                self._pending_fire_digest = self._take_unsurfaced_pending_fires()

        # WIP-review inventory: only a wip_reviewer concern's own fire
        # sees the WIP accumulated across the other concerns. Failure
        # here degrades to an inventory-less review, not a lost turn.
        self._wip_review_inventory = []
        if autonomous and autonomous_concern_id:
            try:
                rev_note = self.resource_manager.get_resource(
                    autonomous_concern_id) or {}
                if (rev_note.get('properties') or {}).get('wip_reviewer'):
                    self._wip_review_inventory = self._collect_concern_wip(
                        exclude_id=autonomous_concern_id)
            except Exception as e:
                logger.warning(
                    f"[{self.character_name}] WIP-review inventory failed: {e}")

        # Compute thread activation distribution for the current turn.
        # Read by _build_system_prompt for the "current activity context"
        # block and (Stage 4b) by the remember subagent. Cheap — single
        # embedding + N cosine sims for N active threads. Skipped on
        # autonomous fires: those are agent-initiated (a concern's
        # instruction firing), not user activity, and shouldn't drive
        # thread surfacing or centroid drift.
        if not autonomous:
            self._current_thread_activation = self._compute_thread_activation(text)
        else:
            self._current_thread_activation = []
            self._current_turn_embedding = None

        orientation = self._orientation_summary(source, text)
        # Auto-RAG: pull top-k durable memories that match this turn's input.
        # Injected next to the Companion block in the system prompt; no ReAct
        # tool call required. Cheap miss (one embedding query).
        # Only on a turn someone sent (a person or a peer agent) and on the
        # turn that wakes her when a dispatch finishes, where she may report
        # a result to a person. A fired concern, a scheduled item, a
        # reminder and a sensor report get none. Graded 2026-12-06: of 150
        # memories shown on 50 fired and scheduled turns, 1 was needed and
        # 95 were on the turn's topic without being needed, most of them
        # restating its instruction; of 60 shown on 20 sensor turns, 2 were
        # needed (docs/proposals/2026-12-06-recall-person-turns.md). The
        # `recall` tool is unaffected.
        # The turn record's `counterpart` is set only on a dispatch wake.
        # Near misses are recorded on turns someone sent, as before.
        # On a turn someone sent, one model call reads the ten nearest and
        # keeps those the message needs, at most three (measured 2026-12-08,
        # docs/proposals/2026-12-08-recall-judge.md). A dispatch wake was not
        # measured and keeps the three nearest.
        self._recall_read_none_kept = None
        recall = self._memories_for_turn(source, text, autonomous, from_sensor)
        # Concerns surface: user_concerns (top by strength) + agent_concerns
        # (top by activation). Two separate lists — the prompt builder
        # renders each in its own section. No firing on user turns;
        # autonomous fires happen on tick via _handle_tick.
        agent_concerns = self._top_active_agent_concerns(fire_capable=True)
        user_concerns = self._top_active_user_concerns()

        log: List[Tuple[str, str]] = []
        iters: List[Dict[str, Any]] = []
        exit_reason = 'crashed'
        try:
            reply, log, iters, exit_reason = self._run_react_loop(
                source, text, orientation, recall=recall,
                agent_concerns=agent_concerns, user_concerns=user_concerns,
                image_url=image_url)
        except Exception as e:
            logger.error(f"[{self.character_name}] ReAct loop crashed: {e}")
            import traceback
            traceback.print_exc()
            reply = f"[{self.character_name}] I had trouble generating a reply: {e}"

        if exit_reason == 'crashed':
            # The turn leaves no record, but its number is used up: a concern
            # or a dispatch made in it holds that number, and the next turn
            # must not be taken for this one.
            self._assign_turn_seq()

        if exit_reason == 'interrupted':
            self._finish_interrupted_turn(
                source, text, log, iters, orientation=orientation,
                recall=recall, agent_concerns=agent_concerns,
                user_concerns=user_concerns, image_ref=image_ref)
            return
        if exit_reason == 'preempted':
            self._finish_preempted_turn(
                source, text, log, iters, orientation=orientation,
                recall=recall, agent_concerns=agent_concerns,
                user_concerns=user_concerns, image_ref=image_ref,
                fire_id=fire_id, concern_id=autonomous_concern_id)
            return
        if not autonomous and source in HUMAN_SOURCES:
            self._interrupted_note = None

        reply = (reply or '').strip()
        # Autonomous silence is a first-class outcome: a fired concern with a
        # "Silent on healthy" instruction (e.g. PV monitor) intentionally
        # produces no reply on the happy path. Skip the Telegram/Zenoh push
        # in that case — there's no user waiting for an ack — but keep the
        # "(no reply)" rewrite for the trace/store/CLI coda so /status and
        # autonomy logs still show that the concern fired and ran clean.
        # Agent-sourced turns may also end in silence (a peer exchange
        # reaching its natural close) — no human is waiting for an ack,
        # so skip the "(no reply)" publish exactly like autonomous runs.
        # A sensor turn joins the list: nobody asked, so nobody is waiting
        # for an ack. Until this was here, "otherwise stay silent" — which
        # rss-watcher's own report asks for — was not representable: the
        # only terminal action on a non-autonomous turn is `respond`, so an
        # empty reply published "(no reply)" to the user. Every one of 99
        # factorio sensor turns replied.
        intentionally_silent = (
            self._may_be_silent(source, autonomous, from_sensor) and not reply)
        if not reply:
            reply = "(no reply)"
        # Read by a quiet-period schedule item, which gives no further turns
        # once she has spoken in one (chat/background.py).
        self._turn_spoke = not intentionally_silent
        # Read by a schedule item with `show_said`, which records what she
        # said in its turn (chat/background.py). A crashed turn's error
        # message is not something she said.
        self._turn_reply = ('' if intentionally_silent or exit_reason == 'crashed'
                            else reply)

        # Assign this turn's seq now, before publish, so the reply can
        # carry the number the user needs to ask for its provenance
        # later ("justify 2393"). The trace write reuses the same value.
        # Only when a trace will actually be written — otherwise the
        # counter would advance past the line count it is seeded from.
        turn_seq_for_reply = self._assign_turn_seq() if iters else None

        act_type = 'auto_say' if autonomous else 'say'
        # File the reply under the counterpart it was addressed to, which on
        # an autonomous turn is the firing concern's entity, not `source`
        # (the character's own name). The READ side moved to that resolution
        # on 2026-08-16; this side did not, so every autonomous message went
        # into a thread with the agent herself — 1632 of them — while every
        # fire read the User thread. She could not see a word she had said
        # unprompted, and re-sent the same Hugging Face paper three times in
        # one day, twice inside an hour. Both sides now agree.
        reply_entity = self._reply_recipient(source, intentionally_silent)
        self._record_reply(reply_entity, reply, act_type, close,
                           intentionally_silent)
        if not intentionally_silent:
            # Replies are text on every route, including turns that arrived
            # by voice: the spoken branch was removed 2026-09-10 at Jill's
            # request, and putting one back is a change to tell her about.
            self._publish_say(
                reply,
                turn_seq=turn_seq_for_reply,
                trigger=(self._current_turn or {}).get('trigger') or source,
                popup=self._turn_popup,
                dispatch_result=bool(self._background_turn_results))
            # Agent-exchange reply routing: a turn sourced by a co-resident
            # agent gets this reply delivered back to that agent's inbox
            # (hop-budgeted in _route_reply_to_peer). The /action publish
            # above still happens, so the human sees both sides.
            if source in self._peers and reply != '(no reply)':
                self._route_reply_to_peer(source, reply,
                                          self._current_turn_hops,
                                          self._current_turn_xid)
        self._last_reply_at = datetime.now(timezone.utc).isoformat()
        logger.info(f"[{self.character_name}] -> {source} ({act_type}): {reply!r}")

        # Service the fired agent_concern AFTER successful reply
        # publication. Decrements activation per exit_reason and stamps
        # last_fired_at — the autonomous run has now actually executed.
        if autonomous and autonomous_concern_id:
            self._service_agent_concern(autonomous_concern_id, exit_reason)

        # Fire-outcome capture (phase 1): register this fire for outcome
        # judgment by a later user-turn's reflection stage 6
        # (docs/fire-outcome-capture.md §4). Silent fires resolve
        # immediately as 'unobservable' and never enter the registry.
        # Only real executions register — a crashed loop has no act to
        # judge. _register_fire_outcome is itself failure-tolerant.
        if (autonomous and autonomous_concern_id and fire_id
                and exit_reason in ('respond', 'max_iters', 'yield')):
            self._register_fire_outcome(
                fire_id, autonomous_concern_id, exit_reason, reply,
                intentionally_silent)

        # Successor-concern spawn, two routes into the same creation path
        # (both capped by _CONCERN_SUCCESSOR_MAX_DEPTH):
        #   max_iters — reactive: the loop was cut off; an LLM pass
        #               synthesizes what's left from the working log.
        #   yield     — intentional: the loop ended at a boundary it chose
        #               and stated the remainder itself; spawned verbatim,
        #               no synthesizer.
        if autonomous and autonomous_concern_id and exit_reason in ('max_iters', 'yield'):
            try:
                if exit_reason == 'yield':
                    succ_id = self._spawn_successor_from_yield(
                        autonomous_concern_id,
                        getattr(self, '_react_yield_next', None) or '')
                else:
                    succ_id = self._maybe_spawn_successor_concern(
                        autonomous_concern_id, text, log)
                if succ_id:
                    self._write_autonomy_event({
                        'event': 'successor_spawned',
                        'parent_concern_id': autonomous_concern_id,
                        'successor_concern_id': succ_id,
                        'via': exit_reason,
                    })
            except Exception as e:
                logger.warning(
                    f"[{self.character_name}] successor spawn failed for "
                    f"{autonomous_concern_id}: {e}")
        elif not autonomous and exit_reason in ('yield', 'max_iters'):
            # User-turn continuation: no parent concern exists — spawn a
            # fresh agent_concern so the user's task continues without
            # another prod. yield carries the remainder verbatim;
            # max_iters (the loop was cut off mid-work, observed live
            # 2026-07-15 on the smelting-line task) synthesizes it from
            # the working log, same as the autonomous route.
            try:
                if exit_reason == 'yield':
                    next_slice = getattr(self, '_react_yield_next', None) or ''
                else:
                    verdict, next_slice = self._synthesize_remainder(text, log)
                    next_slice = next_slice if verdict == 'remainder' else ''
                succ_id = self._spawn_concern_from_user_yield(next_slice)
                if succ_id:
                    self._write_autonomy_event({
                        'event': 'successor_spawned',
                        'parent_concern_id': None,
                        'successor_concern_id': succ_id,
                        'via': ('user_yield' if exit_reason == 'yield'
                                else 'user_max_iters'),
                    })
            except Exception as e:
                logger.warning(
                    f"[{self.character_name}] user-turn continuation spawn "
                    f"failed ({exit_reason}): {e}")

        # Trace write goes immediately after publish, before any slow
        # post-turn LLM work, so format_prompt can read the reasoning
        # trace without waiting on discourse/reflection. Skipped if we
        # never entered the ReAct loop (pre-loop crash above).
        if iters:
            self._write_react_trace(
                source, text, log, iters, reply, exit_reason, recall=recall,
                image_ref=image_ref)
            # Awareness feed: persist this turn's trace into
            # reasoning_history so the next turn's prompt prefix can
            # surface it. Same iters list — different store, different
            # render. Both autonomous and user-driven turns write here:
            # all reasoning is Jill's.
            self._write_reasoning_history(
                source, text, iters, reply, exit_reason,
                orientation=orientation, recall=recall,
                agent_concerns=agent_concerns, user_concerns=user_concerns,
                autonomous=autonomous, image_ref=image_ref, fire_id=fire_id)
        # This turn's trace seq, for the post-turn claim-attribution pass.
        # None when the trace was skipped (pre-loop crash) — _turn_seq
        # would still hold the PREVIOUS turn's value in that case.
        claims_turn_seq = self._turn_seq if iters else None

        # Post-turn work (discourse + reflection + close + persist) is
        # ~5-15s of LLM calls and conceptually a side effect of the turn.
        # Skipped on autonomous turns — there's no user side to update
        # discourse/companion from, and reflection over a Jill-only
        # monologue would pollute the memory store. We still need a
        # disk persist so last_acted_at survives a restart.
        if autonomous:
            # Delivery record, before the WIP rewrite and deliberately not
            # part of it. Verbatim, synchronous, no LLM — the one thing
            # here that cannot be summarized away. WIP is a summarizer and
            # it ate exactly this: "I sent Bruce the HarnessX paper"
            # compressed to "Harness focus: HarnessX", which reads as scope
            # rather than as a delivery, and the paper went out three more
            # times. Only for fires that actually spoke.
            if autonomous_concern_id and not intentionally_silent:
                self._record_surfaced(autonomous_concern_id, reply_entity,
                                      reply)
            # WIP continuity: rewrite the root concern's running summary
            # from this fire's outcome. One LLM call, on the post-turn
            # executor so the inbox loop isn't blocked. Only for fires
            # that actually ran ReAct to a meaningful exit.
            if autonomous_concern_id and exit_reason in ('respond', 'max_iters', 'yield'):
                try:
                    self._post_turn_executor.submit(
                        self._update_concern_wip, autonomous_concern_id,
                        text, log, reply, exit_reason)
                except RuntimeError:
                    # Executor already shut down (process tearing down).
                    # Fall back to synchronous so nothing is silently dropped.
                    self._update_concern_wip(
                        autonomous_concern_id, text, log, reply, exit_reason)
            try:
                self._persist_to_disk()
            except Exception as e:
                logger.warning(f"[{self.character_name}] autonomous persist failed: {e}")
            self._after_own_turn(claims_turn_seq)
            return

        if self.benchmark_mode:
            # Run reflection inline so a benchmark harness can snapshot
            # state immediately after the call returns and see fully-resolved
            # memory/concern writes from this turn.
            self._post_turn_work_tracked(source, close, claims_turn_seq,
                                         from_sensor, intentionally_silent)
        else:
            try:
                self._post_turn_busy = True
                self._post_turn_executor.submit(
                    self._post_turn_work_tracked, source, close,
                    claims_turn_seq, from_sensor, intentionally_silent)
            except RuntimeError:
                # Executor already shut down (process tearing down).
                # Fall back to synchronous so nothing is silently dropped.
                self._post_turn_work_tracked(source, close, claims_turn_seq,
                                             from_sensor, intentionally_silent)

    # ------------------------------------------------------------------
    # Steps that a character who is a person does differently: each is
    # overridden in chat/person.py.
    # ------------------------------------------------------------------

    def _memories_for_turn(self, source: str, text: str, autonomous: bool,
                           from_sensor: bool) -> List[Any]:
        """The memories a turn is shown; see the note at the call."""
        self_started = autonomous and not (
            self._current_turn or {}).get('counterpart')
        if self_started or from_sensor:
            return []
        if autonomous:
            return self._recall(text, k=3)
        return self._recall_for_message(
            text, source, self._previous_exchange(source, text))

    def _may_be_silent(self, source: str, autonomous: bool,
                       from_sensor: bool) -> bool:
        """Whether an empty reply on this turn is an answer: nobody waits."""
        return bool(autonomous or from_sensor or source in self._peers)

    def _record_reply(self, entity: str, reply: str, act_type: str,
                      close: bool, silent: bool) -> None:
        """File the reply in the conversation with `entity`."""
        self.store.record_outgoing(entity, reply, act_type=act_type,
                                   close=close)
        self._append_conversation_entry(
            'out', entity, reply, meta=f'act={act_type} close={close}')

    def _after_own_turn(self, turn_seq: Optional[int]) -> None:
        """Called at the end of a turn the character started itself."""

    def _fire_text(self, nid: str, text: str, instruction: str, wip: str,
                   finished: bool) -> str:
        """What a turn started by a concern is given as its input."""
        wip_section = (
            f"\n\nPrior work-in-progress from earlier fires of this "
            f"concern (don't redo what's done):\n{wip}" if wip else ""
        )
        # Delivery log rides after WIP: the summary says where the work
        # is, this says what has already gone out. See concerns.
        # _record_surfaced for why the two cannot be one field.
        surfaced_section = self._surfaced_block(nid)
        finished_section = (
            f"The check before this fire judged the work of this concern "
            f"({nid}) finished. First compare the procedure below with the "
            f"work-in-progress. If everything it asks for has been done, "
            f"do not repeat it: retire the concern and tell the user in one "
            f"plain sentence what was closed. If not, carry it out.\n\n"
            if finished else ""
        )
        return (
            f"A concern of mine has fired: {text}\n"
            f"Mode: autonomous\n\n"
            f"Execute the following procedure now and produce the "
            f"appropriate output. If the procedure specifies silence "
            f"under some condition, stay silent.\n\n"
            f"{finished_section}{instruction}{wip_section}{surfaced_section}"
        )

    # ------------------------------------------------------------------
    # Tick handler — Phase C autonomy entry point.
    # Triggered by the `tick` sensor's heartbeat. Gated by
    # self._autonomy_enabled (launcher --autonomy); when off, this is a
    # no-op so existing benchmarks and chat scenarios behave identically.
    # When on: grows agent_concern activations, identifies any whose
    # activation has crossed _AGENT_CONCERN_FIRE_THRESHOLD AND have an
    # instruction, then dispatches up to _AUTONOMOUS_FIRE_CAP concerns
    # through the standard ReAct pipeline. Surplus concerns stay above
    # threshold and surface on the next tick.
    #
    # The growth pass and the fire-check are deliberately LLM-free —
    # pure activation arithmetic — so this path stays cheap on ticks
    # where nothing is due. Once a concern crosses threshold, one triage
    # LLM call may run per candidate (_triage_fire_candidate) to judge
    # whether acting now is warranted; its 'defer' verdict is cached on
    # the note and aged (rhythm-scaled cooldown, cleared early by an
    # evidence bump), so an over-threshold-but-deferred concern does NOT
    # re-cost an LLM call every tick. Keep it that way: no LLM calls on
    # the idle-tick path, at most one cached-and-aged call per due
    # concern on the post-threshold path.
    # ------------------------------------------------------------------

    _AUTONOMOUS_FIRE_CAP = 2

    def _handle_tick(self) -> None:
        """Per-tick pass. Housekeeping always; firing only with --autonomy.
        When autonomy is on: grows activations, identifies fire-eligible
        concerns, runs up to _AUTONOMOUS_FIRE_CAP ReAct loops on their
        instructions, prints a CLI preamble + coda per fire, a deferral
        note if any are dropped, and appends one JSONL record per event to
        <memory>/autonomy.jsonl.
        """
        # Stale sweep runs unconditionally. It used to sit below the
        # autonomy gate, which made garbage collection a feature of
        # autonomous operation: with --autonomy off, satisfied and
        # abandoned concerns were tombstoned by nothing and accumulated
        # forever. That bit exactly when it hurt most — a session started
        # with autonomy off *in order to* clean up concerns safely was the
        # one session guaranteed not to clean up any. Sweeping is
        # housekeeping, not behaviour; only firing is behaviour.
        self._sweep_stale_agent_concerns()
        # A reminder from her action list is emailed to Bruce whether or not
        # autonomy is on; her turn on it needs autonomy (chat/actions.py).
        if self._fire_due_reminder():
            return
        if not self._autonomy_enabled:
            return
        # An item Bruce scheduled fires at its time, ahead of the concerns;
        # they get the next tick.
        if self._fire_due_schedule():
            return
        # Grow first, then check — ensures activations reflect elapsed
        # time before the fire decision. The sweep above already ran, so a
        # concern past its lifetime cannot fire on this tick.
        self._grow_agent_concerns_per_tick()
        fired = self._check_and_fire_agent_concerns()
        if not fired:
            return
        # Triage gate: per-candidate judgment (cached + aged) between
        # threshold crossing and ReAct dispatch. 'defer' and 'reset'
        # candidates drop out here. A 'finished' one runs so that the agent
        # can close it: the agent decides, not the check.
        verdicts = {c[0]: self._triage_fire_candidate(*c) for c in fired}
        to_run = [c for c in fired if verdicts[c[0]] in ('fire', 'finished')]
        if not to_run:
            return
        # Cap dispatch; the rest stay due (last_acted_at unchanged) and
        # surface on the next tick.
        deferred = to_run[self._AUTONOMOUS_FIRE_CAP:]
        to_run = to_run[:self._AUTONOMOUS_FIRE_CAP]

        if deferred:
            try:
                if sys.stdout.isatty():
                    sys.stdout.write(
                        f"\n{self._STATUS_DIM}[{self.character_name}] "
                        f"{len(deferred)} additional concern(s) deferred to next tick.{self._STATUS_RESET}\n"
                    )
                    sys.stdout.flush()
                else:
                    logger.info(
                        f"[{self.character_name}] {len(deferred)} concern(s) deferred to next tick")
            except Exception as e:
                logger.warning(f"[{self.character_name}] deferred-print failed: {e}")
            for nid, text, instruction in deferred:
                self._write_autonomy_event({
                    'event': 'deferred',
                    'concern_id': nid,
                    'concern_text': text,
                    'instruction': instruction,
                })

        for nid, text, instruction in to_run:
            # CLI preamble: tell the user what's about to happen before
            # the autonomous reply lands.
            preamble = (
                f"auto-firing concern: {text}\n"
                f"        → {instruction}"
            )
            try:
                if sys.stdout.isatty():
                    sys.stdout.write(
                        f"\n{self._STATUS_DIM}[{self.character_name}] "
                        f"{preamble}{self._STATUS_RESET}\n"
                    )
                    sys.stdout.flush()
                else:
                    logger.info(f"[{self.character_name}] {preamble}")
            except Exception as e:
                logger.warning(f"[{self.character_name}] preamble-print failed: {e}")

            started_at = datetime.now(timezone.utc)
            # fire_id: minted at dispatch, stamped into this fire event,
            # the react-trace record, and the pending-outcome record — the
            # join key that lets a trajectory builder assemble (trace
            # beats, outcome) for one episode (docs/fire-outcome-capture.md).
            fire_id = str(uuid.uuid4())
            outcome: Dict[str, Any] = {
                'event': 'fire',
                'fire_id': fire_id,
                'concern_id': nid,
                'concern_text': text,
                'instruction': instruction,
                'started_at': started_at.isoformat(),
            }
            # Tag self-extension fires so autonomy_review can score the
            # capability-proposal stream distinctly (Phase 2a).
            fired_note = self.resource_manager.get_resource(nid)
            if fired_note and (fired_note.get('properties') or {}).get('self_extension'):
                outcome['kind'] = 'capability_proposal'
            # Domain tag (e.g. factorio) for M-series stratification:
            # domain-tagged fires can be sliced out so the chat-only
            # composite stays comparable to frozen baselines.
            fired_domain = ((fired_note.get('properties') or {}).get('domain')
                            if fired_note else None)
            if fired_domain:
                outcome['domain'] = fired_domain
            # Imperative wrapper. Without it, instruction bodies written
            # as reference docs ("InfluxDB lives at...") get acknowledged
            # rather than executed. The framing forces "act now" and
            # supplies the firing mode for instructions that branch on it.
            # WIP from earlier fires (kept on the root of a successor
            # chain) rides along so consecutive fires don't start cold.
            root = self.resource_manager.get_resource(self._root_concern_id(nid))
            wip = str(((root or {}).get('properties') or {}).get('wip', '') or '').strip()
            finished = verdicts[nid] == 'finished'
            wrapped_instruction = self._fire_text(nid, text, instruction, wip, finished)
            try:
                # source=self.character_name marks this turn as agent-
                # originated; `_process_user_turn` skips record_incoming
                # on autonomous=True so no fake user message is logged.
                # The conversation history surfaced into the prompt is
                # still the User dialogue (see _build_react_user_prefix).
                self._process_user_turn(
                    source=self.character_name, text=wrapped_instruction, close=False,
                    autonomous=True, autonomous_concern_id=nid, fire_id=fire_id,
                    # A closure is told to the user, whoever the concern is with.
                    counterpart=HUMAN_COUNTERPART if finished else None,
                    trigger=f'concern: {text}')
                outcome['terminated'] = 'ok'
            except Exception as e:
                logger.error(f"[{self.character_name}] autonomous fire failed for {nid}: {e}")
                import traceback
                traceback.print_exc()
                outcome['terminated'] = 'crashed'
                outcome['error'] = str(e)

            finished_at = datetime.now(timezone.utc)
            outcome['finished_at'] = finished_at.isoformat()
            outcome['duration_s'] = round((finished_at - started_at).total_seconds(), 2)

            # Pull the just-written reasoning trace tail to enrich the
            # autonomy record (iters, exit_reason, response). Best effort
            # — if the trace can't be read, the JSONL line still has the
            # core fields.
            cut_at_once = (getattr(self, '_last_turn_preempted', False)
                           and not getattr(self, '_last_turn_preempted_steps', 0))
            if cut_at_once:
                # No trace record was written for this fire; the last record
                # on file belongs to an earlier turn.
                outcome['terminated'] = 'preempted'
                outcome['react_iters'] = 0
                outcome['react_exit_reason'] = 'preempted'
            try:
                recs = [] if cut_at_once else self._load_reasoning_records()
                if recs:
                    last = recs[-1]
                    outcome['react_iters'] = int(last.get('iters', 0) or 0)
                    outcome['react_exit_reason'] = last.get('exit_reason', '')
                    # Trace stores the synthesized response under
                    # `raw_response`; previously this read `reply` and
                    # always came back empty.
                    reply = str(last.get('raw_response', '') or '')
                    outcome['response_chars'] = len(reply)
                    outcome['response_brief'] = reply[:200]
            except Exception as e:
                logger.warning(f"[{self.character_name}] autonomy-trace read failed: {e}")

            self._write_autonomy_event(outcome)
            preempted = getattr(self, '_last_turn_preempted', False)

            # Post-fire CLI coda: closes the visual loop the preamble opens.
            iters_n = outcome.get('react_iters', '?')
            term = outcome.get('react_exit_reason') or outcome.get('terminated', '?')
            dur = outcome.get('duration_s', '?')
            brief = (outcome.get('response_brief') or '').replace('\n', ' ')
            if len(brief) > 80:
                brief = brief[:77] + '…'
            coda = f"auto-fire complete: {iters_n} iters, {dur}s, {term} — {brief}"
            try:
                if sys.stdout.isatty():
                    sys.stdout.write(
                        f"{self._STATUS_DIM}[{self.character_name}] "
                        f"{coda}{self._STATUS_RESET}\n"
                    )
                    sys.stdout.flush()
                else:
                    logger.info(f"[{self.character_name}] {coda}")
            except Exception as e:
                logger.warning(f"[{self.character_name}] coda-print failed: {e}")
            if preempted:
                # A person is waiting: the other due concerns fire on a
                # later tick.
                break

    # ------------------------------------------------------------------
    # Sensor wiring — mirrors executive_node._start_sensors. Reads the
    # launcher-populated _sensor_metadata_by_name + per-character
    # `sensors:` list, spawns one daemon thread per sensor.
    # ------------------------------------------------------------------

    def _start_sensors(self) -> None:
        all_sensors = self.config.get('_sensor_metadata_by_name') or {}
        char_sensors = self.config.get('sensors', []) or []
        if not all_sensors or not char_sensors:
            return

        try:
            from pathlib import Path
            sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
            from sensor_runner import SensorRunner
            from utils.sensor_loader import parse_schedule
        except ImportError as e:
            logger.warning(f"[{self.character_name}] sensor module import failed: {e}")
            return

        if not hasattr(self, '_sensor_threads'):
            self._sensor_threads: List[threading.Thread] = []

        for sensor_cfg in char_sensors:
            s_name = sensor_cfg.get('name', '')
            if not s_name or s_name not in all_sensors:
                if s_name:
                    logger.warning(
                        f"[{self.character_name}] sensor '{s_name}' declared but not found in src/sensors/")
                continue
            sensor_meta = all_sensors[s_name]

            overrides: Dict[str, Any] = {}
            if 'schedule' in sensor_cfg:
                secs = parse_schedule(sensor_cfg['schedule'])
                if secs is not None:
                    overrides['schedule_seconds'] = secs
            if 'parameters' in sensor_cfg:
                overrides['parameters'] = sensor_cfg['parameters']
            if 'gate' in sensor_cfg:
                overrides['gate'] = sensor_cfg['gate']
            if 'disposition' in sensor_cfg:
                overrides['disposition'] = sensor_cfg['disposition']

            try:
                runner = SensorRunner(
                    sensor_name=s_name,
                    sensor_meta=sensor_meta,
                    character_name=self.character_name,
                    scenario_overrides=overrides,
                    resource_manager=self.resource_manager,
                    zenoh_session=self._zenoh_session,
                    available_tools={},
                    shutdown_event=self.shutdown_event,
                )
                t = threading.Thread(
                    target=runner.run,
                    name=f"sensor-{self.character_name}-{s_name}",
                    daemon=True,
                )
                t.start()
                self._sensor_threads.append(t)
                logger.info(
                    f"[{self.character_name}] started sensor {s_name} "
                    f"(interval={runner.schedule_seconds}s)")
            except Exception as e:
                logger.error(f"[{self.character_name}] failed to start sensor {s_name}: {e}")

    # ------------------------------------------------------------------
    # Main loop
    # ------------------------------------------------------------------

    # Character lock: two chat loops with the same character name share
    # cognitive/{name}/sense_data and BOTH act on every event (observed
    # live 2026-07-14: jill-chat + jill-factorio double-executed fac-stop
    # and answered every CLI turn twice). Refuse to start a duplicate.

    def _character_lock_path(self):
        from pathlib import Path
        d = Path('~/.cache/cognitive/locks').expanduser()
        d.mkdir(parents=True, exist_ok=True)
        return d / f"chat_loop_{self.character_name}.pid"

    def _acquire_character_lock(self) -> Optional[str]:
        """Returns None on success, or an error string naming the holder."""
        path = self._character_lock_path()
        if path.exists():
            try:
                other = int(path.read_text().strip())
            except (ValueError, OSError):
                other = None
            if other is not None and other != os.getpid():
                try:
                    os.kill(other, 0)   # liveness probe only
                except OSError:
                    logger.info(f"[{self.character_name}] stale character lock "
                                f"(pid {other} gone); taking over")
                else:
                    return (f"another chat loop for character "
                            f"'{self.character_name}' is already running "
                            f"(pid {other}) — refusing to start a second one; "
                            f"stop it first (both would act on every event)")
        try:
            path.write_text(str(os.getpid()))
        except OSError as e:
            logger.warning(f"[{self.character_name}] could not write character lock: {e}")
        return None

    def _release_character_lock(self) -> None:
        path = self._character_lock_path()
        try:
            if path.exists() and path.read_text().strip() == str(os.getpid()):
                path.unlink()
        except OSError as e:
            logger.warning(f"[{self.character_name}] could not release character lock: {e}")

    def run(self) -> None:
        lock_err = self._acquire_character_lock()
        if lock_err:
            logger.error(f"[{self.character_name}] {lock_err}")
            print(f"FATAL: {lock_err}", file=sys.stderr)
            return
        self._open_zenoh()
        # Sensors start AFTER zenoh — they publish to sense_data on the
        # same session.
        try:
            self._start_sensors()
        except Exception as e:
            logger.warning(f"[{self.character_name}] _start_sensors failed: {e}")

        def _watch_shutdown():
            self.shutdown_event.wait()
            self.shutdown_requested = True
            self._inbox.put({'__shutdown__': True})

        threading.Thread(target=_watch_shutdown, daemon=True).start()

        try:
            while not self.shutdown_requested:
                try:
                    msg = self._inbox.get(timeout=1.0)
                except queue.Empty:
                    continue

                if msg.get('__shutdown__'):
                    break

                kind = msg.get('kind', 'user')
                if kind == 'background':
                    try:
                        self._handle_background_wake()
                    except Exception as e:
                        logger.error(f"[{self.character_name}] background wake crashed: {e}")
                        import traceback
                        traceback.print_exc()
                    continue
                if kind == 'tick':
                    # Clear BEFORE handling: a tick arriving while this one
                    # runs must still be queued, or a long autonomy pass
                    # would swallow the next heartbeat entirely.
                    self._tick_pending = False
                    logger.debug(f"[{self.character_name}] <- tick")
                    try:
                        self._handle_tick()
                    except Exception as e:
                        logger.error(f"[{self.character_name}] tick handling crashed: {e}")
                        import traceback
                        traceback.print_exc()
                    continue

                # Default: user turn (back-compat with messages that
                # don't carry a 'kind' field).
                source = msg.get('source', 'User')
                text = msg.get('text', '')
                close = bool(msg.get('close', False))
                image_url = msg.get('image_url')
                modality = msg.get('modality')
                hops = int(msg.get('hops') or 0)
                xid = str(msg.get('xid') or '')
                img_tag = ' [+image]' if image_url else ''
                logger.info(f"[{self.character_name}] <- {source}: {text!r} (close={close}){img_tag}")

                try:
                    self._process_user_turn(source, text, close,
                                            image_url=image_url, modality=modality,
                                            hops=hops, xid=xid)
                except Exception as e:
                    logger.error(f"[{self.character_name}] turn handling crashed: {e}")
                    import traceback
                    traceback.print_exc()
        finally:
            # Drain any in-flight post-turn jobs so their memory writes
            # and discourse updates land on disk before we tear down.
            # wait=True blocks until the current job (if any) completes;
            # queued jobs also drain in order.
            try:
                self._post_turn_executor.shutdown(wait=True)
            except Exception as e:
                logger.warning(f"[{self.character_name}] executor shutdown failed: {e}")
            # Final flush after the executor drains so any work it did
            # in its last job (or that we did synchronously) is on disk.
            self._persist_to_disk()
            self._shutdown_zenoh()
            self._release_character_lock()

