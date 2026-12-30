"""Concerns — agent_concerns (pressure-driven, fire autonomously) and
user_concerns (recall-driven, shape responses): creation, dynamics,
fire-time triage, WIP continuity, serialization. ConcernsMixin for
ChatLoop, moved verbatim from chat_loop.py in the 2026-06 mixin
refactor."""

from __future__ import annotations

import json
import logging
import os
import sys
from datetime import datetime, timedelta, timezone
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

# Make sibling src/ modules importable when launched from src/ as cwd.
_THIS_DIR = os.path.dirname(os.path.abspath(__file__))
_SRC_DIR = os.path.dirname(_THIS_DIR)
if _SRC_DIR not in sys.path:
    sys.path.insert(0, _SRC_DIR)

from utils.json_utils import repair_json_string  # noqa: E402
from utils.file_utils import atomic_write_json  # noqa: E402

logger = logging.getLogger('chat_loop')

# ===== Concerns: two collections, asymmetric dynamics =====
#
# Concerns split into two collections that share infrastructure but
# carry different semantics and different update rhythms.
#
#   user_concerns: "what the user cares about." Models the user's current
#       preoccupations. Strength decays each user turn (recall-driven —
#       if it doesn't come up, we stop tracking it). Bumped when user
#       input semantic-matches the concern. Pruned below threshold.
#       Surfaces in the prompt adjacent to companion. Does NOT fire
#       autonomously — its job is to shape Jill's responses to requests
#       by being recalled when relevant.
#
#   agent_concerns: "what I (Jill) want to act on." Pressure-driven.
#       Activation grows each tick at a rate derived from rhythm_hours;
#       decremented on service (autonomous fire). Fires when activation
#       >= threshold AND the concern carries an instruction. Seeds live
#       here as architectural baseline (seed=True) and source derived
#       agent_concerns via reflection.
#
# The asymmetry — strength decays, activation grows — is the real point:
# user models are recall-driven (silence implies disinterest); agent action
# is pressure-driven (silence implies untended work).
_AGENT_CONCERNS_COLLECTION_NAME = "agent_concerns"

_USER_CONCERNS_COLLECTION_NAME  = "user_concerns"

_CONCERN_STATUSES = ('active', 'satisfied', 'abandoned')

# ----- user_concerns dynamics -----
# strength ∈ [0, 1]. Decay applied at user-turn entry. Bump applied
# when input similarity >= bump threshold, capped to the top few matches
# per turn so broad topical conversation can't sustain an unbounded
# population (observed 2026-06: 34 concerns, bump uncapped at +0.30,
# decay never won). Pruned below prune threshold. Concerns whose last
# bump is older than the stale window are swept active → satisfied
# (wall-clock obsoleting; reflection recurrence can reopen them).
_USER_CONCERN_DECAY_PER_TURN  = 0.05   # strength lost per user turn

_USER_CONCERN_BUMP_THRESHOLD  = 0.5    # similarity ≥ this counts as a hit

_USER_CONCERN_BUMP_AMOUNT     = 0.15   # gained per hit (capped at 1.0)

_USER_CONCERN_BUMP_MAX_PER_TURN = 3    # at most this many bumped per turn

_USER_CONCERN_PRUNE_THRESHOLD = 0.10   # delete below this

_USER_CONCERN_PROMPT_BUDGET   = 5      # top-K by strength surfaced

_USER_CONCERN_STALE_DAYS      = 14     # unbumped this long → satisfied

# Heat coupling user model → agenda: a user_concern bumped ACROSS this
# strength (crossing, not dwelling — one bump per turn at most) applies
# an evidence bump to any active agent_concern carrying the
# user_model_reviewer property (the "review what the user has been
# tracking" seed). Hot-but-transient concerns can spike to 1.0 and
# decay to prune well inside the reviewer's rhythm; the crossing pulls
# the reviewer's fire forward so it looks while the heat is real.
# Whether anything warrants action stays with the reviewer's
# instruction at fire time.
_USER_CONCERN_HIGH_STRENGTH   = 0.70   # crossing this bumps the reviewer

# ----- agent_concerns dynamics -----
# activation ∈ [0, 1]. Grows each tick proportional to elapsed wall-
# clock time. Decremented on service per exit_reason. Fires when
# activation ≥ fire threshold AND instruction is non-null AND status
# is active. Floored at 0; capped at 1.
_AGENT_CONCERN_FIRE_THRESHOLD   = 0.70 # activation ≥ this allows fire

_AGENT_CONCERN_SERVICE_FULL     = 0.60 # decrement on respond exit

_AGENT_CONCERN_SERVICE_PARTIAL  = 0.25 # decrement on max_iters exit

_AGENT_CONCERN_PROMPT_BUDGET    = 5    # top-M by activation surfaced

# Evidence bumps: incoming (non-autonomous) input that semantically
# matches an active agent_concern raises its activation — evidence
# accumulating around a domain pulls it toward firing ahead of its
# wall-clock rhythm. A bump also clears any cached triage 'defer'
# verdict (see _triage_agent_concern): new evidence reopens the
# question of whether action is warranted.
_AGENT_CONCERN_BUMP_THRESHOLD = 0.50   # similarity ≥ this counts as a hit

_AGENT_CONCERN_BUMP_AMOUNT    = 0.15   # gained per hit (capped at 1.0)

# ----- population, candidates, expectations (2026-09-07) -----
#
# The population once reached 34 concerns that decay could not beat. Every
# path that lets the agent's own noticing become a concern makes that
# easier, so the cap comes first and is live from day one; the two new
# sources start in shadow — they write rows to <memory>/ and change nothing
# — until a week of rows has been read. Flipping a flag is one line.
# Candidates went live 2026-09-10 after 65 shadow rows (four would_promote,
# one observation; repeat promotion merges; the cap had refused nothing),
# put to Jill and accepted. Expectations stay in shadow until the fire-side
# CHECK runs once per fire and a repeat violation stops bumping.
# 2026-09-12: a promoted candidate carries the instruction reflection wrote
# for it; without one it is logged and not created (four instruction-less
# promotions of one observation had held a third of the working set and
# could never fire). A theme is promoted once: a later recurrence whose
# earlier would_promote row created or merged a concern is skipped. A cap
# refusal also records which concern each displacement rule would have
# retired (shadow: nothing is retired) — see _shadow_displacement_victims.
_AGENT_CONCERN_POPULATION_CAP = 12     # active non-seed agent concerns
# Personal concerns (2026-12-14, Jill's proposal, Bruce's go). A concern the
# agent mints with `personal: true` records something about the user's life
# that she chose to return to later. These are counted against their own cap
# and not against the cap above, so research and monitoring concerns cannot
# take their slots. A personal concern ends when she retires it. One she
# does not retire is closed this many rhythms after it was created, which
# allows two fires; ended personal concerns are deleted and not revived.
_PERSONAL_CONCERN_CAP = 2
_PERSONAL_CONCERN_LIFETIME_RHYTHMS = 3
_CANDIDATES_LIVE = True                # promote recurring candidates to concerns
_EXPECTATIONS_LIVE = True              # a violated aversive expectation bumps (live 2026-09-22, Jill agreed)
_CANDIDATES_FILE = 'concern_candidates.jsonl'
# ----- self-minted concerns (2026-09-10, agreed with Jill) -----
#
# The `mint` action lets the agent turn something noticed mid-turn into a
# durable concern of her own: her sentence, her instruction, her rhythm.
# It goes through _add_agent_concern with recurrence NOT skipped, so the
# cap and the similarity merge apply, unlike a yield's remainder. Her
# terms: one mint per turn (user turns only at first; fires too since
# 2026-09-22, still in shadow: she never minted in a user turn, and said the
# interests mint is for arise while she works in fires), rhythm within
# [_MINT_RHYTHM_MIN_HOURS, _MINT_RHYTHM_MAX_HOURS] (she asked for a floor
# of 6; 8 is the smallest allowed bucket above it), surface text is the
# sentence itself with no prefix. Every mint is recorded to
# <memory>/self_mints.jsonl; with _MINT_LIVE False it creates no concern.
# Live since 2026-10-04 (Bruce's decision): in 24 days of shadow she never
# minted, and the tool description told her a shadow mint creates nothing,
# so the rows the shadow period was waiting for were never going to come.
_MINT_LIVE = True
_MINTS_FILE = 'self_mints.jsonl'
_MINT_RHYTHM_MIN_HOURS = 8
_MINT_RHYTHM_MAX_HOURS = 168
_EXPECTATIONS_FILE = 'expectation_checks.jsonl'
_CANDIDATE_PROMOTE_COUNT = 3           # recurrences in a week before promotion
_EXPECT_USER_FRESH_HOURS = 168.0       # a user-concern expectation older than this is not checked

# rhythm_hours: declared target fire interval. Used at concern creation
# to derive activation growth-per-elapsed-hour:
#   growth_per_hour = (FIRE_THRESHOLD - POST_SERVICE_FLOOR) / rhythm_hours
# where POST_SERVICE_FLOOR ≈ FIRE_THRESHOLD - SERVICE_FULL.
# A concern with rhythm_hours=24 fires roughly daily after full service.
#
# Allowlist matches the legacy cadence values. Default is weekly (168h)
# — chosen to err toward not firing too much when reflection lacks
# rhythm signal (typical for seed-derived self-orientation concerns).
# rhythm_source provenance ('external'|'urgency'|'default'|'self') is
# recorded on the note so we can audit how often the default fires versus
# reflection-extracted rhythms; 'self' is a rhythm the agent chose in a
# `mint` action.
_AGENT_CONCERN_RHYTHM_HOURS_ALLOWED = (1, 2, 4, 8, 12, 24, 168)

_AGENT_CONCERN_DEFAULT_RHYTHM_HOURS = 168    # weekly default

# Successor-concern depth cap. When a fired concern's ReAct loop hits
# REACT_MAX_ITERS, the fallback path can spawn a successor concern with
# the narrowed remainder of the work. To prevent slow-motion infinite
# loops, depth is capped — a chain of original → successor → successor
# is the most we'll ever produce automatically. Beyond that, the fallback
# response just stands and the user can re-engage manually.
_CONCERN_SUCCESSOR_MAX_DEPTH = 2

# Per-concern work-in-progress: a running summary of autonomous-fire
# findings kept in the `wip` property of the root concern of a chain.
# Injected into the fire frame, the triage prompt, and the successor
# synthesizer so consecutive fires don't start cold. Rewritten (not
# appended) after each completed fire; hard length cap as a backstop
# against summarizer drift.
_CONCERN_WIP_MAX_CHARS = 1500

# Similarity threshold for recurrence detection on creation. A candidate
# concern whose top match in its collection exceeds this value is treated
# as the same concern: we refresh / promote the existing note rather
# than create a near-duplicate. Tuned high vs the 0.5 used for surfacing
# recall because a false merge silently loses specificity while a missed
# merge just creates a sibling that can be merged manually.
_CONCERN_RECURRENCE_THRESHOLD = 0.8

# ----- fire-outcome capture (phase 1: capture only) -----
# Each autonomous fire registers a pending record awaiting outcome
# judgment (docs/fire-outcome-capture.md). Judgment rides the existing
# post-turn reflection call as stage 6 — zero added LLM calls. Pending
# records age per user turn; the reaction window closes at the turn cap
# or the wall-clock cap, whichever hits first, resolving to 'unobserved'
# (distinct from 'unobservable' — a silent fire that never had anything
# user-visible to react to).
_FIRE_OUTCOME_EXPIRY_TURNS = 3         # user turns before pending → unobserved

_FIRE_OUTCOME_EXPIRY_DAYS = 7          # wall-clock cap on the reaction window

_FIRE_OUTCOME_MAX_PER_REFLECTION = 3   # outcomes judged per reflection call

_FIRE_OUTCOME_DIGEST_CHARS = 280       # reply digest cap in the pending record

_FIRE_OUTCOME_EVIDENCE_CHARS = 200     # evidence cap in the outcome record

# Fire digest: pending fires surfaced (once each) in the next user turn's
# prompt so the user gets a reaction opportunity inside the judgment
# window. Cap mirrors _FIRE_OUTCOME_MAX_PER_REFLECTION's conservatism.
_FIRE_DIGEST_MAX_ITEMS = 3

# Outcomes the reflection LLM may assign. 'unobserved'/'unobservable'
# are runtime-resolved, never LLM-judged.
_FIRE_OUTCOME_JUDGED = ('helped', 'neutral', 'hindered', 'ignored')

# --- Legacy aliases (in-flight rename; will be removed once dynamics rewrite lands)
# one_shot = finite task: fires once at the right moment, completes on a
# clean exit, never revives (spawned by yield/max_iters continuations and
# by reflection when the exchange asks for a one-time action).
# durable = standing concern: recurs on its rhythm until closed or stale.
_CONCERN_CATEGORIES = ('one_shot', 'durable')

_CONCERN_CADENCE_HOURS_ALLOWED = _AGENT_CONCERN_RHYTHM_HOURS_ALLOWED

_CONCERN_DEFAULT_CADENCE_HOURS = {'one_shot': 1, 'durable': 24}

_CONCERN_DEFAULT_LIFETIME_DAYS = {'one_shot': 0.5, 'durable': 120.0}

_CONCERN_SATISFIED_THRESHOLD = 0.1

# Dead-concern cleanup: abandoned concerns and satisfied one-shots are
# permanently non-functional (abandoned = invisible to similarity search,
# can never fire or revive; a completed one-shot must never revive — its
# instruction is a snapshot of a finished intention). Past this grace
# they are tombstoned verbatim to <memory>/concerns_graveyard.jsonl and
# hard-deleted by the sweep. Satisfied DURABLE concerns are kept: they
# are the recurrence-revival pool. Seeds are never touched.
_DEAD_CONCERN_GRACE_DAYS = 7

_CONCERN_LIFETIME_MIN_DAYS, _CONCERN_LIFETIME_MAX_DAYS = 0.1, 3650.0

_CONCERN_ALWAYS_ON_BUDGET = _AGENT_CONCERN_PROMPT_BUDGET

def _agent_concern_growth_for_elapsed(rhythm_hours: float, elapsed_hours: float) -> float:
    """Activation growth proportional to elapsed wall-clock hours.

    A concern with rhythm_hours=24 (daily target) grows from POST_SERVICE_FLOOR
    to FIRE_THRESHOLD over 24 elapsed hours. Independent of tick frequency —
    uses real elapsed time, so changing the tick schedule doesn't shift the
    firing rhythm.
    """
    if rhythm_hours <= 0 or elapsed_hours <= 0:
        return 0.0
    floor = max(0.0, _AGENT_CONCERN_FIRE_THRESHOLD - _AGENT_CONCERN_SERVICE_FULL)
    span = _AGENT_CONCERN_FIRE_THRESHOLD - floor
    return span * (elapsed_hours / float(rhythm_hours))

def _triage_defer_cooldown_hours(rhythm_hours: float) -> float:
    """How long a cached triage 'defer' verdict suppresses re-triage.
    Scaled to the concern's rhythm so a weekly concern deferred once
    isn't re-asked hourly, clamped to [1h, 24h]. A semantic evidence
    bump clears the cached verdict early (see
    _bump_agent_concerns_on_input)."""
    return min(24.0, max(1.0, float(rhythm_hours) / 8.0))

# Consecutive defers before triage fires anyway, ignoring its own verdict.
# The cooldown re-asks the question; it does not make the answer
# falsifiable. A concern waiting on ambient state (am I there yet) is
# decided from the measured lines in the triage prompt, but one waiting on
# whether a tool works has no measured state at all — the only way to find
# out is to call it, which is the action being deferred. So the reason
# outlives the fault: Note_3980 deferred the X feed 60 hours running on
# "401 Unauthorized" that had been fixed days earlier, and 280 hours
# before that on a 503. Six is a retest interval, not a judgement: at the
# 1h cooldown floor it costs one extra loop every six hours, and it scales
# with rhythm because the cooldown does.
_TRIAGE_MAX_CONSECUTIVE_DEFERS = 6

def _snap_rhythm_hours(value) -> int:
    """Snap a rhythm_hours value to the nearest allowed bucket. Returns
    the default when value is None / unparseable / out of range."""
    try:
        v = float(value) if value is not None else None
    except (TypeError, ValueError):
        v = None
    if v is None or v <= 0:
        return _AGENT_CONCERN_DEFAULT_RHYTHM_HOURS
    return min(_AGENT_CONCERN_RHYTHM_HOURS_ALLOWED, key=lambda b: abs(b - v))


class ConcernsMixin:
    """Mixin for ChatLoop — moved verbatim from chat_loop.py."""

    # ------------------------------------------------------------------
    # Concerns — actionable directives Jill should keep ready to advance.
    # Distinct from memories (stable specifics): a concern is something
    # she can reasonably expect to act on as an instruction; a preference
    # ("be brief") is a modifier that stays in memories.
    #
    # Lifecycle is lazy: weight = exp(-(now - last_engaged_at) / tau)
    # is computed at read time. Recall hits refresh last_engaged_at.
    # When weight drops below _CONCERN_SATISFIED_THRESHOLD the concern
    # transitions active → satisfied at the next read, except for seed
    # concerns (architectural baseline from YAML, immune to decay).
    # ------------------------------------------------------------------

    def _init_agent_concerns(self) -> None:
        """Get-or-create the agent_concerns Collection, mark it persistent,
        ensure semantic index exists. Idempotent across restarts."""
        try:
            cid = self.resource_manager.named_collections.get(_AGENT_CONCERNS_COLLECTION_NAME)
            if not cid:
                success, cid, err, _ = self.resource_manager.create_collection(
                    self.character_name, [], "list", "chat-loop", "",
                    _AGENT_CONCERNS_COLLECTION_NAME,
                    {"kind": "agent_concerns"},
                )
                if not success or not cid:
                    logger.warning(f"[{self.character_name}] create agent_concerns collection failed: {err}")
                    return
            self.resource_manager.mark_persistent(cid, self.character_name)
            self.resource_manager.index_collection(self.character_name, cid, index_type='semantic')
            self._agent_concerns_collection_id = cid
        except Exception as e:
            logger.warning(f"[{self.character_name}] _init_agent_concerns failed: {e}")

    def _init_user_concerns(self) -> None:
        """Get-or-create the user_concerns Collection, mark it persistent,
        ensure semantic index exists. Distinct from agent_concerns:
        decays per turn, bumped by user-input similarity, never fires
        autonomously. Idempotent across restarts."""
        try:
            cid = self.resource_manager.named_collections.get(_USER_CONCERNS_COLLECTION_NAME)
            if not cid:
                success, cid, err, _ = self.resource_manager.create_collection(
                    self.character_name, [], "list", "chat-loop", "",
                    _USER_CONCERNS_COLLECTION_NAME,
                    {"kind": "user_concerns"},
                )
                if not success or not cid:
                    logger.warning(f"[{self.character_name}] create user_concerns collection failed: {err}")
                    return
            self.resource_manager.mark_persistent(cid, self.character_name)
            self.resource_manager.index_collection(self.character_name, cid, index_type='semantic')
            self._user_concerns_collection_id = cid
        except Exception as e:
            logger.warning(f"[{self.character_name}] _init_user_concerns failed: {e}")

    def _autonomy_log_path(self) -> 'Path':
        """Path to <memory>/autonomy.jsonl — one JSON record per
        autonomous-fire event (fire/deferred). Append-only, separate
        from reasoning_trace.jsonl so 'what has Jill been doing on her
        own?' is grep-able as a clean stream."""
        return self._memory_dir() / 'autonomy.jsonl'

    def _write_autonomy_event(self, event: Dict[str, Any]) -> None:
        """Append one event record to autonomy.jsonl (stamps ts/character;
        best-effort — see utils.file_utils.append_jsonl)."""
        from utils.file_utils import append_jsonl
        append_jsonl(self._autonomy_log_path(), event,
                     character=self.character_name)

    @staticmethod
    def _seed_concern_name(ident) -> str:
        """Named-note slot for a seed: an explicit YAML `name:` (stable
        across list edits) or, legacy, the entry's list index."""
        return f"chat:agent_concern:seed:{ident}"

    def _adopt_legacy_seed_slot(self, name: str, idx: int) -> None:
        """One-time migration to name-keyed slots: if the name-keyed slot
        is empty but the index-keyed slot from the pre-name era exists,
        rename that note into the name-keyed slot. Pairing by list
        position is exactly how the index scheme assigned slots; any
        text/flag drift the index scheme caused (a list insertion
        re-labeled every later seed — observed live 2026-07-17: slot 5
        carried WIP-reviewer text with the X-feed instruction synced on
        top) is repaired by the authoritative sync that follows. The
        target slot is verified empty first, so set_resource_name's
        replace-prior-note path (a delete) can never trigger."""
        nn = self.resource_manager.named_notes
        if name in nn:
            return
        legacy = self._seed_concern_name(idx)
        nid = nn.get(legacy)
        if not nid:
            return
        ok, err = self.resource_manager.set_resource_name(nid, name)
        if ok:
            logger.info(
                f"[{self.character_name}] seed slot migrated: "
                f"{legacy} -> {name} ({nid})")
        else:
            logger.warning(
                f"[{self.character_name}] seed slot migration failed "
                f"({legacy} -> {name}): {err}")

    def _seed_concerns_from_config(self, character_config: dict) -> None:
        """Instantiate seed concerns listed under YAML key `concerns:`.
        Seeds become agent_concerns with seed=True. They source derived
        agent_concerns via reflection and also carry their own instruction
        (if any) for direct firing. Idempotent — each seed gets a stable
        named-note slot.

        Slots are keyed by the entry's explicit YAML `name:` when present
        (index-keyed slots are adopted once, see _adopt_legacy_seed_slot);
        unnamed entries keep the legacy index key, where inserting or
        reordering entries re-labels seeds — name every entry. For a
        name-keyed seed the YAML is authoritative for identity and
        procedure (text, flags, domain, rhythm, instruction); runtime
        state (activation, WIP, status) is never touched.

        YAML may specify `rhythm_hours` (preferred) or legacy
        `cadence_hours` per seed; default is weekly (168h). `instruction`
        is optional — without it the concern accumulates activation but
        never fires (it's a source for derived concerns)."""
        seeds = character_config.get('concerns') or []
        if not isinstance(seeds, list) or not self._agent_concerns_collection_id:
            return
        seen_slots: set = set()
        for idx, seed in enumerate(seeds):
            if not isinstance(seed, dict):
                continue
            text = str(seed.get('text', '') or '').strip()
            if not text:
                continue
            entity = str(seed.get('entity', 'User') or 'User')
            explicit = str(seed.get('name') or '').strip()
            if explicit:
                name = self._seed_concern_name(explicit)
                self._adopt_legacy_seed_slot(name, idx)
            else:
                name = self._seed_concern_name(idx)
            if name in seen_slots:
                logger.warning(
                    f"[{self.character_name}] duplicate seed slot {name!r} "
                    f"at index {idx}; entry skipped")
                continue
            seen_slots.add(name)
            reviewer = bool(seed.get('user_model_reviewer'))
            self_ext = bool(seed.get('self_extension'))
            wip_rev = bool(seed.get('wip_reviewer'))
            polled = bool(seed.get('polled'))
            domain = str(seed.get('domain') or '').strip()
            rhythm_h = seed.get('rhythm_hours')
            if rhythm_h is None:
                rhythm_h = seed.get('cadence_hours')   # legacy field
            if rhythm_h is None and seed.get('cadence_days') is not None:
                try:
                    rhythm_h = float(seed.get('cadence_days')) * 24.0
                except (TypeError, ValueError):
                    rhythm_h = None
            if name in self.resource_manager.named_notes:
                # Already seeded; preserve any edits — but sync the
                # designation flags so config can flag an existing seed
                # note (heat coupling / reflection target these properties).
                note = self.resource_manager.get_resource(
                    self.resource_manager.named_notes[name])
                if note:
                    props = note.setdefault('properties', {})
                    if explicit:
                        # Name-keyed seed: the YAML entry IS this seed's
                        # identity, so text, flags, domain, and rhythm all
                        # sync authoritatively (this also repairs notes
                        # adopted from a drifted index slot). Unnamed
                        # seeds keep the historical grow-only flag sync
                        # below — index pairing is too weak to trust for
                        # removals.
                        if str(props.get('content') or '').strip() != text:
                            props['content'] = text
                            logger.info(
                                f"[{self.character_name}] seed {name}: "
                                f"text synced from scenario YAML")
                            try:
                                with self._faiss_lock:
                                    self.resource_manager.resource_indexer.index_note(
                                        self.resource_manager.named_notes[name])
                            except Exception as e:
                                logger.warning(
                                    f"[{self.character_name}] seed {name}: "
                                    f"reindex after text sync failed: {e}")
                        for flag, val in (('user_model_reviewer', reviewer),
                                          ('self_extension', self_ext),
                                          ('wip_reviewer', wip_rev),
                                          ('polled', polled)):
                            if val:
                                props[flag] = True
                            elif props.get(flag):
                                props.pop(flag, None)
                                logger.info(
                                    f"[{self.character_name}] seed {name}: "
                                    f"stale {flag} flag cleared")
                        if domain:
                            props['domain'] = domain
                        elif props.get('domain'):
                            props.pop('domain', None)
                        if rhythm_h is not None:
                            snapped = _snap_rhythm_hours(rhythm_h)
                            if props.get('rhythm_hours') != snapped:
                                props['rhythm_hours'] = snapped
                    else:
                        if reviewer and not props.get('user_model_reviewer'):
                            props['user_model_reviewer'] = True
                        if self_ext and not props.get('self_extension'):
                            props['self_extension'] = True
                        if wip_rev and not props.get('wip_reviewer'):
                            props['wip_reviewer'] = True
                        if polled and not props.get('polled'):
                            props['polled'] = True
                        if domain and props.get('domain') != domain:
                            props['domain'] = domain
                    # Sync instruction from YAML: config is the source of
                    # truth for a seed's PROCEDURE; runtime state
                    # (activation, WIP, status) stays untouched. Without
                    # this, YAML instruction edits never reach an
                    # already-seeded concern (observed live 2026-07-12:
                    # the self-extension concern fired its original
                    # instruction, missing the inspect-first clause added
                    # to the YAML 2026-06-19). YAML-less instructions are
                    # left alone — sync never deletes.
                    yaml_instr = str(seed.get('instruction') or '').strip()
                    cur_instr = str(props.get('instruction') or '').strip()
                    if yaml_instr and yaml_instr != cur_instr:
                        props['instruction'] = yaml_instr
                        logger.info(
                            f"[{self.character_name}] seed {name}: "
                            f"instruction synced from scenario YAML")
                continue
            extra: Dict[str, Any] = {}
            if reviewer:
                extra['user_model_reviewer'] = True
            if self_ext:
                extra['self_extension'] = True
            if wip_rev:
                extra['wip_reviewer'] = True
            if polled:
                extra['polled'] = True
            if domain:
                extra['domain'] = domain
            self._add_agent_concern(
                text, entity=entity, provenance='asserted', seed=True,
                name=name, rhythm_hours=rhythm_h, rhythm_source='external',
                instruction=seed.get('instruction'),
                extra_properties=extra or None)

    # ------------------------------------------------------------------
    # Concern creation: shared note-create path + per-collection helpers.
    # ------------------------------------------------------------------

    def _find_similar_concern(self, text: str, collection_id: Optional[str],
                              threshold: float = _CONCERN_RECURRENCE_THRESHOLD
                              ) -> Optional[str]:
        """Find the top semantically-similar existing concern in
        `collection_id` whose similarity meets `threshold`. Returns the
        source note_id, or None. Excludes abandoned concerns. Caller
        decides what to do with active vs satisfied matches (per-class
        promote/bump logic differs)."""
        if not collection_id or not text:
            return None
        try:
            with self._faiss_lock:
                ok, results, _ = self.resource_manager.search_collection(
                    self.character_name, collection_id, text,
                    mode='semantic', limit=1, threshold=threshold)
            if not ok or not results:
                return None
            r = results[0] if isinstance(results[0], dict) else None
            if not r:
                return None
            meta = r.get('metadata') or {}
            note_id = meta.get('source_note_id')
            if not note_id:
                return None
            note = self.resource_manager.get_resource(note_id)
            if not note:
                return None
            status = (note.get('properties') or {}).get('status', 'active')
            if status == 'abandoned':
                return None
            return note_id
        except Exception as e:
            logger.warning(f"[{self.character_name}] _find_similar_concern failed: {e}")
            return None

    def _promote_existing_agent_concern(self, note_id: str) -> str:
        """Recurrence: revive a near-twin agent_concern rather than
        creating a duplicate. status: satisfied → active. Activation
        left as-is so existing pressure is preserved; the user's
        re-engagement is for the topic, not against the queue."""
        note = self.resource_manager.get_resource(note_id)
        if not note:
            return note_id
        props = note.setdefault('properties', {})
        if props.get('status') == 'satisfied':
            props['status'] = 'active'
        return note_id

    def _resolve_concern_by_text(
            self, text: str,
            shown: List[Tuple[str, str, float, Dict[str, Any]]],
            collection_id: Optional[str]
    ) -> Optional[str]:
        """Resolve a reflection-emitted concern text to a note id in
        `collection_id`. Exact (case-insensitive) match against the list
        the LLM was shown first; falls back to the recurrence-threshold
        semantic search for paraphrases. Returns None when nothing
        matches — caller skips rather than guessing."""
        needle = (text or '').strip().lower()
        if not needle:
            return None
        for nid, shown_text, _rank, _props in shown:
            if shown_text.strip().lower() == needle:
                return nid
        return self._find_similar_concern(text, collection_id)

    def _resolve_user_concern_by_text(
            self, text: str,
            shown: List[Tuple[str, str, float, Dict[str, Any]]]
    ) -> Optional[str]:
        """Resolve a reflection-emitted closure text to a user_concern
        note id (see _resolve_concern_by_text)."""
        return self._resolve_concern_by_text(
            text, shown, self._user_concerns_collection_id)

    @staticmethod
    def _is_one_shot_concern(props: Dict[str, Any]) -> bool:
        """Is this agent_concern a finite task (continuation spawn) rather
        than a standing concern? Seeds are never one-shot.

        The rhythm_source fallback below is LEGACY-ONLY. _add_agent_concern
        always stamps `category` (normalizing to 'durable'), so every
        concern created through it takes the `if category` branch; the
        fallback is reached only by notes predating that stamp. For those,
        the spawn paths were the only writers of 'urgency', which is what
        makes the inference sound.

        Keep it that way: reflection no longer solicits rhythm_source at
        all (dropped from the prompt 2026-08-13), so the spawn paths are
        again its only writers. If some future caller starts writing
        'urgency' on durable concerns, this fallback becomes wrong for any
        note that also lacks a category."""
        if props.get('seed'):
            return False
        category = props.get('category')
        if category:
            return category == 'one_shot'
        return (props.get('successor_of') is not None
                or props.get('rhythm_source') == 'urgency')

    def _satisfy_agent_concern(self, nid: str, via: str) -> bool:
        """Transition an agent_concern to 'satisfied' (never a seed, never
        a delete) and record the autonomy event. 'satisfied' — unlike
        'abandoned' — stays recallable and can revive through recurrence
        if the theme genuinely returns."""
        note = self.resource_manager.get_resource(nid)
        if not note:
            return False
        props = note.get('properties') or {}
        if props.get('seed') or props.get('status') != 'active':
            return False
        ok, err = self._set_concern_status(nid, 'satisfied')
        if not ok:
            logger.warning(
                f"[{self.character_name}] satisfy failed for {nid}: {err}")
            return False
        self._write_autonomy_event({
            'event': 'concern_satisfied',
            'concern_id': nid,
            'concern_text': str(props.get('content', '') or '')[:140],
            'via': via,
        })
        return True

    def _bump_existing_user_concern(self, note_id: str,
                                    context: Optional[str] = None) -> str:
        """Recurrence: bump strength on a near-twin user_concern rather
        than creating a duplicate. When the duplicate candidate carried a
        context, refresh the stored one (newest-wins) — recurrences are
        evidence, and the fresher reading is usually the better one."""
        note = self.resource_manager.get_resource(note_id)
        if not note:
            return note_id
        props = note.setdefault('properties', {})
        s = float(props.get('strength', 0.0) or 0.0)
        props['strength'] = min(1.0, s + _USER_CONCERN_BUMP_AMOUNT)
        props['last_bumped_at'] = datetime.now(timezone.utc).isoformat()
        if props.get('status') != 'active':
            props['status'] = 'active'
        if context and context.strip():
            self._set_user_concern_context(note, context)
        return note_id

    def _set_user_concern_context(self, note: Dict[str, Any],
                                  context: str) -> None:
        """Write a user_concern's context + timestamp, and keep the note's
        browser-visible description in sync (replaces the create_note
        boilerplate with something meaningful)."""
        context = context.strip()
        props = note.setdefault('properties', {})
        props['context'] = context
        props['context_updated_at'] = datetime.now(timezone.utc).isoformat()
        note['description'] = context[:140]

    def _update_user_concern_context(self, note_id: str,
                                     context: str) -> bool:
        """Reflection judged that an exchange materially developed an
        existing user_concern: rewrite its context (current-state, not
        changelog). Returns True on success."""
        note = self.resource_manager.get_resource(note_id)
        if not note:
            logger.info(
                f"[{self.character_name}] context update skipped: "
                f"{note_id} no longer exists")
            return False
        if not (context or '').strip():
            return False
        self._set_user_concern_context(note, context)
        return True

    def _user_concerns_for_evaluator(self) -> List[Dict[str, Any]]:
        """Top active user_concerns shaped for character_evaluator's
        _format_user_concerns_block: concern_label / concern_description /
        status (browser vocabulary via _USER_CONCERN_STATUS_MAP)."""
        out: List[Dict[str, Any]] = []
        for _nid, text, _strength, props in self._top_active_user_concerns():
            status = str((props or {}).get('status', 'active') or 'active')
            out.append({
                'concern_label': text,
                'concern_description': str((props or {}).get('context', '') or ''),
                'status': self._USER_CONCERN_STATUS_MAP.get(status, status),
            })
        return out

    @staticmethod
    def _clamp_optional(value: Any, lo: float, hi: float) -> Optional[float]:
        """Clamp a numeric value into [lo, hi]; pass None through."""
        if value is None:
            return None
        try:
            v = float(value)
        except (TypeError, ValueError):
            return None
        return max(lo, min(hi, v))

    @classmethod
    def _resolve_rhythm_hours(cls, properties: Dict[str, Any]) -> int:
        """Read rhythm_hours from an agent_concern note. Falls back to
        legacy `cadence_hours` (current data) and `cadence_days` (older
        migration). Always returns a value from the allowed bucket;
        defaults to weekly when nothing usable is on the note."""
        raw = properties.get('rhythm_hours')
        if raw is None:
            raw = properties.get('cadence_hours')
        if raw is None and properties.get('cadence_days') is not None:
            try:
                raw = float(properties['cadence_days']) * 24.0
            except (TypeError, ValueError):
                raw = None
        return _snap_rhythm_hours(raw)

    def _create_concern_note(self, text: str, name: str, entity: str,
                             properties: Dict[str, Any],
                             collection_id: str) -> Optional[str]:
        """Shared note creation path. create_note + mark_persistent +
        add_to_collection, all under _faiss_lock."""
        try:
            with self._faiss_lock:
                success, note_id, err, _ = self.resource_manager.create_note(
                    self.character_name, text, "text", "chat-loop",
                    entity or "", name or "", properties)
                if not success or not note_id:
                    logger.warning(
                        f"[{self.character_name}] concern create failed: {err}")
                    return None
                self.resource_manager.mark_persistent(note_id, self.character_name)
                ok, _, add_err = self.resource_manager.add_to_collection(
                    collection_id, note_id, self.character_name)
                if not ok:
                    logger.warning(
                        f"[{self.character_name}] concern add_to_collection failed: {add_err}")
                return note_id
        except Exception as e:
            logger.warning(f"[{self.character_name}] _create_concern_note failed: {e}")
            return None

    def _add_agent_concern(self, text: str, entity: str = 'User',
                           provenance: str = 'asserted', seed: bool = False,
                           name: str = '',
                           rhythm_hours: Optional[int] = None,
                           rhythm_source: str = 'default',
                           instruction: Optional[str] = None,
                           skip_recurrence: bool = False,
                           category: str = 'durable',
                           extra_properties: Optional[Dict[str, Any]] = None,
                           source_turn_seq: Optional[int] = None
                           ) -> Optional[str]:
        """Create an agent_concern. Activation starts at 0; per-tick
        growth is proportional to elapsed wall-clock / rhythm_hours.
        Fires when activation ≥ _AGENT_CONCERN_FIRE_THRESHOLD AND
        instruction is non-null. A non-seed concern without an instruction
        is refused (returns None). Seeds carry seed=True and may have no
        instruction; their activation still grows but they won't fire.

        skip_recurrence bypasses similarity merge — used by successor
        concerns. extra_properties merges into the note's properties
        (e.g. successor_of, successor_depth). source_turn_seq is the turn
        it comes from, which is shown when it runs (_turns_it_came_from)."""
        if not self._agent_concerns_collection_id:
            return None
        text = (text or "").strip()
        if not text:
            return None
        rhythm_hours = _snap_rhythm_hours(rhythm_hours)
        instruction = (str(instruction).strip() if instruction else '') or None
        if rhythm_source not in ('external', 'urgency', 'default', 'self'):
            rhythm_source = 'default'
        if category not in _CONCERN_CATEGORIES:
            category = 'durable'
        if provenance not in ('asserted', 'inferred'):
            provenance = 'asserted'
        if not seed and not skip_recurrence:
            existing = self._find_similar_concern(
                text, self._agent_concerns_collection_id)
            # Revive the match only if it has an instruction of its own.
            # Reviving one without would put a concern that cannot fire back
            # in a cap slot, past both checks below, and would drop the
            # instruction this call brought. Otherwise this is a new create.
            _ex = {}
            if existing:
                _ex = (self.resource_manager.get_resource(existing) or {}
                       ).get('properties') or {}
            # An ended personal concern is not revived either: its lifetime
            # is counted from its creation, so the sweep would close it at
            # once.
            if _ex.get('instruction') and not (
                    _ex.get('personal_thread') and _ex.get('status') != 'active'):
                return self._promote_existing_agent_concern(existing)
        # NO INSTRUCTION, NO CONCERN (2026-11-28, agreed with Jill). The fire
        # gate skips a concern without an instruction, so it can never fire,
        # and it holds a cap slot at activation 1.0 until someone closes it:
        # two did on 2026-11-28 while the cap refused three that could fire.
        # Seeds are exempt; they are not counted against the cap.
        if not seed and not instruction:
            self._write_autonomy_event({
                'event': 'concern_refused_no_instruction', 'text': text[:200]})
            logger.info(f"[{self.character_name}] agent_concern refused, "
                        f"no instruction: {text[:80]!r}")
            return None
        # THE CAP. Applies to concerns the agent chooses — reflection's and
        # a promoted candidate's. A yield's remainder (skip_recurrence) and
        # machine-scheduled work (system_spawned) are debts, not choices,
        # and pass. Refused creates are logged so the count is visible.
        if not seed and (extra_properties or {}).get('personal_thread'):
            n = self._active_personal_count()
            if n >= _PERSONAL_CONCERN_CAP:
                self._write_autonomy_event({
                    'event': 'concern_refused_cap', 'text': text[:200],
                    'personal': True, 'active_personal': n,
                    'cap': _PERSONAL_CONCERN_CAP})
                logger.info(f"[{self.character_name}] personal concern refused at cap "
                            f"({n}/{_PERSONAL_CONCERN_CAP}): {text[:80]!r}")
                return None
        elif (not seed and not skip_recurrence
                and not (extra_properties or {}).get('system_spawned')):
            n = self._active_nonseed_agent_count()
            if n >= _AGENT_CONCERN_POPULATION_CAP:
                self._write_autonomy_event({
                    'event': 'concern_refused_cap', 'text': text[:200],
                    'active_nonseed': n, 'cap': _AGENT_CONCERN_POPULATION_CAP,
                    **self._shadow_displacement_victims()})
                logger.info(f"[{self.character_name}] agent_concern refused at cap "
                            f"({n}/{_AGENT_CONCERN_POPULATION_CAP}): {text[:80]!r}")
                return None
        now_iso = datetime.now(timezone.utc).isoformat()
        properties: Dict[str, Any] = {
            "kind": "agent_concern",
            "status": "active",
            "entity": entity,
            "provenance": provenance,
            "seed": bool(seed),
            "instruction": instruction,
            "category": category,
            "rhythm_hours": rhythm_hours,
            "rhythm_source": rhythm_source,
            "activation": 0.0,
            "last_activation_update_at": now_iso,
            "last_fired_at": None,
        }
        if source_turn_seq:
            properties["source_turn_seq"] = source_turn_seq
        if extra_properties:
            properties.update(extra_properties)
        return self._create_concern_note(
            text, name, entity, properties,
            self._agent_concerns_collection_id)

    def _add_user_concern(self, text: str, entity: str = 'User',
                          name: str = '',
                          initial_strength: float = 1.0,
                          skip_recurrence: bool = False,
                          context: Optional[str] = None,
                          extra_properties: Optional[Dict[str, Any]] = None
                          ) -> Optional[str]:
        """Create a user_concern. Strength starts at initial_strength
        (1.0 default). Decays each user turn; bumped on similarity hit;
        pruned below threshold. Never fires. `text` is the stable short
        handle (dedup / ranking / closure matching key); `context` is the
        evolving meaning — evidence + what the user appears to want."""
        if not self._user_concerns_collection_id:
            return None
        text = (text or "").strip()
        if not text:
            return None
        if not skip_recurrence:
            existing = self._find_similar_concern(
                text, self._user_concerns_collection_id)
            if existing:
                return self._bump_existing_user_concern(existing, context=context)
        now_iso = datetime.now(timezone.utc).isoformat()
        s = max(0.0, min(1.0, float(initial_strength)))
        properties: Dict[str, Any] = {
            "kind": "user_concern",
            "status": "active",
            "entity": entity,
            "strength": s,
            "last_bumped_at": now_iso,
        }
        if context and context.strip():
            properties["context"] = context.strip()
            properties["context_updated_at"] = now_iso
        if extra_properties:
            properties.update(extra_properties)
        note_id = self._create_concern_note(
            text, name, entity, properties,
            self._user_concerns_collection_id)
        # Browser-visible description: the context beats create_note's
        # "Note artifact created by chat-loop" boilerplate.
        if note_id and properties.get("context"):
            note = self.resource_manager.get_resource(note_id)
            if note:
                note['description'] = properties["context"][:140]
        return note_id

    # ------------------------------------------------------------------
    # Per-tick / per-turn dynamics. Pure arithmetic — no LLM in these
    # paths. Called from _handle_tick (growth, fire-check) and
    # _process_user_turn (decay, bump). Cheap enough to run every
    # tick / every turn without throttling.
    # ------------------------------------------------------------------

    def _grow_agent_concerns_per_tick(self) -> None:
        """Apply elapsed-time growth to every active agent_concern.
        activation += growth_for_elapsed(rhythm_hours, Δhours). Caps
        at 1.0; updates last_activation_update_at."""
        if not self._agent_concerns_collection_id:
            return
        coll = self.resource_manager.get_resource(self._agent_concerns_collection_id)
        if not coll:
            return
        note_ids = (coll.get('properties') or {}).get('content', []) or []
        now = datetime.now(timezone.utc)
        for nid in note_ids:
            note = self.resource_manager.get_resource(nid)
            if not note:
                continue
            props = note.setdefault('properties', {})
            if props.get('status') != 'active':
                continue
            rhythm_h = self._resolve_rhythm_hours(props)
            last_str = (props.get('last_activation_update_at')
                        or props.get('created_at'))
            try:
                last = datetime.fromisoformat(str(last_str)) if last_str else now
                if last.tzinfo is None:
                    last = last.replace(tzinfo=timezone.utc)
            except (TypeError, ValueError):
                last = now
            elapsed_h = max(0.0, (now - last).total_seconds() / 3600.0)
            growth = _agent_concern_growth_for_elapsed(rhythm_h, elapsed_h)
            a = float(props.get('activation', 0.0) or 0.0)
            props['activation'] = min(1.0, a + growth)
            props['last_activation_update_at'] = now.isoformat()

    def _sweep_stale_agent_concerns(self) -> None:
        """Wall-clock staleness sweep for agent_concerns — the agent-side
        analog of the user-concern sweep below. Active non-seed concerns
        whose last activity (fire, bump, creation) is older than their
        category's _CONCERN_DEFAULT_LIFETIME_DAYS go active → 'satisfied'
        (recallable; revivable via recurrence if the theme returns).
        Seeds are never touched. Ends with the dead-concern cleanup pass
        (_delete_dead_agent_concerns): abandoned + satisfied one-shots
        past grace are tombstoned to the graveyard and deleted; satisfied
        durables are kept as the revival pool."""
        if not self._agent_concerns_collection_id:
            return
        coll = self.resource_manager.get_resource(self._agent_concerns_collection_id)
        if not coll:
            return
        note_ids = list((coll.get('properties') or {}).get('content', []) or [])
        now = datetime.now(timezone.utc)
        swept = 0
        for nid in note_ids:
            note = self.resource_manager.get_resource(nid)
            if not note:
                continue
            props = note.get('properties') or {}
            if props.get('status') != 'active' or props.get('seed'):
                continue
            category = props.get('category') or (
                'one_shot' if self._is_one_shot_concern(props) else 'durable')
            lifetime_days = _CONCERN_DEFAULT_LIFETIME_DAYS.get(
                category, _CONCERN_DEFAULT_LIFETIME_DAYS['durable'])
            # A never-fired concern must outlive its rhythm: a reflection-
            # derived one-shot can carry rhythm_hours=24 ("do it
            # tomorrow") against the 0.5-day one_shot lifetime — without
            # this floor it would be swept before its first fire.
            rhythm_h = float(props.get('rhythm_hours') or 0.0)
            lifetime_days = max(lifetime_days, 2.0 * rhythm_h / 24.0)
            if props.get('personal_thread'):
                # Counted from creation only, so a fire or a bump does not
                # extend it: it fires about twice and is then closed.
                # create_note writes created_at as local time without a
                # zone; astimezone() reads it that way. The helper below
                # reads it as UTC, which is hours off and would matter at
                # an 8-hour rhythm.
                lifetime_days = _PERSONAL_CONCERN_LIFETIME_RHYTHMS * rhythm_h / 24.0
                try:
                    latest = datetime.fromisoformat(str(props.get('created_at'))).astimezone()
                except (TypeError, ValueError) as e:
                    logger.warning(f"[{self.character_name}] unparseable created_at "
                                   f"on {nid} ({props.get('created_at')!r}): {e}")
                    continue
            else:
                latest = self._latest_props_timestamp(
                    nid, props, 'last_fired_at', 'last_bumped_at', 'created_at')
            if latest is None:
                continue
            if (now - latest) >= timedelta(days=lifetime_days):
                if self._satisfy_agent_concern(nid, via='stale_sweep'):
                    swept += 1
        if swept:
            logger.info(
                f"[{self.character_name}] stale sweep satisfied {swept} "
                f"agent concern(s)")
        self._delete_dead_agent_concerns()

    def _latest_props_timestamp(self, nid: str, props: Dict[str, Any],
                                *keys: str) -> Optional[datetime]:
        """Latest parseable UTC timestamp among props[key] for the given
        keys; None if none parse."""
        latest: Optional[datetime] = None
        for key in keys:
            raw = props.get(key)
            if not raw:
                continue
            try:
                ts = datetime.fromisoformat(str(raw))
                if ts.tzinfo is None:
                    ts = ts.replace(tzinfo=timezone.utc)
            except (TypeError, ValueError) as e:
                logger.warning(
                    f"[{self.character_name}] unparseable {key} "
                    f"on {nid} ({raw!r}): {e}")
                continue
            if latest is None or ts > latest:
                latest = ts
        return latest

    def _dead_concern_disposition(self, props: Dict[str, Any]
                                  ) -> Optional[str]:
        """Deletion reason for a permanently non-functional agent_concern,
        or None to keep. Abandoned concerns are invisible to similarity
        search and can never fire or revive. Satisfied one-shots must not
        revive — their instruction is a snapshot of a finished intention
        (the un-building hazard). Satisfied durables are KEPT: they are
        the recurrence-revival pool. Seeds are never touched."""
        if props.get('seed'):
            return None
        status = props.get('status')
        if status == 'abandoned':
            return 'abandoned'
        if status == 'satisfied' and self._is_one_shot_concern(props):
            return 'completed_one_shot'
        if status == 'satisfied' and props.get('personal_thread'):
            return 'ended_personal'
        return None

    def _delete_dead_agent_concerns(self, dry_run: bool = False,
                                    grace_days: Optional[float] = None
                                    ) -> List[Tuple[str, str, str]]:
        """Tombstone-then-delete dead agent_concerns past the grace
        period. Each note is appended verbatim to
        <memory>/concerns_graveyard.jsonl BEFORE deletion — an unwritable
        graveyard blocks the delete. Grace anchor: status_changed_at when
        present (stamped by _set_concern_status), else last activity;
        notes with no parseable timestamp are kept and logged. Returns
        (note_id, reason, text) per deletion; dry_run collects the list
        without touching anything (the supervised batch runner's
        preview). autonomy.jsonl gets a concern_deleted event per real
        deletion, so history survives the note.

        `grace_days` overrides the default. Startup passes 0: a dead
        concern is kept for the session it died in and discarded at the
        next boot, so the collection a person opens in the resource
        browser holds only concerns that can still do something."""
        if not self._agent_concerns_collection_id:
            return []
        coll = self.resource_manager.get_resource(
            self._agent_concerns_collection_id)
        if not coll:
            return []
        note_ids = list((coll.get('properties') or {}).get('content', []) or [])
        now = datetime.now(timezone.utc)
        out: List[Tuple[str, str, str]] = []
        for nid in note_ids:
            note = self.resource_manager.get_resource(nid)
            if not note:
                continue
            props = note.get('properties') or {}
            reason = self._dead_concern_disposition(props)
            if not reason:
                continue
            anchor = self._latest_props_timestamp(
                nid, props, 'status_changed_at', 'last_fired_at',
                'last_bumped_at', 'created_at')
            if anchor is None:
                logger.warning(
                    f"[{self.character_name}] dead concern {nid} has no "
                    f"parseable timestamp — kept (cannot age)")
                continue
            grace = (_DEAD_CONCERN_GRACE_DAYS if grace_days is None
                     else grace_days)
            if (now - anchor) < timedelta(days=grace):
                continue
            text = str(props.get('content', '') or '')
            if not dry_run:
                gy = self._memory_dir() / 'concerns_graveyard.jsonl'
                try:
                    gy.parent.mkdir(parents=True, exist_ok=True)
                    with open(gy, 'a', encoding='utf-8') as f:
                        f.write(json.dumps(
                            {'deleted_at': now.isoformat(), 'note_id': nid,
                             'reason': reason, 'note': note},
                            ensure_ascii=False, default=str) + '\n')
                except OSError as e:
                    logger.warning(
                        f"[{self.character_name}] graveyard append failed "
                        f"for {nid} — delete skipped: {e}")
                    continue
                ok, err = self.resource_manager.delete_resource(nid)
                if not ok:
                    logger.warning(
                        f"[{self.character_name}] dead-concern delete "
                        f"failed for {nid}: {err}")
                    continue
                self._write_autonomy_event({
                    'event': 'concern_deleted',
                    'concern_id': nid,
                    'concern_text': text[:140],
                    'via': reason,
                })
            out.append((nid, reason, text))
        if out and not dry_run:
            logger.info(
                f"[{self.character_name}] graveyarded + deleted {len(out)} "
                f"dead agent concern(s)")
        return out

    def _decay_user_concerns_per_turn(self) -> None:
        """Apply per-turn strength decay to active user_concerns. Hard-
        deletes any concern that falls below the prune threshold (a
        topic the user hasn't engaged with for ~18 turns at default
        rates). Also wall-clock obsoleting: concerns whose last bump
        (fallback: creation) is older than _USER_CONCERN_STALE_DAYS are
        swept active → satisfied instead of decayed — turn-based decay
        can't age concerns between sessions, this can. Swept concerns
        stay recallable and reopen via reflection recurrence if the
        theme genuinely returns."""
        if not self._user_concerns_collection_id:
            return
        coll = self.resource_manager.get_resource(self._user_concerns_collection_id)
        if not coll:
            return
        note_ids = list((coll.get('properties') or {}).get('content', []) or [])
        now = datetime.now(timezone.utc)
        pruned: List[str] = []
        swept: List[str] = []
        for nid in note_ids:
            note = self.resource_manager.get_resource(nid)
            if not note:
                continue
            props = note.setdefault('properties', {})
            if props.get('status') != 'active':
                continue
            anchor_str = props.get('last_bumped_at') or props.get('created_at')
            if anchor_str:
                try:
                    anchor = datetime.fromisoformat(str(anchor_str))
                    if anchor.tzinfo is None:
                        anchor = anchor.replace(tzinfo=timezone.utc)
                    if (now - anchor).days >= _USER_CONCERN_STALE_DAYS:
                        props['status'] = 'satisfied'
                        swept.append(nid)
                        continue
                except (TypeError, ValueError) as e:
                    logger.warning(
                        f"[{self.character_name}] unparseable bump/create "
                        f"timestamp on {nid} ({anchor_str!r}): {e}")
            s = float(props.get('strength', 1.0) or 0.0)
            s = max(0.0, s - _USER_CONCERN_DECAY_PER_TURN)
            props['strength'] = s
            if s < _USER_CONCERN_PRUNE_THRESHOLD:
                ok, err = self.resource_manager.delete_resource(nid)
                if ok:
                    pruned.append(nid)
                else:
                    logger.warning(
                        f"[{self.character_name}] user_concern prune failed for "
                        f"{nid}: {err}")
        if swept:
            logger.info(
                f"[{self.character_name}] swept {len(swept)} stale "
                f"user_concern(s) to satisfied (unbumped "
                f">{_USER_CONCERN_STALE_DAYS}d)")
        if pruned:
            logger.info(
                f"[{self.character_name}] pruned {len(pruned)} user_concern(s) "
                f"below strength threshold")

    def _bump_user_concerns_on_input(self, text: str) -> None:
        """Semantic-search user_concerns for input similarity; bump
        strength on the top few hits above threshold. Cheap (one FAISS
        query) and called once per user-turn entry. Bumps are capped at
        _USER_CONCERN_BUMP_MAX_PER_TURN (results arrive ranked, so the
        best matches win) — uncapped, one topical turn sustained every
        concern in its neighborhood and decay never pruned anything."""
        if not self._user_concerns_collection_id or not text:
            return
        try:
            with self._faiss_lock:
                ok, results, _ = self.resource_manager.search_collection(
                    self.character_name, self._user_concerns_collection_id,
                    text, mode='semantic',
                    limit=_USER_CONCERN_PROMPT_BUDGET * 2,
                    threshold=_USER_CONCERN_BUMP_THRESHOLD)
            if not ok or not results:
                return
            now_iso = datetime.now(timezone.utc).isoformat()
            bumped = 0
            crossed_high = False
            for r in results:
                if bumped >= _USER_CONCERN_BUMP_MAX_PER_TURN:
                    break
                if not isinstance(r, dict):
                    continue
                meta = r.get('metadata') or {}
                nid = meta.get('source_note_id')
                if not nid:
                    continue
                note = self.resource_manager.get_resource(nid)
                if not note:
                    continue
                props = note.setdefault('properties', {})
                if props.get('status') != 'active':
                    continue
                s = float(props.get('strength', 0.0) or 0.0)
                new_s = min(1.0, s + _USER_CONCERN_BUMP_AMOUNT)
                props['strength'] = new_s
                props['last_bumped_at'] = now_iso
                if s < _USER_CONCERN_HIGH_STRENGTH <= new_s:
                    crossed_high = True
                bumped += 1
            if crossed_high:
                self._bump_user_model_reviewer(now_iso)
        except Exception as e:
            logger.warning(
                f"[{self.character_name}] _bump_user_concerns_on_input failed: {e}")

    def _bump_user_model_reviewer(self, now_iso: str) -> None:
        """A user_concern just crossed _USER_CONCERN_HIGH_STRENGTH:
        evidence-bump the agent_concern(s) carrying the
        user_model_reviewer property (designated on the YAML seed) so
        the periodic review of the user model fires ahead of its rhythm
        while the heat is current. The reviewer's instruction still
        judges at fire time whether anything warrants action."""
        if not self._agent_concerns_collection_id:
            return
        coll = self.resource_manager.get_resource(self._agent_concerns_collection_id)
        if not coll:
            return
        for nid in (coll.get('properties') or {}).get('content', []) or []:
            note = self.resource_manager.get_resource(nid)
            if not note:
                continue
            props = note.setdefault('properties', {})
            if props.get('status') != 'active' or not props.get('user_model_reviewer'):
                continue
            self._apply_agent_concern_evidence_bump(props, now_iso)
            logger.info(
                f"[{self.character_name}] user_concern crossed "
                f"{_USER_CONCERN_HIGH_STRENGTH} strength; bumped reviewer "
                f"{nid} to activation={props['activation']:.2f}")

    def _self_extension_concern_id(self) -> Optional[str]:
        """Note id of the active agent_concern flagged self_extension
        (the propose-new-tools seed), or None. Reflection records gaps
        onto it; _handle_tick tags its fires as capability_proposal."""
        for nid, note, _a in self._iter_active_agent_concerns():
            if (note.get('properties') or {}).get('self_extension'):
                return nid
        return None

    def _record_capability_gap(self, gap: str) -> None:
        """Reflection noticed {character} lacked a tool this turn. Append
        the gap to the self-extension concern's WIP (so it rides into the
        fire frame) and evidence-bump its activation (so recurring gaps
        fire ahead of the weekly rhythm). No-op if the seed is absent.
        Repetition in WIP is informative — it's the recurrence signal the
        fire instruction looks for — so gaps are not deduped at capture."""
        gap = (gap or '').strip()
        if not gap:
            return
        nid = self._self_extension_concern_id()
        if not nid:
            logger.debug(
                f"[{self.character_name}] capability gap noted but no "
                f"self_extension concern present; dropping: {gap[:80]!r}")
            return
        note = self.resource_manager.get_resource(nid)
        if not note:
            return
        props = note.setdefault('properties', {})
        now_iso = datetime.now(timezone.utc).isoformat()
        day = now_iso[:10]
        entry = f"GAP NOTED ({day}): {gap}"
        prev_wip = str(props.get('wip', '') or '').strip()
        new_wip = (prev_wip + "\n" + entry).strip() if prev_wip else entry
        # Cap to the same budget as post-fire WIP; keep the most-recent
        # tail when over budget (recent gaps matter most).
        if len(new_wip) > _CONCERN_WIP_MAX_CHARS:
            new_wip = new_wip[-_CONCERN_WIP_MAX_CHARS:]
        props['wip'] = new_wip
        props['wip_updated_at'] = now_iso
        self._apply_agent_concern_evidence_bump(props, now_iso)
        self._write_autonomy_event({
            'event': 'capability_gap',
            'concern_id': nid,
            'gap': gap,
            'activation': round(float(props.get('activation', 0.0) or 0.0), 3),
        })
        logger.info(
            f"[{self.character_name}] capability gap recorded → "
            f"self_extension concern {nid} activation="
            f"{props['activation']:.2f}: {gap[:80]!r}")

    @staticmethod
    def _apply_agent_concern_evidence_bump(props: Dict[str, Any],
                                           now_iso: str) -> None:
        """Apply one evidence bump to an active agent_concern's props:
        raise activation, stamp last_bumped_at, and clear any cached
        triage 'defer' verdict — new evidence reopens the fire/defer
        question."""
        a = float(props.get('activation', 0.0) or 0.0)
        props['activation'] = min(1.0, a + _AGENT_CONCERN_BUMP_AMOUNT)
        props['last_bumped_at'] = now_iso
        for stale in ('triage_verdict', 'triage_at', 'triage_reason',
                      'triage_defers'):
            props.pop(stale, None)

    def _bump_agent_concerns_on_input(self, text: str) -> None:
        """Semantic-search agent_concerns for input similarity; bump
        activation on each hit above threshold. Evidence-driven analog
        of the wall-clock growth in _grow_agent_concerns_per_tick: input
        touching a concern's domain pulls it toward firing ahead of its
        rhythm. Clears any cached triage 'defer' verdict on bumped
        concerns — new evidence reopens the fire/defer question. Called
        once per non-autonomous turn, next to the user_concern bump."""
        if not self._agent_concerns_collection_id or not text:
            return
        try:
            with self._faiss_lock:
                ok, results, _ = self.resource_manager.search_collection(
                    self.character_name, self._agent_concerns_collection_id,
                    text, mode='semantic',
                    limit=_AGENT_CONCERN_PROMPT_BUDGET * 2,
                    threshold=_AGENT_CONCERN_BUMP_THRESHOLD)
            if not ok or not results:
                return
            now_iso = datetime.now(timezone.utc).isoformat()
            for r in results:
                if not isinstance(r, dict):
                    continue
                meta = r.get('metadata') or {}
                nid = meta.get('source_note_id')
                if not nid:
                    continue
                note = self.resource_manager.get_resource(nid)
                if not note:
                    continue
                props = note.setdefault('properties', {})
                if props.get('status') != 'active':
                    continue
                # A polled concern's material arrives from a source it
                # checks on a clock, so talking about the topic is not
                # evidence that anything new is there — Hugging Face does
                # not publish a paper because we discussed papers. Bumping
                # one anyway closes a loop: the conversation fires the
                # concern, the concern surfaces whatever best matches the
                # conversation, which is the thing already being discussed.
                # Observed 2026-08-17: hf-papers bumped 89 seconds before a
                # fire that re-sent a paper from earlier the same day, on a
                # concern whose rhythm is 24h and which had been firing at
                # 3-hour gaps. Distinct from concerns whose evidence IS the
                # conversation — the user-model reviewer's heat coupling and
                # the capability-gap recurrence signal both depend on this
                # bump and must keep it.
                if props.get('polled'):
                    logger.debug(
                        f"[{self.character_name}] {nid} matched input but is "
                        f"polled; not bumping")
                    continue
                self._apply_agent_concern_evidence_bump(props, now_iso)
        except Exception as e:
            logger.warning(
                f"[{self.character_name}] _bump_agent_concerns_on_input failed: {e}")

    def _service_agent_concern(self, note_id: str, exit_reason: str) -> None:
        """Decrement activation on service. Called after autonomous fire
        completes. exit_reason determines decrement size:
          'respond'   → full service (ReAct ran to completion)
          'yield'     → full service (intentional boundary; the successor
                        concern carries the remainder — the parent should
                        not re-fire the same work on top of it)
          'max_iters' → partial (work continued via successor concern)
          others      → no decrement (fire didn't really happen)
        Activation floors at 0; last_fired_at recorded so we have a
        fire history independent of the activation curve."""
        note = self.resource_manager.get_resource(note_id)
        if not note:
            return
        props = note.setdefault('properties', {})
        if exit_reason in ('respond', 'yield'):
            decrement = _AGENT_CONCERN_SERVICE_FULL
        elif exit_reason == 'max_iters':
            decrement = _AGENT_CONCERN_SERVICE_PARTIAL
        else:
            decrement = 0.0
        if decrement > 0:
            a = float(props.get('activation', 0.0) or 0.0)
            props['activation'] = max(0.0, a - decrement)
        props['last_fired_at'] = datetime.now(timezone.utc).isoformat()
        # One-shot concerns (continuation spawns) are finite tasks: a loop
        # that ran to completion IS the completion — without this they
        # regrow activation and re-fire the same finished instruction
        # forever (observed live 2026-07-17: two-day-old yield spawns
        # still firing). yield/max_iters exits stay active here; the
        # successor path decides their fate.
        if exit_reason == 'respond' and self._is_one_shot_concern(props):
            self._satisfy_agent_concern(note_id, via='completed')

    # ------------------------------------------------------------------
    # Fire-outcome capture (phase 1: capture only) — pending registry +
    # outcome records (docs/fire-outcome-capture.md). Signed per-ledger
    # outcomes for autonomous fires, judged from the cheapest reliable
    # evidence: the user's subsequent turns, via reflection stage 6.
    # Everything here is instrumentation — failure-tolerant, never
    # allowed to disrupt the turn loop.
    # ------------------------------------------------------------------

    def _pending_fire_outcomes_path(self) -> 'Path':
        """Path to <memory>/pending_fire_outcomes.json — the registry of
        autonomous fires awaiting outcome judgment. Full-rewrite file, so
        writes go through atomic_write_json (crash mid-write can't leave
        a truncated registry)."""
        return self._memory_dir() / 'pending_fire_outcomes.json'

    def _load_pending_fire_outcomes(self) -> List[Dict[str, Any]]:
        """Read the pending registry. Missing or corrupt file → [] —
        losing pending records costs one outcome datum, not a turn."""
        path = self._pending_fire_outcomes_path()
        try:
            if not path.exists():
                return []
            data = json.loads(path.read_text(encoding='utf-8'))
            if isinstance(data, list):
                return [r for r in data if isinstance(r, dict)]
        except Exception as e:
            logger.warning(
                f"[{self.character_name}] pending_fire_outcomes read failed: {e}")
        return []

    def _save_pending_fire_outcomes(self, records: List[Dict[str, Any]]) -> None:
        """Atomically rewrite the pending registry."""
        try:
            path = self._pending_fire_outcomes_path()
            path.parent.mkdir(parents=True, exist_ok=True)
            atomic_write_json(path, records)
        except Exception as e:
            logger.warning(
                f"[{self.character_name}] pending_fire_outcomes write failed: {e}")

    def _register_fire_outcome(self, fire_id: str, concern_id: str,
                               exit_reason: str, reply: str,
                               intentionally_silent: bool) -> None:
        """Register a completed autonomous fire for outcome judgment.
        Called after reply publication. A silent fire never enters the
        registry: its downstream outcome is structurally unobservable
        (nothing user-visible to react to — a different fact than
        'observed and neutral'), so it resolves immediately with the
        process fields only."""
        try:
            note = self.resource_manager.get_resource(concern_id) or {}
            props = note.get('properties') or {}
            concern_text = str(
                props.get('content', '') or note.get('text', '') or '').strip()
            now_iso = datetime.now(timezone.utc).isoformat()
            if intentionally_silent:
                self._write_autonomy_event({
                    'event': 'fire_outcome',
                    'fire_id': fire_id,
                    'concern_id': concern_id,
                    'concern_text': concern_text,
                    'exit_reason': exit_reason,
                    'outcome': 'unobservable',
                    'valence': None,
                    'user_impact': None,
                    'evidence': None,
                    'latency_turns': 0,
                    'observed_at': now_iso,
                })
                return
            records = self._load_pending_fire_outcomes()
            records.append({
                'fire_id': fire_id,
                'concern_id': concern_id,
                'concern_text': concern_text,
                'fired_at': now_iso,
                'exit_reason': exit_reason,
                'reply_digest': (reply or '')[:_FIRE_OUTCOME_DIGEST_CHARS],
                'intentionally_silent': False,
                'user_turns_since': 0,
            })
            self._save_pending_fire_outcomes(records)
        except Exception as e:
            logger.warning(
                f"[{self.character_name}] fire-outcome registration failed "
                f"for {fire_id}: {e}")

    def _age_pending_fire_outcomes(self) -> None:
        """Per-user-turn aging of the pending registry: each user turn
        widens the reaction window. Records past the turn cap or the
        wall-clock cap resolve to 'unobserved' (valence null — consumers
        weight these down, not zero-code them as neutral) and leave the
        registry. Called once per non-autonomous turn, next to the
        user_concern decay."""
        try:
            records = self._load_pending_fire_outcomes()
            if not records:
                return
            now = datetime.now(timezone.utc)
            keep: List[Dict[str, Any]] = []
            for rec in records:
                rec['user_turns_since'] = int(rec.get('user_turns_since', 0) or 0) + 1
                expired = rec['user_turns_since'] >= _FIRE_OUTCOME_EXPIRY_TURNS
                if not expired:
                    try:
                        fired_at = datetime.fromisoformat(str(rec.get('fired_at')))
                        if fired_at.tzinfo is None:
                            fired_at = fired_at.replace(tzinfo=timezone.utc)
                        expired = (now - fired_at) > timedelta(
                            days=_FIRE_OUTCOME_EXPIRY_DAYS)
                    except (TypeError, ValueError):
                        # Unparseable fired_at can never wall-clock expire;
                        # expire now rather than let it pend forever.
                        expired = True
                if expired:
                    self._write_autonomy_event({
                        'event': 'fire_outcome',
                        'fire_id': rec.get('fire_id'),
                        'concern_id': rec.get('concern_id'),
                        'concern_text': rec.get('concern_text'),
                        'exit_reason': rec.get('exit_reason'),
                        'outcome': 'unobserved',
                        'valence': None,
                        'user_impact': None,
                        'evidence': None,
                        'latency_turns': rec['user_turns_since'],
                        'observed_at': now.isoformat(),
                    })
                else:
                    keep.append(rec)
            self._save_pending_fire_outcomes(keep)
        except Exception as e:
            logger.warning(
                f"[{self.character_name}] fire-outcome aging failed: {e}")

    def _take_unsurfaced_pending_fires(self) -> List[Dict[str, Any]]:
        """Select pending fires not yet surfaced in a user-turn prompt,
        mark them surfaced, and return them (registry order = oldest
        first, capped at _FIRE_DIGEST_MAX_ITEMS). One digest appearance
        per fire — enough to invite a reaction without nagging every
        turn. Called once per non-autonomous turn, after aging, so
        user_turns_since is current."""
        try:
            records = self._load_pending_fire_outcomes()
            if not records:
                return []
            picked: List[Dict[str, Any]] = []
            for rec in records:
                if len(picked) >= _FIRE_DIGEST_MAX_ITEMS:
                    break
                if not rec.get('surfaced'):
                    rec['surfaced'] = True
                    picked.append(rec)
            if picked:
                self._save_pending_fire_outcomes(records)
            return picked
        except Exception as e:
            logger.warning(
                f"[{self.character_name}] pending-fire surfacing failed: {e}")
            return []

    def _apply_fire_outcome_judgments(self, raw: Any,
                                      pending: List[Dict[str, Any]]
                                      ) -> List[str]:
        """Validate reflection stage-6 judgments against the pending
        records the LLM was shown; write one fire_outcome event per
        accepted judgment and drop those records from the registry.
        Conservative, mirroring the one-patch ethos: unknown fire_ids,
        bad outcome values, and entries beyond the per-reflection cap
        are skipped — they stay pending and age out naturally. Returns
        the resolved fire_ids."""
        if not isinstance(raw, list) or not pending:
            return []

        def _clamp(v: Any) -> Optional[float]:
            try:
                return max(-1.0, min(1.0, float(v)))
            except (TypeError, ValueError):
                return None

        by_id = {str(r.get('fire_id')): r for r in pending if r.get('fire_id')}
        resolved: List[str] = []
        now_iso = datetime.now(timezone.utc).isoformat()
        for item in raw:
            if len(resolved) >= _FIRE_OUTCOME_MAX_PER_REFLECTION:
                break
            if not isinstance(item, dict):
                continue
            fid = str(item.get('fire_id', '') or '').strip()
            rec = by_id.get(fid)
            if rec is None or fid in resolved:
                continue
            outcome = str(item.get('outcome', '') or '').strip().lower()
            if outcome not in _FIRE_OUTCOME_JUDGED:
                continue
            evidence = str(item.get('evidence', '') or '').strip()
            self._write_autonomy_event({
                'event': 'fire_outcome',
                'fire_id': fid,
                'concern_id': rec.get('concern_id'),
                'concern_text': rec.get('concern_text'),
                'exit_reason': rec.get('exit_reason'),
                'outcome': outcome,
                'valence': _clamp(item.get('valence')),
                'user_impact': _clamp(item.get('user_impact')),
                'evidence': evidence[:_FIRE_OUTCOME_EVIDENCE_CHARS] or None,
                'latency_turns': int(rec.get('user_turns_since', 0) or 0),
                'observed_at': now_iso,
            })
            resolved.append(fid)
        if resolved:
            # Reload before rewriting: aging on the inbox thread may have
            # expired records while reflection ran on the post-turn
            # executor — filtering the fresh registry can't resurrect them.
            current = self._load_pending_fire_outcomes()
            gone = set(resolved)
            self._save_pending_fire_outcomes(
                [r for r in current if str(r.get('fire_id')) not in gone])
            logger.info(
                f"[{self.character_name}] fire outcomes judged: "
                f"{len(resolved)} record(s) resolved")
        return resolved

    # ------------------------------------------------------------------
    # Surfacing helpers — top-K iteration over each collection for
    # prompt rendering and resource_browser queries.
    # ------------------------------------------------------------------

    def _iter_active_agent_concerns(self) -> List[Tuple[str, Dict[str, Any], float]]:
        """Iterate active agent_concerns: (note_id, note, activation)."""
        if not self._agent_concerns_collection_id:
            return []
        coll = self.resource_manager.get_resource(self._agent_concerns_collection_id)
        if not coll:
            return []
        out: List[Tuple[str, Dict[str, Any], float]] = []
        for nid in (coll.get('properties') or {}).get('content', []) or []:
            note = self.resource_manager.get_resource(nid)
            if not note:
                continue
            props = note.get('properties') or {}
            if props.get('status') != 'active':
                continue
            a = float(props.get('activation', 0.0) or 0.0)
            out.append((nid, note, a))
        return out

    def _iter_active_user_concerns(self) -> List[Tuple[str, Dict[str, Any], float]]:
        """Iterate active user_concerns: (note_id, note, strength)."""
        if not self._user_concerns_collection_id:
            return []
        coll = self.resource_manager.get_resource(self._user_concerns_collection_id)
        if not coll:
            return []
        out: List[Tuple[str, Dict[str, Any], float]] = []
        for nid in (coll.get('properties') or {}).get('content', []) or []:
            note = self.resource_manager.get_resource(nid)
            if not note:
                continue
            props = note.get('properties') or {}
            if props.get('status') != 'active':
                continue
            s = float(props.get('strength', 0.0) or 0.0)
            out.append((nid, note, s))
        return out

    def _top_active_agent_concerns(self, n: int = _AGENT_CONCERN_PROMPT_BUDGET,
                                   fire_capable: bool = False
                                   ) -> List[Tuple[str, str, float, Dict[str, Any]]]:
        """Top-n agent_concerns by activation, descending. Tuple:
        (note_id, text, activation, props). `fire_capable` keeps only
        concerns that carry an instruction: the prompt's ranked rows
        (2026-09-15, Jill: a concern without an instruction is a lens,
        not queued work, and never leaves 1.00 once it gets there, so
        ranking the two kinds together filled the rows with the lenses).
        Reflection reads the unfiltered list; seeds are its sources."""
        active = self._iter_active_agent_concerns()
        if fire_capable:
            active = [t for t in active
                      if (t[1].get('properties') or {}).get('instruction')]
        active.sort(key=lambda t: t[2], reverse=True)
        out: List[Tuple[str, str, float, Dict[str, Any]]] = []
        for nid, note, a in active[:max(0, n)]:
            props = note.get('properties') or {}
            text = str(props.get('content', '') or note.get('text', '') or '').strip()
            if not text:
                continue
            out.append((nid, text, a, props))
        return out

    def _active_nonseed_agent_count(self) -> int:
        """Active concerns counted against _AGENT_CONCERN_POPULATION_CAP:
        not seeds, and not personal concerns, which have their own cap."""
        return sum(1 for _nid, note, _a in self._iter_active_agent_concerns()
                   if not (note.get('properties') or {}).get('seed')
                   and not (note.get('properties') or {}).get('personal_thread'))

    def _active_personal_count(self) -> int:
        return sum(1 for _nid, note, _a in self._iter_active_agent_concerns()
                   if (note.get('properties') or {}).get('personal_thread'))

    def _shadow_displacement_victims(self) -> Dict[str, Any]:
        """Which active concern each displacement rule would retire to make
        room at the cap. Shadow (2026-09-12, agreed with Jill): computed and
        written on the refusal event, nothing retired, so the two rules can
        be compared on real refusals before either is built. Eligible: active,
        not a seed, not a one-shot, not system_spawned.
        `last_fired`: a concern that has never fired, oldest created first;
        else the oldest last_fired_at. Bumps are ignored on purpose: input
        similarity bumps every concern within the hour, so they do not
        separate.
        `triage`: the highest share of reset and defer verdicts among the
        concern's triage events of the last seven days, at least three
        events; None when no concern qualifies."""
        from utils.file_utils import read_jsonl
        eligible: List[Tuple[str, Dict[str, Any]]] = []
        for nid, note, _a in self._iter_active_agent_concerns():
            p = note.get('properties') or {}
            if (p.get('seed') or p.get('system_spawned') or p.get('personal_thread')
                    or self._is_one_shot_concern(p)):
                continue
            p = {'content': note.get('text', ''), **p}
            eligible.append((nid, p))
        out: Dict[str, Any] = {'would_displace_last_fired': None,
                               'would_displace_triage': None}
        if not eligible:
            return out
        never = [(nid, p) for nid, p in eligible if not p.get('last_fired_at')]
        if never:
            nid, p = min(never, key=lambda t: str(t[1].get('created_at') or ''))
        else:
            nid, p = min(eligible, key=lambda t: str(t[1].get('last_fired_at') or ''))
        out['would_displace_last_fired'] = nid
        out['would_displace_last_fired_text'] = str(p.get('content') or '')[:80]
        since = (datetime.now(timezone.utc) - timedelta(days=7)).isoformat()
        counts = {nid: [0, 0] for nid, _p in eligible}      # [reset + defer, total]
        for e in read_jsonl(self._autonomy_log_path()):
            cid = e.get('concern_id')
            if e.get('event') != 'triage' or cid not in counts \
                    or str(e.get('ts') or '') < since:
                continue
            counts[cid][1] += 1
            if e.get('verdict') in ('reset', 'defer'):
                counts[cid][0] += 1
        scored = [(c[0] / c[1], c[1], cid) for cid, c in counts.items() if c[1] >= 3]
        if scored:
            share, _total, cid = max(scored)
            out['would_displace_triage'] = cid
            out['would_displace_triage_text'] = str(dict(eligible)[cid].get('content') or '')[:80]
            out['would_displace_triage_share'] = round(share, 2)
        return out

    # ---- expectations (shadow) ------------------------------------------
    #
    # An expectation is the last line of the note the system already
    # writes: `EXPECT: <one sentence>` at the end of an agent concern's WIP
    # (written after a fire) or a user concern's context (written by
    # reflection). No new field, no new call. It is read only while fresh:
    # within rhythm_hours for an agent concern, a week for a user concern.

    @staticmethod
    def expect_text(body: Any) -> Optional[str]:
        """The expectation a WIP or context body ends with, or None. Pure."""
        if not isinstance(body, str) or not body.strip():
            return None
        last = body.strip().splitlines()[-1].strip()
        if not last.upper().startswith('EXPECT:'):
            return None
        return last[len('EXPECT:'):].strip() or None

    @staticmethod
    def parse_check_line(text: str) -> Tuple[str, Optional[Dict[str, str]]]:
        """Split a `CHECK: verdict; direction; evidence` line out of a WIP
        rewrite. Returns (text without that line, the parsed check or None).
        A CHECK line that does not parse is still removed, so the stored
        WIP never carries it; the caller logs the drop. Pure."""
        lines = (text or '').splitlines()
        kept, check = [], None
        for line in lines:
            if not line.strip().upper().startswith('CHECK:'):
                kept.append(line)
                continue
            parts = [x.strip() for x in line.strip()[len('CHECK:'):].split(';', 2)]
            if len(parts) == 3 and parts[0].lower() in ('held', 'violated', 'unclear') \
                    and parts[1].lower() in ('aversive', 'appetitive', 'neutral'):
                check = {'verdict': parts[0].lower(), 'direction': parts[1].lower(),
                         'evidence': parts[2]}
            else:
                check = {'malformed': line.strip()}
        return '\n'.join(kept).strip(), check

    @staticmethod
    def expect_line(props: Dict[str, Any], kind: str,
                    now: Optional[datetime] = None) -> Optional[Tuple[str, float]]:
        """(expectation text, age in hours) when the note carries a fresh
        `EXPECT:` last line; else None. Pure."""
        props = props or {}
        body = props.get('wip') if kind == 'agent' else props.get('context')
        stamp = props.get('wip_updated_at') if kind == 'agent' else props.get('context_updated_at')
        text = ConcernsMixin.expect_text(body)
        if not text:
            return None
        try:
            when = datetime.fromisoformat(str(stamp).replace('Z', '+00:00')) if stamp else None
        except ValueError:
            when = None
        if when is None:
            return None
        if when.tzinfo is None:
            when = when.replace(tzinfo=timezone.utc)
        age_h = ((now or datetime.now(timezone.utc)) - when).total_seconds() / 3600.0
        if kind == 'agent':
            fresh_h = float(props.get('rhythm_hours') or 168)
        else:
            fresh_h = _EXPECT_USER_FRESH_HOURS
        if age_h > fresh_h:
            return None
        return text, round(age_h, 1)

    def _log_concern_candidates(self, rows: List[Dict[str, Any]], turn_seq,
                                entity: str) -> int:
        """Append reflection's candidates to <memory>/concern_candidates.jsonl,
        then look for recurrence over the last week. A candidate seen
        _CANDIDATE_PROMOTE_COUNT times and affectable gets a `would_promote`
        row. With _CANDIDATES_LIVE it becomes a durable agent concern,
        subject to the cap, when reflection set `promote` and wrote an
        instruction and no earlier would_promote row for the same theme
        already created or merged a concern; otherwise the row says why it
        was skipped (`no_instruction`, `already_promoted`) and nothing is
        created. The concern id, or None when the cap refused it, is
        written on the row so the next recurrence can tell; a skipped
        recurrence revives that concern if it had been satisfied."""
        from utils.file_utils import append_jsonl
        path = self._memory_dir() / _CANDIDATES_FILE
        n = 0
        for c in rows:
            text = str(c.get('text') or '').strip()[:120]
            if not text:
                continue
            row = {'turn_seq': turn_seq, 'entity': entity, 'text': text,
                   'why': str(c.get('why') or '')[:200],
                   'source': c.get('source') if c.get('source') in ('trace', 'near_miss', 'both') else 'trace',
                   'sign': c.get('sign') if c.get('sign') in ('aversive', 'appetitive', 'neutral') else 'neutral',
                   'affectable': bool(c.get('affectable')),
                   'promote': bool(c.get('promote')),
                   'instruction': str(c.get('instruction') or '').strip()[:300]}
            append_jsonl(path, row, character=self.character_name)
            n += 1
            embed = self._candidate_embedder()
            count = candidate_recurrence(path, text, embed=embed)
            if count >= _CANDIDATE_PROMOTE_COUNT and row['affectable']:
                wp = {'turn_seq': turn_seq, 'entity': entity,
                      'would_promote': text, 'count': count,
                      'instruction': row['instruction'], 'live': _CANDIDATES_LIVE}
                prior = matching_candidate_rows(path, text, embed=embed, promoted=True)
                if not (row['promote'] and row['instruction']):
                    wp['skipped'] = 'no_instruction'
                elif prior:
                    # The theme already has a concern. A satisfied one is
                    # revived, as the create path's similarity merge would
                    # do if it matched the paraphrase; abandoned stays out.
                    wp['skipped'] = 'already_promoted'
                    wp['merged_into'] = prior[-1]['concern_id']
                    note = self.resource_manager.get_resource(wp['merged_into'])
                    if (note and (note.get('properties') or {}).get('status') == 'satisfied'
                            and not (note.get('properties') or {}).get('personal_thread')):
                        self._promote_existing_agent_concern(wp['merged_into'])
                        wp['revived'] = True
                elif _CANDIDATES_LIVE:
                    wp['concern_id'] = self._add_agent_concern(
                        text, entity=entity, provenance='inferred', seed=False,
                        instruction=row['instruction'], category='durable',
                        source_turn_seq=turn_seq)
                append_jsonl(path, wp, character=self.character_name)
        return n

    def _candidate_embedder(self):
        """The resource manager's sentence embedder as a callable over a
        list of strings, or None when it is not loaded — then recurrence
        falls back to normalised-text equality. A model never repeats a
        sentence verbatim, so without this the would_promote signal would
        stay at zero for the whole shadow week."""
        rm = getattr(self, 'resource_manager', None)
        emb = getattr(rm, 'embedder', None)
        if emb is None:
            init = getattr(rm, '_init_embedder', None)
            if callable(init):
                try:
                    init()
                except Exception as e:                             # noqa: BLE001
                    logger.warning(f"[{self.character_name}] embedder init failed: {e}")
            emb = getattr(rm, 'embedder', None)
        if emb is None:
            return None
        def encode(texts):
            # One model for every loop and worker in the process; the
            # store's own calls hold this lock too.
            with type(rm)._embedder_lock:
                return emb.encode(list(texts), convert_to_tensor=False,
                                  show_progress_bar=False)
        return encode

    def _log_expectation_checks(self, checks: List[Dict[str, Any]],
                                shown: Dict[str, Tuple[str, str, Dict[str, Any], str, float]],
                                turn_seq) -> int:
        """Shadow: append reflection's expectation checks to
        <memory>/expectation_checks.jsonl. `shown` maps the concern text the
        model saw to (note_id, kind, props, expect, age_h). With
        _EXPECTATIONS_LIVE a violated aversive check applies the existing
        +0.15 bump once per concern per turn; appetitive ones are left to
        the WIP note."""
        from utils.file_utils import append_jsonl
        path = self._memory_dir() / _EXPECTATIONS_FILE
        n, bumped = 0, set()
        unmatched: List[str] = []
        last = last_expectation_rows(path)
        now_iso = datetime.now(timezone.utc).isoformat()
        for c in checks:
            key = str(c.get('concern') or '').strip()
            hit = shown.get(key)
            if not hit:
                # The model must repeat the concern text exactly for a check
                # to resolve to its note. A paraphrase lands here; without
                # this line the shadow log could not tell "emitted fewer"
                # from "emitted and dropped" (2026-09-08: 4 shown, 1 logged).
                unmatched.append(key[:80])
                continue
            nid, kind, props, expect, age_h = hit
            verdict = c.get('verdict') if c.get('verdict') in ('held', 'violated', 'unclear') else 'unclear'
            direction = c.get('direction') if c.get('direction') in ('aversive', 'appetitive', 'neutral') else 'neutral'
            row = {'turn_seq': turn_seq, 'kind': kind, 'concern_id': nid,
                   'concern': key[:120], 'expect': expect[:200],
                   'verdict': verdict, 'direction': direction,
                   'evidence': str(c.get('evidence') or '')[:200],
                   'expect_age_h': age_h, 'live': _EXPECTATIONS_LIVE}
            # A row is written when the expectation, verdict or direction
            # differs from this concern's last row. The check runs every
            # turn the concern is shown and its answer is almost always the
            # same, so without this the rows that matter sat among dozens of
            # identical ones (accepted by Jill, turn 3593). The bump below
            # does not depend on whether a row was written.
            prev = last.get(nid)
            if not (prev and all(prev.get(k) == row[k] for k in ('expect', 'verdict', 'direction'))):
                append_jsonl(path, row, character=self.character_name)
                last[nid] = row
                n += 1
            if _EXPECTATIONS_LIVE and verdict == 'violated' and direction == 'aversive' \
                    and nid not in bumped and not _repeat_violation(prev):
                bumped.add(nid)
                note = self.resource_manager.get_resource(nid)
                if not note:
                    continue
                p = note.get('properties') or {}
                if kind == 'agent':
                    self._apply_agent_concern_evidence_bump(p, now_iso)
                else:
                    p['strength'] = min(1.0, float(p.get('strength') or 0.0) + _USER_CONCERN_BUMP_AMOUNT)
                    p['last_bumped_at'] = now_iso
        if unmatched:
            logger.warning(
                f"[{self.character_name}] expectation checks: {len(unmatched)} of "
                f"{len(checks)} named no shown concern: {unmatched}")
        return n

    def _log_fire_expectation_check(self, nid: str, props: Dict[str, Any],
                                    expect: str, check: Optional[Dict[str, str]]) -> None:
        """Shadow: append a fire-side check to <memory>/expectation_checks.jsonl
        with kind 'fire'. A missing or malformed CHECK line is logged and
        dropped. With _EXPECTATIONS_LIVE a violated aversive check applies
        the evidence bump to `props` once; the caller persists."""
        from utils.file_utils import append_jsonl
        if not check or 'malformed' in check:
            logger.warning(
                f"[{self.character_name}] fire expectation check for {nid}: "
                + ("no CHECK line in the WIP rewrite" if not check
                   else f"malformed CHECK line dropped: {check['malformed'][:120]!r}"))
            return
        stamp = props.get('wip_updated_at')
        age_h = None
        try:
            when = datetime.fromisoformat(str(stamp).replace('Z', '+00:00')) if stamp else None
            if when is not None:
                if when.tzinfo is None:
                    when = when.replace(tzinfo=timezone.utc)
                age_h = round((datetime.now(timezone.utc) - when).total_seconds() / 3600.0, 1)
        except ValueError:
            pass
        path = self._memory_dir() / _EXPECTATIONS_FILE
        prev = last_expectation_rows(path).get(nid)
        row = {'turn_seq': getattr(self, '_last_turn_seq', None), 'kind': 'fire',
               'concern_id': nid,
               'concern': str(props.get('content') or '').strip()[:120],
               'expect': expect[:200], 'verdict': check['verdict'],
               'direction': check['direction'], 'evidence': check['evidence'][:200],
               'expect_age_h': age_h, 'live': _EXPECTATIONS_LIVE}
        # The post-turn writer's rule, which the fire side lacked: a row with
        # the same expectation, verdict and direction as this concern's last
        # row is not written again (92 of 377 rows were such repeats, found
        # with Jill 2026-09-22). The bump below does not depend on it.
        if not (prev and all(prev.get(k) == row[k] for k in ('expect', 'verdict', 'direction'))):
            append_jsonl(path, row, character=self.character_name)
        if _EXPECTATIONS_LIVE and check['verdict'] == 'violated' \
                and check['direction'] == 'aversive' \
                and not _repeat_violation(prev):
            self._apply_agent_concern_evidence_bump(
                props, datetime.now(timezone.utc).isoformat())

    # ------------------------------------------------------------------
    # The `concern-state` action (2026-09-15, Jill's proposal, Bruce's go):
    # a read-only view of the live concern collections from inside a
    # turn. The prompt block shows the top five agent concerns by
    # activation; the rest of the population, a concern by id, and the
    # fields the block leaves out (instruction, wip, rhythm, last fire)
    # were unreachable mid-turn, so the agent inferred them. This reads
    # the same notes prompt assembly reads, through the resource manager,
    # and writes nothing. No storage read of its own, no model call.
    # ------------------------------------------------------------------

    _CONCERN_STATE_ROW_CAP = 40

    def _iter_concern_notes(self, collection_id: Optional[str]
                            ) -> List[Tuple[str, Dict[str, Any]]]:
        """Every note in a concern collection, any status: (note_id, props)."""
        if not collection_id:
            return []
        coll = self.resource_manager.get_resource(collection_id)
        if not coll:
            return []
        out: List[Tuple[str, Dict[str, Any]]] = []
        for nid in (coll.get('properties') or {}).get('content', []) or []:
            note = self.resource_manager.get_resource(nid)
            if note:
                out.append((nid, note.get('properties') or {}))
        return out

    def _run_concern_state(self, collection: Any = 'agent', by_id: Any = None,
                           status: Any = 'active', has_instruction: Any = None,
                           min_activation: Any = None, seed: Any = None) -> str:
        """The `concern-state` action. Returns the observation: a count
        line, then one row per matching concern, highest activation (or
        strength) first, capped at _CONCERN_STATE_ROW_CAP rows. `by_id`
        returns that one concern in full. `status` is a status value or
        'any'. Filters that do not apply to a collection are ignored for
        it (user concerns carry no instruction, seed or activation)."""
        collection = str(collection or 'agent').strip().lower()
        if collection not in ('agent', 'user', 'both'):
            return "ERROR: `collection` is one of agent, user, both"
        status = str(status or 'active').strip().lower()
        by_id = str(by_id).strip() if by_id else None
        if by_id and by_id.isdigit():
            by_id = f"Note_{by_id}"

        def _bool(v: Any) -> Optional[bool]:
            if v is None or v == '':
                return None
            if isinstance(v, bool):
                return v
            return str(v).strip().lower() in ('true', '1', 'yes')

        want_instr, want_seed = _bool(has_instruction), _bool(seed)
        try:
            floor = float(min_activation) if min_activation not in (None, '') else None
        except (TypeError, ValueError):
            return "ERROR: `min_activation` must be a number"

        sets = []
        if collection in ('agent', 'both'):
            sets.append(('agent', self._iter_concern_notes(self._agent_concerns_collection_id)))
        if collection in ('user', 'both'):
            sets.append(('user', self._iter_concern_notes(self._user_concerns_collection_id)))

        if by_id and not any(nid == by_id for _k, notes in sets for nid, _p in notes):
            return (f"ERROR: no concern with id {by_id!r} in collection {collection!r}; "
                    f"an id has the form Note_123, and `collection` is one of agent, "
                    f"user, both")

        lines: List[str] = []
        for kind, notes in sets:
            active = [(n, p) for n, p in notes if p.get('status') == 'active']
            if kind == 'agent':
                seeds = sum(1 for _n, p in active if p.get('seed'))
                personal = sum(1 for _n, p in active if p.get('personal_thread'))
                lines.append(f"agent concerns: {len(active)} active of {len(notes)} recorded; "
                             f"{seeds} seed(s), {len(active) - seeds - personal} non-seed against a cap of "
                             f"{_AGENT_CONCERN_POPULATION_CAP} (seeds are exempt), "
                             f"{personal} personal against a cap of {_PERSONAL_CONCERN_CAP}; "
                             f"{sum(1 for _n, p in active if p.get('instruction'))} of the active "
                             f"carry an instruction and can fire")
            else:
                lines.append(f"user concerns: {len(active)} active of {len(notes)} recorded")
            rows = []
            for nid, p in notes:
                if by_id and nid != by_id:
                    continue
                if not by_id and status != 'any' and p.get('status') != status:
                    continue
                if kind == 'agent':
                    if want_instr is not None and bool(p.get('instruction')) != want_instr:
                        continue
                    if want_seed is not None and bool(p.get('seed')) != want_seed:
                        continue
                    level = float(p.get('activation', 0.0) or 0.0)
                else:
                    level = float(p.get('strength', 0.0) or 0.0)
                if floor is not None and level < floor:
                    continue
                rows.append((level, nid, p))
            rows.sort(key=lambda r: -r[0])
            shown = rows[:self._CONCERN_STATE_ROW_CAP]
            for level, nid, p in shown:
                text = str(p.get('content') or '').strip().replace('\n', ' ')
                if kind == 'agent':
                    fired = str(p.get('last_fired_at') or 'never')[:16]
                    lines.append(
                        f"  {nid}  act={level:.2f}  {p.get('status')}  "
                        f"{'seed' if p.get('seed') else 'non-seed'}  "
                        f"{'instruction' if p.get('instruction') else 'no instruction'}  "
                        f"rhythm={p.get('rhythm_hours') or '-'}h  last_fired={fired}  | {text[:100]}")
                    if by_id:
                        for field in ('instruction', 'wip', 'category', 'provenance',
                                      'created_at', 'last_bumped_at', 'triage_verdict',
                                      'triage_reason', 'self_minted', 'personal_thread'):
                            if p.get(field) not in (None, ''):
                                lines.append(f"      {field}: {str(p.get(field)).strip()[:600]}")
                else:
                    lines.append(f"  {nid}  strength={level:.2f}  {p.get('status')}  | {text[:100]}")
                    if by_id and p.get('context'):
                        lines.append(f"      context: {str(p.get('context')).strip()[:600]}")
            if len(rows) > len(shown):
                lines.append(f"  ... {len(rows) - len(shown)} more; narrow with a filter")
            if not rows:
                lines.append("  (no concern matches)")
        return "OK:\n" + "\n".join(lines)

    def _run_mint(self, text: str, instruction: str, rhythm_hours: Any,
                  personal: Any = None) -> str:
        """The `mint` action: a durable agent concern from the agent's own
        noticing. Returns the observation. Refused on a second mint in one
        turn, user turn or fire alike. The requested rhythm is recorded
        as given and clamped to the allowed range for the concern. In
        shadow the mint is logged and no concern is created. `personal`
        is the agent's own mark that the concern is a personal one (see
        _PERSONAL_CONCERN_CAP); nothing infers it."""
        from utils.file_utils import append_jsonl
        turn = getattr(self, '_current_turn', None) or {}
        if getattr(self, '_minted_this_turn', False):
            return "ERROR: one mint per turn; a second interest in the same turn is usually the first seen from another angle"
        text = (text or '').strip()
        instruction = (instruction or '').strip()
        if not text or not instruction:
            return "ERROR: mint needs both `text` (the interest, one sentence) and `instruction` (what to do when it fires)"
        try:
            requested = float(rhythm_hours)
        except (TypeError, ValueError):
            requested = None
        clamped = _MINT_RHYTHM_MIN_HOURS if requested is None else \
            max(_MINT_RHYTHM_MIN_HOURS, min(_MINT_RHYTHM_MAX_HOURS, requested))
        rhythm = _snap_rhythm_hours(clamped)
        self._minted_this_turn = True
        entity = self._turn_counterpart()
        row = {'turn_seq': getattr(self, '_last_turn_seq', None), 'entity': entity,
               'turn_kind': turn.get('kind'),
               'text': text[:200], 'instruction': instruction[:600],
               'rhythm_requested': requested, 'rhythm_hours': rhythm,
               'live': _MINT_LIVE}
        personal = personal is True or str(personal).strip().lower() == 'true'
        if personal:
            row['personal'] = True
        coll = self.resource_manager.get_resource(self._agent_concerns_collection_id) or {}
        ids_before = set((coll.get('properties') or {}).get('content') or [])
        append_jsonl(self._memory_dir() / _MINTS_FILE, row, character=self.character_name)
        note = "" if requested is None or requested == clamped else \
            f" (rhythm {requested:g}h is outside {_MINT_RHYTHM_MIN_HOURS}-{_MINT_RHYTHM_MAX_HOURS}h; recorded as {rhythm}h)"
        if not _MINT_LIVE:
            self._write_autonomy_event({'event': 'concern_minted', 'text': text[:200],
                                        'rhythm_hours': rhythm, 'live': False})
            return f"OK: recorded{note}. Minting is in shadow: no concern was created."
        nid = self._add_agent_concern(
            text, entity=entity, provenance='inferred', seed=False,
            rhythm_hours=rhythm, rhythm_source='self',
            instruction=instruction, skip_recurrence=False, category='durable',
            extra_properties={'self_minted': True,
                              **({'personal_thread': True} if personal else {})},
            source_turn_seq=self._this_turn_seq())
        self._write_autonomy_event({'event': 'concern_minted', 'text': text[:200],
                                    'rhythm_hours': rhythm, 'live': True,
                                    'concern_id': nid,
                                    **({'personal': True} if personal else {})})
        if not nid and personal:
            return (f"EMPTY: not created{note}: {_PERSONAL_CONCERN_CAP} personal concerns are "
                    f"active, the cap; retire one you have already raised, or mint this "
                    f"without `personal`")
        if not nid:
            return (f"EMPTY: not created{note}: the active concern population is at its cap "
                    f"of {_AGENT_CONCERN_POPULATION_CAP}; it will take a slot when one is satisfied or closed")
        if personal and nid in ids_before:
            kind = ("a personal concern" if (self.resource_manager.get_resource(nid) or {}
                    ).get('properties', {}).get('personal_thread') else "not a personal concern")
            return (f"OK: nothing was created. A concern close to this one already exists, "
                    f"{nid}, and is active with its own text, instruction and rhythm; it is {kind}")
        if personal:
            return (f"OK: personal concern {nid} created{note}, rhythm {rhythm}h. It is shown "
                    f"in your prompt on every turn until it ends. Retire it once you have "
                    f"raised the thread; if you do not, it is closed "
                    f"{_PERSONAL_CONCERN_LIFETIME_RHYTHMS * rhythm}h after its creation")
        return f"OK: concern {nid} created{note}, rhythm {rhythm}h; it fires on its own rhythm from now"

    #: Whether `retire` refuses a concern that the scenario file lists.
    _SEEDS_ARE_FIXED = True

    def _run_retire(self, concern_id: Any, reason: Any) -> str:
        """The `retire` action (2026-10-30, agreed with Jill, Bruce's go):
        abandon one active agent concern by id. Replaces reflection's
        text-matched close path, which closed the wrong concern on
        2026-10-30. Refused: seeds, and checks of the agent's own claims
        with their follow-ups. Other follow-up work may be retired: until
        2026-12-28 it was refused too, so work finished in an ordinary turn
        stayed open and was run again. Whether
        the user agreed is the agent's judgement, stated in the tool
        description; the code cannot see it. The observation echoes the
        retired concern so a wrong id is caught in the same turn."""
        nid = str(concern_id or '').strip()
        reason = str(reason or '').strip()
        if not nid or not reason:
            return "ERROR: retire needs `concern_id` (a Note id from concern-state) and `reason`"
        note = self.resource_manager.get_resource(nid)
        props = (note or {}).get('properties') or {}
        if props.get('kind') != 'agent_concern':
            return f"ERROR: {nid} is not one of your concerns; read the ids with concern-state"
        text = str(props.get('content', '') or '').strip()
        if props.get('seed') and self._SEEDS_ARE_FIXED:
            return f"ERROR: {nid} is a seed concern and cannot be retired: {text[:140]}"
        if props.get('claim_check'):
            return (f"ERROR: {nid} is a check of your own claims; it closes itself "
                    f"when the check has been made: {text[:140]}")
        if props.get('status') != 'active':
            return f"ERROR: {nid} is already {props.get('status')}: {text[:140]}"
        activation = float(props.get('activation', 0.0) or 0.0)
        ok, err = self._set_concern_status(nid, 'abandoned')
        if not ok:
            return f"ERROR: {err}"
        props['retire_reason'] = reason[:600]
        self._write_autonomy_event({
            'event': 'concern_abandoned',
            'concern_id': nid,
            'concern_text': text[:140],
            'via': 'retire',
            'reason': reason[:600],
            'self_minted': bool(props.get('self_minted')),
            'follow_up': bool(props.get('system_spawned')),
        })
        return (f"OK: retired {nid} (act={activation:.2f}, "
                f"{'self-minted' if props.get('self_minted') else 'not self-minted'}): {text[:200]}\n"
                f"It no longer fires or revives, and is deleted after "
                f"{_DEAD_CONCERN_GRACE_DAYS} days. If this is the wrong concern, tell the user now.")

    def _collect_concern_wip(self, exclude_id: Optional[str] = None
                             ) -> List[Tuple[str, str, float, str]]:
        """WIP inventory for a wip_reviewer fire: every active
        agent_concern carrying non-empty WIP, as (note_id, text,
        activation, wip), activation-descending. `exclude_id` drops the
        reviewer concern itself — its own WIP is review bookkeeping,
        not reviewable work."""
        out: List[Tuple[str, str, float, str]] = []
        for nid, note, a in self._iter_active_agent_concerns():
            if exclude_id and nid == exclude_id:
                continue
            props = note.get('properties') or {}
            wip = str(props.get('wip', '') or '').strip()
            if not wip:
                continue
            text = str(props.get('content', '') or note.get('text', '') or '').strip()
            out.append((nid, text, a, wip))
        out.sort(key=lambda t: t[2], reverse=True)
        return out

    def _top_active_user_concerns(self, n: int = _USER_CONCERN_PROMPT_BUDGET
                                  ) -> List[Tuple[str, str, float, Dict[str, Any]]]:
        """Top-n user_concerns by strength, descending. Tuple:
        (note_id, text, strength, props)."""
        active = self._iter_active_user_concerns()
        active.sort(key=lambda t: t[2], reverse=True)
        out: List[Tuple[str, str, float, Dict[str, Any]]] = []
        for nid, note, s in active[:max(0, n)]:
            props = note.get('properties') or {}
            text = str(props.get('content', '') or note.get('text', '') or '').strip()
            if not text:
                continue
            out.append((nid, text, s, props))
        return out

    def _set_concern_status(self, concern_id: str, new_status: str
                            ) -> Tuple[bool, Optional[str]]:
        """Manual status transition (browser-driven abandon/close).
        Accepts notes from either collection — kind check covers
        agent_concern, user_concern, and legacy 'concern'."""
        if new_status not in _CONCERN_STATUSES:
            return False, f"invalid status {new_status!r}"
        note = self.resource_manager.get_resource(concern_id)
        if not note:
            return False, f"concern {concern_id} not found"
        props = note.get('properties') or {}
        if props.get('kind') not in ('concern', 'agent_concern', 'user_concern'):
            return False, f"{concern_id} is not a concern"
        props['status'] = new_status
        # Time-of-death anchor for the dead-concern grace period.
        props['status_changed_at'] = datetime.now(timezone.utc).isoformat()
        return True, None

    # ------------------------------------------------------------------
    # Fire gate — deterministic, no LLM. Walks active agent_concerns
    # and returns those whose activation has crossed _AGENT_CONCERN_
    # FIRE_THRESHOLD AND have a non-null instruction. Service decrement
    # is applied separately via _service_agent_concern after the
    # autonomous run completes.
    # ------------------------------------------------------------------

    def _check_and_fire_agent_concerns(self) -> List[Tuple[str, str, str]]:
        """Identify agent_concerns ready to fire. Pure arithmetic over
        activation + instruction presence + status. Returns (note_id,
        text, instruction) tuples sorted by activation desc so the
        most-pressured concerns fire first when the per-tick cap
        bites."""
        active = self._iter_active_agent_concerns()
        active.sort(key=lambda t: t[2], reverse=True)
        fired: List[Tuple[str, str, str]] = []
        for nid, note, a in active:
            if a < _AGENT_CONCERN_FIRE_THRESHOLD:
                continue
            props = note.get('properties') or {}
            instruction = props.get('instruction')
            if not instruction:
                continue
            text = str(props.get('content', '') or note.get('text', '') or '').strip()
            fired.append((nid, text, str(instruction)))
        return fired

    # ------------------------------------------------------------------
    # Fire-time triage — the judgment step between "activation crossed
    # threshold" and "spin up a ReAct loop". One LLM call per candidate,
    # with the verdict cached on the note and aged so an over-threshold
    # concern that triage deferred doesn't re-cost an LLM call every
    # tick. Cache is invalidated by elapsed cooldown (rhythm-scaled) or
    # by a semantic evidence bump.
    # ------------------------------------------------------------------

    def _root_concern_id(self, nid: str) -> str:
        """Walk successor_of links to the root concern of a chain.
        Successor depth is capped at _CONCERN_SUCCESSOR_MAX_DEPTH so the
        walk is bounded; cycles (shouldn't happen) are guarded anyway."""
        seen = set()
        current = nid
        while current and current not in seen:
            seen.add(current)
            note = self.resource_manager.get_resource(current)
            if not note:
                return current
            parent = (note.get('properties') or {}).get('successor_of')
            if not parent:
                return current
            current = parent
        return current or nid

    def _turns_it_came_from(self) -> List[Tuple[str, Dict[str, Any]]]:
        """For a turn that a concern started: the record of the turn in
        which the concern began and, for a continuation, of the turn in which
        the work was left, each with which of the two it is. Agreed with
        Jill, 2026-12-29: a concern reached her as one sentence and an
        instruction, without what had made it worth keeping. Empty for a
        concern that names no turn (seeds, and all made before that day)."""
        nid = (getattr(self, '_current_turn', None) or {}).get('autonomous_concern_id')
        if not nid:
            return []
        root = self._root_concern_id(nid)
        out: List[Tuple[str, Dict[str, Any]]] = []
        for which, cid in (('began', root), *([('left', nid)] if nid != root else [])):
            props = (self.resource_manager.get_resource(cid) or {}).get('properties') or {}
            turn = self._turn(props.get('source_turn_seq'))
            if turn:
                out.append((which, turn))
        return out

    def _triage_cache_live(self, props: Dict[str, Any]) -> bool:
        """True if the note carries a 'defer' verdict still inside its
        cooldown window. Evidence bumps clear the cached fields outright,
        so a live cache means: deferred recently, nothing new since."""
        if props.get('triage_verdict') != 'defer':
            return False
        triage_at_str = props.get('triage_at')
        if not triage_at_str:
            return False
        try:
            triage_at = datetime.fromisoformat(str(triage_at_str))
            if triage_at.tzinfo is None:
                triage_at = triage_at.replace(tzinfo=timezone.utc)
        except (TypeError, ValueError) as e:
            logger.warning(
                f"[{self.character_name}] unparseable triage_at "
                f"{triage_at_str!r}: {e}")
            return False
        elapsed_h = (datetime.now(timezone.utc) - triage_at).total_seconds() / 3600.0
        rhythm_h = self._resolve_rhythm_hours(props)
        return elapsed_h < _triage_defer_cooldown_hours(rhythm_h)

    def _triage_fire_candidate(self, nid: str, text: str, instruction: str) -> str:
        """Triage one fire-eligible concern. Returns 'fire', 'defer',
        'reset' or 'finished'.

        defer — not worth acting on right now; verdict cached on the note
                and re-asked only after the cooldown or new evidence. No
                activation change, so the concern stays due.
        reset — nothing needed this cycle; activation decremented as if
                serviced (resets the pressure clock) without running
                ReAct. Triage cannot close or abandon a concern.
        finished — the work is done; dispatched so the agent can retire
                it. Not offered for seeds or system-spawned work.
        fire  — dispatch as usual. Also the failure default: an LLM error
                or unparseable verdict preserves pre-triage behavior.
        """
        note = self.resource_manager.get_resource(nid)
        if not note:
            return 'defer'
        props = note.setdefault('properties', {})
        if self._triage_cache_live(props):
            logger.debug(
                f"[{self.character_name}] triage cache hit (defer) for {nid}")
            return 'defer'
        if int(props.get('triage_defers', 0) or 0) >= _TRIAGE_MAX_CONSECUTIVE_DEFERS:
            # Clear the reason as well as the count: it is the anchor. Left
            # in place it is handed to the next triage as "my own reason for
            # deferring last time", which is how the run reached 60.
            logger.info(
                f"[{self.character_name}] triage firing {nid} after "
                f"{props['triage_defers']} consecutive defers "
                f"({props.get('triage_reason') or 'no reason recorded'})")
            for stale in ('triage_verdict', 'triage_at', 'triage_reason',
                          'triage_defers'):
                props.pop(stale, None)
            return 'fire'

        root = self.resource_manager.get_resource(self._root_concern_id(nid))
        wip = str(((root or {}).get('properties') or {}).get('wip', '') or '').strip()
        # Shadow state capture for the learned-disposition scorer
        # (docs/learned-disposition-design.md). Snapshot here, before the
        # verdict mutates props; written with the verdict at exit. Read-only
        # and never raises — no effect on the verdict.
        disposition_state = self._capture_disposition_state(
            nid, text, instruction, props, wip)
        verdicts = ('fire', 'defer', 'reset')
        if not (props.get('seed') or props.get('system_spawned')):
            verdicts += ('finished',)
        sys_msg = self._triage_text('finished' in verdicts)
        lines = [
            f"Concern: {text}",
            f"Instruction that would run: {instruction}",
            f"Activation: {float(props.get('activation', 0.0) or 0.0):.2f}",
            f"Last fired: {props.get('last_fired_at') or 'never'}",
        ]
        if props.get('last_bumped_at'):
            lines.append(f"Last evidence bump: {props['last_bumped_at']}")
        if props.get('triage_reason'):
            # Labelled as a prior judgement rather than a fact. Unlabelled, it
            # reads as evidence and anchors: Jack deferred a search three times
            # on "currently in transit", each defer restating the one before,
            # while he had been standing at the destination for nine minutes.
            lines.append(
                "My own reason for deferring last time (a prior judgement, "
                "not evidence — re-check it against measured state): "
                f"{props['triage_reason']}")
        if wip:
            lines.append(f"Work-in-progress from earlier fires:\n{wip}")
        # Measured now, and last so it reads as the freshest thing here. This
        # is the only current-world fact triage gets; without it a concern
        # waiting on "once I arrive" is judged by a snapshot written before
        # arrival, and defers forever. Empty for agents with no live world,
        # which leaves the prompt exactly as it was.
        position = self._world_position_line()
        if position:
            lines.append(f"Where I am, measured now: {position}")
        # Same argument, for the concern whose subject is the user rather
        # than the world. Gated on user_model_reviewer so the PV monitor
        # and the factory repair are not judged against Bruce's mood;
        # this is evidence for a concern about him, not ambient context.
        if props.get('user_model_reviewer'):
            user_state = self._user_state_line()
            if user_state:
                lines.append(user_state)
        user_msg = "\n".join(lines)

        verdict, reason = 'fire', ''
        try:
            # 4096, not the 512 this used to be: on a reasoning backend the
            # thinking channel shares this budget and wants ~600 tokens before
            # the verdict JSON starts, so 512 leaves no margin — and a
            # truncated verdict fails open to fire, which is the expensive
            # direction. Live triage against Qwen3.8 was still parsing at 512;
            # this is headroom for the long-WIP case, not a fix for an
            # observed break. Non-thinking backends emit the same ~60-token
            # envelope either way — it is a cap, not a target.
            #
            # Thinking off, stated. Triage does not request a thinking
            # channel: tried 2026-08-17, cost ~5x and bought nothing
            # (tests/test_reasoning_effort_routing.py). That decision was
            # expressed by omitting the field, which was off on the server
            # of the day. Jill's vLLM container treats an omitted field as
            # its maximum ("xhigh (default)" in its own 400 message,
            # 2026-11-05). Omitted, this call used all 4096 tokens on
            # reasoning 27 times between 2026-11-02 and 11-05 and each time
            # failed open to fire. 'none' sends enable_thinking=false
            # locally; on a cloud route with a baseline the backend sends
            # 'low'.
            raw = self.backend.chat(
                [{'role': 'system', 'content': sys_msg},
                 {'role': 'user', 'content': user_msg}],
                max_tokens=4096, cot_profile='none',
                reasoning_effort='none')
            data = repair_json_string(raw or '')
            if isinstance(data, dict) and data.get('verdict') in verdicts:
                verdict = data['verdict']
                reason = str(data.get('reason') or '').strip()
            else:
                logger.warning(
                    f"[{self.character_name}] triage verdict unparseable for "
                    f"{nid} (raw={(raw or '')[:200]!r}); failing open to fire")
        except Exception as e:
            logger.warning(
                f"[{self.character_name}] triage LLM failed for {nid}: {e}; "
                f"failing open to fire")

        now_iso = datetime.now(timezone.utc).isoformat()
        if verdict == 'defer':
            props['triage_verdict'] = 'defer'
            props['triage_at'] = now_iso
            props['triage_reason'] = reason
            props['triage_defers'] = int(props.get('triage_defers', 0) or 0) + 1
        else:
            for stale in ('triage_verdict', 'triage_at', 'triage_reason',
                          'triage_defers'):
                props.pop(stale, None)
            if verdict == 'reset':
                a = float(props.get('activation', 0.0) or 0.0)
                props['activation'] = max(0.0, a - _AGENT_CONCERN_SERVICE_FULL)
                props['last_fired_at'] = now_iso
        self._write_autonomy_event({
            'event': 'triage',
            'concern_id': nid,
            'concern_text': text,
            'verdict': verdict,
            'reason': reason,
        })
        self._log_disposition_state(disposition_state, verdict, reason)
        return verdict

    # ------------------------------------------------------------------
    # Concern queryables (browser-facing).
    # The Resource Browser frontend expects the executive's shape
    # ({user_concerns: [...], derived_concerns: [...], activations: {}});
    # we adapt chat's two concern collections to that split:
    #   - user_concerns  = the user_concerns collection. Status remap:
    #                      active→open, satisfied→closed, abandoned→abandoned
    #                      so the UI's user-concern color/label code (which
    #                      checks "open"/"closed") works unchanged.
    #   - derived_concerns = the agent_concerns collection (legacy API key
    #                        name only — not the retired 'derived'
    #                        category). Status passthrough.
    # ------------------------------------------------------------------

    _USER_CONCERN_STATUS_MAP = {'active': 'open', 'satisfied': 'closed',
                                'abandoned': 'abandoned'}

    def _serialize_concern(self, note_id: str, note: Dict[str, Any],
                           is_user_kind: bool) -> Dict[str, Any]:
        """Build a dict matching the field names the resource_browser
        frontend looks for. The browser falls back gracefully through
        concern_description || description, concern_label || name, etc.,
        so we populate both forms to keep the UI working."""
        props = note.get('properties') or {}
        text = str(props.get('content', '') or '')
        status = props.get('status', 'active')
        if is_user_kind:
            status = self._USER_CONCERN_STATUS_MAP.get(status, status)
        # Compact label for the list-row heading: first line, capped.
        first_line = text.split('\n', 1)[0].strip()
        if len(first_line) > 60:
            label = first_line[:60].rstrip() + '…'
        else:
            label = first_line or note_id
        return {
            # IDs (browser checks concern_id first, falls back to id)
            'concern_id': note_id,
            'id': note_id,
            # Headings (browser checks concern_label || name)
            'concern_label': label,
            'name': label,
            # Body text (browser checks concern_description || description)
            'concern_description': text,
            'description': text,
            # State + lifecycle
            'category': props.get('category', 'durable'),  # legacy field; may be empty for new notes
            'kind': props.get('kind', 'concern'),
            'status': status,
            # Browser displays a single 'weight' bar — pick activation
            # for agent_concerns, strength for user_concerns. Both are
            # in [0,1] so the visual scale is consistent.
            'weight': float(
                (props.get('activation') if props.get('kind') == 'agent_concern'
                 else props.get('strength') if props.get('kind') == 'user_concern'
                 else 0.0) or 0.0),
            'activation': props.get('activation'),
            'strength': props.get('strength'),
            'provenance': props.get('provenance', 'asserted'),
            'origin': 'seed' if props.get('seed') else 'reflection',
            'seed': bool(props.get('seed', False)),
            'entity': props.get('entity', ''),
            'created_at': props.get('created_at', ''),
            'created': props.get('created_at', ''),
            'last_engaged_at': props.get('last_engaged_at', ''),
            'last_bumped_at': props.get('last_bumped_at', ''),
            'recency': (props.get('last_bumped_at')
                        or props.get('last_engaged_at', '')),
            # Firing parameters (agent_concerns only; user_concerns ignore).
            # rhythm_hours editable via concern_manage set_rhythm_hours.
            'rhythm_hours': self._resolve_rhythm_hours(props),
            'rhythm_source': props.get('rhythm_source', 'default'),
            'rhythm_hours_allowed': list(_AGENT_CONCERN_RHYTHM_HOURS_ALLOWED),
            # Legacy aliases retained so the browser UI keeps rendering
            # while we refactor it in item 7.
            'cadence_hours': self._resolve_rhythm_hours(props),
            'cadence_hours_allowed': list(_AGENT_CONCERN_RHYTHM_HOURS_ALLOWED),
            'lifetime_days': None,
            'instruction': props.get('instruction'),
            'last_acted_at': (props.get('last_fired_at')
                              or props.get('last_acted_at')   # legacy
                              or None),
            'last_fired_at': props.get('last_fired_at'),
        }

    def _all_concerns_split(self) -> Tuple[List[Dict[str, Any]], List[Dict[str, Any]]]:
        """Iterate both concern collections for the browser API. Returns
        (user_concerns, agent_concerns) — keyed at the API layer as
        user_concerns / derived_concerns for back-compat with the
        existing UI tabs (rename to come in item 7). No status filter:
        browser shows all states."""
        user_out: List[Dict[str, Any]] = []
        agent_out: List[Dict[str, Any]] = []
        if self._user_concerns_collection_id:
            coll = self.resource_manager.get_resource(self._user_concerns_collection_id)
            if coll:
                for nid in (coll.get('properties') or {}).get('content', []) or []:
                    note = self.resource_manager.get_resource(nid)
                    if not note:
                        continue
                    user_out.append(self._serialize_concern(nid, note, is_user_kind=True))
        if self._agent_concerns_collection_id:
            coll = self.resource_manager.get_resource(self._agent_concerns_collection_id)
            if coll:
                for nid in (coll.get('properties') or {}).get('content', []) or []:
                    note = self.resource_manager.get_resource(nid)
                    if not note:
                        continue
                    agent_out.append(self._serialize_concern(nid, note, is_user_kind=False))
        return (user_out, agent_out)

    def _maybe_spawn_successor_concern(self, parent_id: str, parent_instruction: str,
                                       log: List[Tuple[str, str]]) -> Optional[str]:
        """When an autonomous ReAct loop hits max_iters, decide whether
        to spawn a successor concern carrying the narrowed remainder of
        the work. Returns the new concern's id, or None if no successor
        was spawned (work complete, depth cap reached, parse/LLM failure,
        or LLM judged the remainder not worth pursuing).

        Successor depth is capped at _CONCERN_SUCCESSOR_MAX_DEPTH so
        chains can't run away. The successor is created with skip_recurrence
        so it doesn't fold back into the parent via similarity merge.
        """
        parent = self.resource_manager.get_resource(parent_id)
        if not parent:
            return None
        parent_props = parent.get('properties') or {}
        parent_depth = int(parent_props.get('successor_depth', 0) or 0)
        if parent_depth >= _CONCERN_SUCCESSOR_MAX_DEPTH:
            logger.info(
                f"[{self.character_name}] successor cap reached for {parent_id} "
                f"(depth={parent_depth}); standing on fallback response.")
            return None
        # WIP from earlier fires: lets the synthesizer judge what's left
        # against accumulated findings, not just this loop's log tail.
        root = self.resource_manager.get_resource(self._root_concern_id(parent_id))
        wip = str(((root or {}).get('properties') or {}).get('wip', '') or '').strip()
        verdict, next_slice = self._synthesize_remainder(
            parent_instruction, log, wip=wip)
        if verdict == 'complete':
            # The cut-off loop substantively finished: a one-shot parent
            # is done, not merely paused. 'error' leaves it active to
            # retry on a later fire.
            if self._is_one_shot_concern(parent_props):
                self._satisfy_agent_concern(parent_id, via='synth_complete')
            return None
        if verdict != 'remainder' or not next_slice:
            return None
        return self._create_successor_concern(parent_id, next_slice,
                                              truncated=True)

    def _synthesize_remainder(self, instruction: str,
                              log: List[Tuple[str, str]],
                              wip: str = '') -> Tuple[str, Optional[str]]:
        """LLM judgment shared by the max_iters continuation routes
        (autonomous successor + user-turn spawn): did the cut-off loop
        substantively complete its instruction, and if not, what narrow
        next slice should run next? Returns (verdict, slice):
          ('complete', None)   — work substantively done
          ('remainder', text)  — real work remains; text is the slice
          ('error', None)      — LLM/parse failure; nothing decided.
        The three-way verdict matters: 'complete' lets the caller retire
        a one-shot concern, which a collapsed None could not distinguish
        from a failed judgment."""
        # Show the synthesizer enough log to judge what's left, but not
        # so much it drowns in detail. Last 10 entries, content trimmed.
        tail = log[-10:] if len(log) > 10 else log
        summary = "\n".join(f"{label}: {content[:300]}" for label, content in tail)
        sys_msg = (
            f"You evaluate whether a {self.character_name}-side ReAct loop "
            "completed its instruction. The loop ran to its iteration cap "
            "without emitting a final `respond` action. Decide: did the "
            "work substantively complete (just missing the wrap-up), or "
            "is real work left? If left, what is the narrow next slice "
            "(one ReAct loop's worth, ~12 tool calls) that should run "
            "next?\n\n"
            "Write the slice as what is UNFINISHED, naming the specific "
            "items still outstanding. Do not describe it as writing up, "
            "synthesizing or finalizing what was already done: the "
            "successor sees only your text, so a slice phrased as a "
            "wrap-up of completed work produces a turn that reports "
            "completion the parent never reached. Observed 2026-08-17 — a "
            "provenance audit that had read 3 of 9 sources handed on "
            "\"synthesize the verified bug reports and provide the final "
            "justification\", and the successor answered \"everything is "
            "now grounded in primary source documentation\". If the parent "
            "checked, verified or covered only part of a set, the slice "
            "must say which part remains and must instruct the successor "
            "to state plainly what it could not confirm.\n\n"
            "Respond ONLY with JSON, no prose, no markdown."
        )
        wip_section = (
            f"Accumulated work-in-progress from earlier fires:\n{wip}\n\n"
            if wip else ""
        )
        user_msg = (
            f"Original instruction: {instruction}\n\n"
            f"{wip_section}"
            f"ReAct working log (last entries):\n{summary}\n\n"
            "JSON shapes:\n"
            "  {\"complete\": true}                                  ← work substantively done\n"
            "  {\"complete\": false, \"next_slice\": \"<imperative>\"}  ← real work remains"
        )
        try:
            # Thinking off, stated, as for the triage verdict above: a
            # judgment over a fixed log, and an omitted field is the
            # server's maximum on Jill's container (2026-11-05). 'none'
            # rather than a literal level because on a cloud route with no
            # declared baseline the backend forwards a literal verbatim,
            # and such a model may not accept the field.
            raw = self.backend.chat(
                [{'role': 'system', 'content': sys_msg},
                 {'role': 'user', 'content': user_msg}],
                max_tokens=4096, cot_profile='none',
                reasoning_effort='none')
        except Exception as e:
            logger.warning(f"[{self.character_name}] successor synth LLM failed: {e}")
            return ('error', None)
        data = repair_json_string(raw or '')
        if data is None or not isinstance(data, dict):
            logger.warning(
                f"[{self.character_name}] successor JSON parse failed; "
                f"raw={(raw or '')[:200]!r}")
            return ('error', None)
        if data.get('complete'):
            return ('complete', None)
        # complete=false with no slice is a malformed judgment, not a
        # completion — spawn nothing, retire nothing.
        next_slice = str(data.get('next_slice') or '').strip()
        return ('remainder', next_slice) if next_slice else ('error', None)

    def _spawn_successor_from_yield(self, parent_id: str,
                                    next_slice: str) -> Optional[str]:
        """Intentional-yield continuation: the autonomous ReAct loop ended
        with a `yield` action carrying the follow-up instruction verbatim,
        so no synthesizer LLM pass is needed — the agent stated the
        remainder herself at a boundary she chose. Same creation path and
        depth cap as the reactive max_iters route."""
        return self._create_successor_concern(parent_id, next_slice)

    def _turn_counterpart(self) -> str:
        """Who the current turn is with, for stamping on a spawned concern.

        Only 'User' and co-resident peers are conversations that
        `get_recent_turns` can later resume against; a sensor turn
        (`sensor:factorio-telemetry`) names no dialogue, so it maps to
        'User' rather than an entity with no history behind it."""
        src = str((getattr(self, '_current_turn', None) or {}).get('source')
                  or '').strip()
        if src == 'User' or src in (getattr(self, '_peers', None) or []):
            return src
        return 'User'

    def _spawn_concern_from_hop_exhaustion(self, peer: str,
                                           undelivered: str) -> Optional[str]:
        """Carry a joint activity past a spent hop budget.

        Every other budget in the loop converts exhaustion into a
        continuation: max_iters synthesizes a remainder, `yield` carries
        one verbatim, both spawn a concern. The exchange budget alone just
        dropped the message, so a two-agent activity ceased to exist at
        hop 7 — the sender believing it had spoken, the peer still waiting,
        neither able to find out, and nothing on either side recording that
        an activity was ever underway.

        The instruction names the tool and carries the text, rather than
        describing the goal. Where the action is known in advance there is
        no reason to leave it to judgement — a stated intention has now
        outlived an explicit persona norm three times.

        Bounded by the same depth cap as successor chains: a resumed
        exchange that spends its budget again may hand off once more, then
        stops. Raise `chat.hop_budget` for scenarios that want long
        exchanges; this path is for not losing work, not for running
        forever."""
        peer = (peer or '').strip()
        undelivered = (undelivered or '').strip()
        if not peer or not undelivered:
            return None
        cur_id = (getattr(self, '_current_turn', None) or {}).get(
            'autonomous_concern_id')
        depth = 0
        if cur_id:
            try:
                note = self.resource_manager.get_resource(cur_id) or {}
                depth = int((note.get('properties') or {}).get(
                    'successor_depth', 0) or 0)
            except Exception as e:
                logger.warning(
                    f"[{self.character_name}] hop-carrier depth lookup "
                    f"failed for {cur_id}: {e}; treating as depth 0")
        if depth >= _CONCERN_SUCCESSOR_MAX_DEPTH:
            logger.info(
                f"[{self.character_name}] hop-budget carrier refused for "
                f"{peer} — successor depth {depth} at cap")
            return None
        new_id = self._add_agent_concern(
            text=f"resume my exchange with {peer}",
            entity=peer, provenance='inferred', seed=False, name='',
            rhythm_hours=1, rhythm_source='urgency',
            instruction=(
                f"My last message to {peer} was not delivered — the hop "
                f"budget for that exchange was spent. Send it now with "
                f"agent-say (a fire starts a fresh exchange, so it will go "
                f"through), then carry on:\n\n{undelivered}"),
            skip_recurrence=True,
            category='one_shot',
            extra_properties={
                'activation': _AGENT_CONCERN_FIRE_THRESHOLD,
                'successor_depth': depth + 1,
                'system_spawned': True,
            },
        )
        if not new_id:
            return None
        logger.info(
            f"[{self.character_name}] spawned hop-budget carrier {new_id} "
            f"for {peer} (depth {depth + 1}): {undelivered[:100]!r}")
        return new_id

    def _spawn_concern_from_user_yield(self, next_slice: str) -> Optional[str]:
        """User-turn intentional yield: a ReAct loop serving a USER (or
        sensor) turn ended with `yield`, carrying the remainder verbatim.
        There is no parent concern, so create a fresh agent_concern —
        the concern machinery then continues the user's task without
        another prod. Starts at successor_depth 0: if the spawned
        concern's own fire yields again, the ordinary successor path and
        its depth cap take over."""
        next_slice = (next_slice or '').strip()
        if not next_slice:
            return None
        # TITLED BY THE PLAN, NOT BY THE PROMPT THAT PRECEDED IT. This read
        # the turn's INPUT, clipped to 140 chars, until 2026-08-29. In a
        # workflow leg that input is the runner's own message, so on the
        # ChatterMate audit the concern carried into the next leg was titled
        # with the runner's block rejection ("that turn carried no
        # `=== REPORT ===` line") at activation 0.85, while the agent's actual
        # remainder — finish the handoff probe, the operational tiers and the
        # external-liveness checks — sat under it at 0.15. The audit wrote its
        # report on the next leg and stopped at 24 of 86 claims.
        #
        # A concern is named by what it intends to do. Naming it after what
        # was last said to the agent lets any text the harness injects become
        # the agent's most salient intention, which is the acceptance layer
        # reaching into the continuation layer through the only channel a
        # runner has.
        #
        # NOT TRUNCATED. `next_slice` is a plan, and a plan clipped at 140
        # characters is a plan with its tail cut off — the ChatterMate
        # remainder was 118 characters, which was luck. The turn's input is
        # no longer taken here at all — it reaches the next leg through the
        # working log, which is where it belongs.
        # ONE LIVE CONTINUATION AT A TIME. The autonomous route already does
        # this — _create_successor_concern retires a one-shot parent via
        # 'superseded', after five same-depth children were observed on one
        # parent (2026-07-17). This route could not: it starts at depth 0 with
        # no parent, so there was nothing to walk to, and every yielding leg
        # left another rootless concern behind. On the ChatterMate GLM run of
        # 2026-08-29 four legs yielded and all four concerns stayed active,
        # each holding a remainder the next one had already replaced.
        #
        # Superseded, not deleted: the sweep tombstones satisfied one-shots to
        # the graveyard after the grace period, and going through `satisfied`
        # keeps that trail rather than dropping the record on the floor.
        #
        # MATCHED ON `yield_continuation`, NOT ON system_spawned. Claim
        # verification (claims.py) spawns system_spawned one-shots too, and
        # retiring one of those would be the agent cancelling an audit of its
        # own claims — the thing the system_spawned guard exists to prevent.
        #
        # The flag marks a depth-0 continuation spawned HERE, and nothing else.
        # `_create_successor_concern` deliberately does not set it, so an
        # autonomous successor is never retired by a later user-turn yield.
        #
        # SCOPED TO THE COUNTERPART. Added unscoped 2026-08-29 and corrected the
        # same day: an engagement has one thread of work by construction, and a
        # conversational agent does not. `_turn_counterpart` stamps `entity` as
        # `User` or a co-resident peer, so an unscoped sweep let a yield in a
        # turn with one counterpart retire the unfinished continuation of a turn
        # with another. Same-entity is the narrow rule; whether one counterpart
        # can hold several live continuations at once is a real question and is
        # not answered here.
        mine = entity_for_spawn = self._turn_counterpart()
        for prev_id, prev_note, _a in self._iter_active_agent_concerns():
            prev_props = prev_note.get('properties') or {}
            if not prev_props.get('yield_continuation'):
                continue
            if str(prev_props.get('entity') or '') != mine:
                continue
            if self._satisfy_agent_concern(prev_id, via='superseded'):
                logger.info(
                    f"[{self.character_name}] superseded prior yield "
                    f"continuation {prev_id} — its remainder is replaced by "
                    f"the one spawned now")
        succ_text = self._yielded_title(next_slice)
        new_id = self._add_agent_concern(
            text=succ_text, entity=entity_for_spawn,
            provenance='inferred',
            seed=False, name='',
            rhythm_hours=1, rhythm_source='urgency',
            instruction=next_slice,
            skip_recurrence=True,
            category='one_shot',
            extra_properties={
                # Prime AT threshold so the next tick fires it — same
                # priming as successors. This path runs inside a user
                # turn, outside _handle_tick entirely, so there is no
                # same-tick re-fire to guard against. The provenance trail
                # lives in autonomy.jsonl (via: user_yield) rather than on
                # the note — a reader-facing choice, not a constraint:
                # extra_properties do persist, PROVIDED the key is in
                # create_note's allowed_fields (they are silently dropped
                # otherwise — 'system_spawned' below was dropped for its
                # whole life until the allowlist was fixed 2026-08-16).
                'activation': _AGENT_CONCERN_FIRE_THRESHOLD,
                # Exempt from the population cap, and not open to `revise`.
                # The agent may `retire` it once the work is done.
                'system_spawned': True,
                # The live continuation. Retired by the NEXT yield; see the
                # supersession loop above for why this needs its own flag
                # rather than reusing system_spawned.
                'yield_continuation': True,
            },
            source_turn_seq=self._this_turn_seq(),
        )
        if not new_id:
            return None
        logger.info(
            f"[{self.character_name}] spawned agent concern {new_id} from "
            f"user-turn yield: {next_slice[:120]!r}")
        return new_id

    # Prepended by code, not by the synthesizer, when the parent was cut
    # off rather than choosing to stop. The synthesizer is asked to phrase
    # the remainder as unfinished work and mostly will, but it writes the
    # slice as prose and prose is exactly what gets smoothed into "and
    # then finalize". A successor whose parent ran out of iterations
    # cannot know how much of the set was covered, and must not imply it
    # does: on 2026-08-17 one read 3 of 9 sources, handed on "provide the
    # final justification", and reported "everything is now grounded in
    # primary source documentation".
    # The cause is stated as it was. A turn that ended because the model
    # returned no parseable action was told it "hit its iteration cap" after
    # two iterations, and Jill reported a cap to Bruce (2026-10-05).
    _CUT_OFF_BY_CAP = (
        "NOTE — the turn before this one hit its iteration cap and was cut "
        "off mid-work; it did not choose to stop. ")
    _CUT_OFF_BY_NO_ACTION = (
        "NOTE — the turn before this one ended because the model returned "
        "no parseable action after its retries, and was cut off mid-work; "
        "it did not choose to stop and did not reach its iteration cap. ")
    _TRUNCATED_PARENT_PREAMBLE = (
        "Whatever set it was "
        "working through, assume it is PARTLY done and that neither it nor "
        "you know how much. Do not describe the work as complete, "
        "finished, fully verified or fully grounded, and do not let a "
        "summary of what was covered stand in for the whole. If you cannot "
        "establish that every item was covered, say plainly which ones you "
        "confirmed and that the rest are unconfirmed.\n\n")

    def _yielded_title(self, next_slice: str) -> str:
        return f"continue work I yielded mid-turn: {next_slice}"

    def _successor_title(self, parent_text: str, parent_id: str, depth: int) -> str:
        return (f"{parent_text} — continuation (depth {depth})"
                if parent_text else f"continuation of {parent_id} (depth {depth})")

    def _create_successor_concern(self, parent_id: str, next_slice: str,
                                  truncated: bool = False) -> Optional[str]:
        """Create the successor agent_concern carrying next_slice as its
        instruction. Shared tail of the reactive (max_iters + synthesizer)
        and intentional (yield) continuation paths. Enforces the depth cap
        — successor chains can't run away regardless of route. `truncated`
        marks the reactive route, where the parent was cut off rather than
        choosing a boundary. Returns the new concern id, or None (missing
        parent, cap, empty slice)."""
        next_slice = (next_slice or '').strip()
        if not next_slice:
            return None
        if truncated:
            cause = (self._CUT_OFF_BY_NO_ACTION if getattr(self, '_react_no_action', False)
                     else self._CUT_OFF_BY_CAP)
            next_slice = cause + self._TRUNCATED_PARENT_PREAMBLE + next_slice
        parent = self.resource_manager.get_resource(parent_id)
        if not parent:
            return None
        parent_props = parent.get('properties') or {}
        parent_depth = int(parent_props.get('successor_depth', 0) or 0)
        if parent_depth >= _CONCERN_SUCCESSOR_MAX_DEPTH:
            logger.info(
                f"[{self.character_name}] successor cap reached for {parent_id} "
                f"(depth={parent_depth}); no successor created.")
            # The chain is being cut deliberately — a one-shot parent left
            # active would just re-fire the same capped work.
            if self._is_one_shot_concern(parent_props):
                self._satisfy_agent_concern(parent_id, via='depth_cap')
            return None
        # Successor inherits the parent's surface text + a depth tag so it
        # reads coherently in the active-concerns surface.
        parent_text = str(parent_props.get('content', '') or parent.get('text', '') or '').strip()
        new_depth = parent_depth + 1
        succ_text = self._successor_title(parent_text, parent_id, new_depth)
        # Successor: same kind as parent (agent_concern). Fast rhythm
        # so the remainder runs promptly. Pre-loaded activation so it
        # fires on the next tick without waiting for full growth from
        # 0 — successors carry the parent's not-quite-finished work.
        new_id = self._add_agent_concern(
            text=succ_text,
            # Inherit the parent's counterpart: a chain continues the
            # conversation it started in.
            entity=str(parent_props.get('entity') or 'User'),
            provenance='inferred',
            seed=False, name='',
            rhythm_hours=1, rhythm_source='urgency',
            instruction=next_slice,
            skip_recurrence=True,
            category='one_shot',
            extra_properties={
                'successor_of': parent_id,
                'successor_depth': new_depth,
                # Prime AT threshold so the next tick fires it (≤ tick
                # interval). Previously primed 0.1 below to avoid
                # re-firing in the same tick window, which cost ~10min
                # of growth at rhythm_hours=1 — but the guard is already
                # structural: _handle_tick computes its fire list before
                # dispatching, so a concern spawned during a fire cannot
                # appear in that same tick's batch.
                'activation': _AGENT_CONCERN_FIRE_THRESHOLD,
                'system_spawned': True,
                # What is left of a claim check is still a claim check, and
                # the parent may be deleted before this one runs.
                'claim_check': bool(parent_props.get('claim_check')),
            },
            source_turn_seq=self._this_turn_seq(),
        )
        if not new_id:
            return None
        logger.info(
            f"[{self.character_name}] spawned successor concern {new_id} for "
            f"{parent_id} (depth {new_depth}): {next_slice[:120]!r}")
        # The successor carries the remainder: a one-shot parent left
        # active alongside it re-fires the same instruction and spawns
        # sibling successors (observed live 2026-07-17: one parent, five
        # same-depth children). Durable parents keep their rhythm.
        if self._is_one_shot_concern(parent_props):
            self._satisfy_agent_concern(parent_id, via='superseded')
        return new_id

    # ------------------------------------------------------------------
    # Delivery record — what this concern has actually said, to whom.
    #
    # Separate from WIP on purpose. WIP answers "where is the work up to"
    # and is rewritten by an LLM each fire, which is right for a running
    # summary and fatal for a delivery log: "I sent Bruce the HarnessX
    # paper" compresses to "Harness focus: HarnessX", which reads as scope
    # rather than as something already said, and the paper went out three
    # more times. This list is appended verbatim and never rewritten.
    #
    # It is also not the conversation history, which is a 20-turn recency
    # window — the repeats it has to catch were 34 and 70 turns apart, and
    # three days apart. Set membership, not recency.
    #
    # Rendered into the fire prompt as fact, not as a prohibition: a
    # status concern SHOULD repeat itself while the fault persists. What
    # to do about a repeat is each concern's instruction to say.
    # ------------------------------------------------------------------
    _SURFACED_KEEP = 12          # entries retained per concern
    _SURFACED_CHARS = 220        # head-cap per entry; a title lives up front

    def _record_surfaced(self, concern_id: str, entity: str,
                         reply: str) -> None:
        """Append what this fire said to the root concern's delivery log."""
        text = ' '.join(str(reply or '').split())
        if not text:
            return
        try:
            root_id = self._root_concern_id(concern_id)
            root = self.resource_manager.get_resource(root_id)
            if not root:
                return
            props = root.setdefault('properties', {})
            entries = props.get('surfaced')
            if not isinstance(entries, list):
                entries = []
            entries.append({
                'at': datetime.now(timezone.utc).isoformat(),
                'to': entity or '',
                'text': text[:self._SURFACED_CHARS],
            })
            props['surfaced'] = entries[-self._SURFACED_KEEP:]
        except Exception as e:
            logger.warning(
                f"[{self.character_name}] surfaced-record failed for "
                f"{concern_id}: {e}")

    def _surfaced_block(self, concern_id: str) -> str:
        """Render the delivery log for the fire prompt. '' when empty."""
        try:
            root = self.resource_manager.get_resource(
                self._root_concern_id(concern_id))
            entries = ((root or {}).get('properties') or {}).get('surfaced')
        except Exception as e:
            logger.warning(
                f"[{self.character_name}] surfaced-render failed for "
                f"{concern_id}: {e}")
            return ''
        if not isinstance(entries, list) or not entries:
            return ''
        lines = []
        for e in entries:
            if not isinstance(e, dict):
                continue
            when = str(e.get('at') or '')[:16].replace('T', ' ')
            who = str(e.get('to') or '?')
            lines.append(f"- [{when} → {who}] {e.get('text', '')}")
        if not lines:
            return ''
        return (
            "\n\nAlready said under this concern (verbatim, most recent "
            "last). This is a record of what I have actually delivered, "
            "not a rule: some concerns should repeat while a condition "
            "holds, others should not repeat at all. My procedure above "
            "says which.\n" + "\n".join(lines))

    def _note_cut_fire(self, concern_id: str, tools: List[str]) -> None:
        """Add one line to the root concern's work-in-progress note saying
        that a fire stopped for a waiting person and which steps it had
        carried out. Written by code, with no model call: the next fire is
        always given this note, and the line is what stops it repeating a
        step that had an effect (a message sent, a note written)."""
        try:
            root = self.resource_manager.get_resource(
                self._root_concern_id(concern_id))
            if not root:
                return
            props = root.setdefault('properties', {})
            now_iso = datetime.now(timezone.utc).isoformat()
            entry = (f"FIRE STOPPED ({now_iso[:16]} UTC): a person was waiting. "
                     f"Steps already carried out, not to be repeated: "
                     f"{', '.join(tools)}.")
            prev = str(props.get('wip', '') or '').strip()
            wip = (prev + "\n" + entry) if prev else entry
            props['wip'] = wip[-_CONCERN_WIP_MAX_CHARS:]
            props['wip_updated_at'] = now_iso
        except Exception as e:
            logger.warning(f"[{self.character_name}] could not note the cut "
                           f"fire on {concern_id}: {e}")

    def _triage_text(self, may_be_finished: bool) -> str:
        """What the model that judges whether a due concern should start a
        turn now is told."""
        text = (
            f"You are the autonomy triage step for the agent {self.character_name}. "
            "A standing concern's activation has crossed its fire threshold; "
            "before an autonomous work loop is spun up, judge whether acting "
            "NOW is actually warranted. Consider: is there anything new since "
            "the last fire, is the work already done (see work-in-progress), "
            "and would acting help?\n\n"
            "Weigh the evidence by its age. Work-in-progress and my own "
            "earlier defer reason are snapshots written at the last fire and "
            "may describe a world that has since moved on — in particular, "
            "work can be completed on a turn that was not a fire, which "
            "leaves those fields describing it as still pending. Anything "
            "labelled as measured now supersedes them. When a concern waits "
            "on a precondition, decide it from measured state, never from "
            "the fact that I said last time it had not happened yet.\n\n"
            "Respond ONLY with JSON, no prose, no markdown. Shapes:\n"
            "  {\"verdict\": \"fire\"}                          ← act now\n"
            "  {\"verdict\": \"defer\", \"reason\": \"<short>\"}  ← not now; re-ask later or on new evidence\n"
            "  {\"verdict\": \"reset\", \"reason\": \"<short>\"}  ← nothing needed this cycle; reset the pressure clock"
        )
        if may_be_finished:
            text += (
                "\n  {\"verdict\": \"finished\", \"reason\": \"<short>\"}  ← everything the concern asks for has been done, "
                "and it does not ask to keep watching; the agent is asked to close it. A watch that has found nothing yet "
                "is not finished, and neither is work waiting on someone or on a date.")
        return text

    def _wip_text(self) -> str:
        """What the model that rewrites the notes on a concern is told."""
        return (
            "You maintain the work-in-progress (WIP) note for a standing "
            f"concern of the agent {self.character_name}. The concern just "
            "fired an autonomous work loop. Rewrite the WIP as a running "
            "summary of accumulated findings and open threads that the "
            "NEXT fire should know: what's been established, what's "
            "pending, what to not redo. Drop items that are stale or "
            "resolved. If this fire left a genuine unfinished arc — a "
            "lead worth pursuing, a question raised but not answered, "
            "work blocked on something — end the WIP with one line "
            "starting exactly 'NEXT: ' stating the single most promising "
            "next step. If nothing is genuinely pending, omit the NEXT "
            "line entirely — do not invent one. Then end with one line "
            "starting exactly 'EXPECT: ' — one sentence saying what you "
            "expect to find on this concern's dimension the next time it "
            "is looked at, so a later look can tell whether something "
            "changed. Always present, last line. Max 200 words. Output "
            "the WIP text only — no preamble, no headers."
        )

    def _update_concern_wip(self, concern_id: str, fire_text: str,
                            log: List[Tuple[str, str]], reply: str,
                            exit_reason: str) -> None:
        """Rewrite the root concern's work-in-progress summary after an
        autonomous fire. One LLM call: previous WIP + this fire's log
        tail + reply → updated running summary. Runs on the post-turn
        executor so it never blocks the inbox loop; persists when done
        so WIP survives a restart. Failures log and stop — a missed WIP
        update just means the next fire starts from the previous one."""
        try:
            root_id = self._root_concern_id(concern_id)
            root = self.resource_manager.get_resource(root_id)
            if not root:
                logger.info(
                    f"[{self.character_name}] WIP update skipped: concern "
                    f"{root_id} no longer exists")
                return
            props = root.setdefault('properties', {})
            prev_wip = str(props.get('wip', '') or '').strip()
            # Fire-side expectation check (2026-09-08, reviewed by Jill on
            # turn 3585). The previous fire's EXPECT line predicts what
            # this fire finds, and this call is the only place the two
            # sit in one prompt: the post-turn reflection (stage 8) never
            # runs on a fire. Read without the freshness rule — a late
            # fire still tests the expectation written for it.
            #
            # Only the root's own fire checks. A yield continuation is a
            # hop of the same fire minutes later, and its rewrite would
            # test the EXPECT the previous hop just wrote: 15 of 67 fire
            # rows by 2026-09-10 were such hops, one of them a "violated"
            # against a time that had not yet happened. Agreed with Jill.
            prev_expect = self.expect_text(prev_wip) if concern_id == root_id else None
            tail = log[-10:] if len(log) > 10 else log
            summary = "\n".join(f"{label}: {content[:300]}" for label, content in tail)
            sys_msg = self._wip_text()
            if prev_expect:
                sys_msg += (
                    " The previous WIP ends with an EXPECT line: what the "
                    "last fire expected this fire to find. Immediately before "
                    "the new EXPECT line, write one line starting exactly "
                    "'CHECK: ' in the form 'CHECK: <verdict>; <direction>; "
                    "<evidence>'. verdict is 'held' if this fire's log and "
                    "output showed the expectation holding, 'violated' if "
                    "they showed otherwise, 'unclear' if they did not bear on "
                    "it — judge only from what is in this prompt. direction "
                    "is 'aversive' when a violation is something wrong on "
                    "this concern's dimension, 'appetitive' when it is "
                    "something better than expected, otherwise 'neutral'. "
                    "evidence is one sentence from this fire."
                )
            user_msg = (
                f"Concern: {str(props.get('content', '') or '').strip()}\n\n"
                f"Previous WIP:\n{prev_wip or '(none)'}\n\n"
                f"This fire's instruction: {fire_text}\n"
                f"Exit: {exit_reason}\n"
                f"Working log (last entries):\n{summary}\n\n"
                f"Final output of this fire:\n{(reply or '').strip()[:1000]}"
            )
            # Thinking off, stated. This is a rewrite of a 200-word note
            # from material already in the prompt. On a local server
            # reasoning_effort='none' sends enable_thinking=false; on a
            # cloud route with a declared baseline the backend sends 'low'
            # instead, the smallest value the route accepts. This used to
            # rely on the container defaulting thinking off. Jill's
            # container does not: with the field omitted this call spent
            # all 1,024 tokens on reasoning and returned "" in 100 of 134
            # calls between 2026-11-02 and 2026-11-05.
            new_wip = self.backend.chat(
                [{'role': 'system', 'content': sys_msg},
                 {'role': 'user', 'content': user_msg}],
                max_tokens=1024, cot_profile='none',
                reasoning_effort='none')
            new_wip = (new_wip or '').strip()
            if not new_wip:
                logger.warning(
                    f"[{self.character_name}] WIP update produced empty "
                    f"summary for {root_id}; keeping previous WIP")
                return
            if prev_expect:
                new_wip, check = self.parse_check_line(new_wip)
                self._log_fire_expectation_check(root_id, props, prev_expect, check)
                if not new_wip:
                    logger.warning(
                        f"[{self.character_name}] WIP update for {root_id} was "
                        f"only a CHECK line; keeping previous WIP")
                    return
            props['wip'] = new_wip[:_CONCERN_WIP_MAX_CHARS]
            props['wip_updated_at'] = datetime.now(timezone.utc).isoformat()
            self._persist_to_disk()
            logger.info(
                f"[{self.character_name}] WIP updated for {root_id} "
                f"({len(props['wip'])} chars)")
        except Exception as e:
            logger.warning(
                f"[{self.character_name}] _update_concern_wip failed for "
                f"{concern_id}: {e}")


def _repeat_violation(prev: Optional[Dict[str, Any]]) -> bool:
    """True when a concern's previous logged check was also 'violated'.
    A second violation in a row means the expectation is wrong, not the
    world: the Ramana concern's EXPECT drifted from "a random saying" to
    "a saying about tracing the I-thought", so a random draw violated it
    most fires, and each bump would have brought the next fire sooner
    (the ratchet Jill predicted on turn 3585, seen in the shadow rows by
    2026-09-10). No bump on a repeat; activation still moves on its
    rhythm."""
    return bool(prev) and prev.get('verdict') == 'violated'


def last_expectation_rows(path) -> Dict[str, Dict[str, Any]]:
    """The most recent row per concern_id in an expectation_checks.jsonl,
    or {} when the file is absent. Pure."""
    from utils.file_utils import read_jsonl
    out: Dict[str, Dict[str, Any]] = {}
    for r in read_jsonl(path):
        if r.get('concern_id'):
            out[str(r['concern_id'])] = r
    return out


def matching_candidate_rows(path, text: str, days: int = 7, embed=None,
                            threshold: float = _CONCERN_RECURRENCE_THRESHOLD,
                            promoted: bool = False) -> List[Dict[str, Any]]:
    """The candidate rows of the last `days` days that say the same thing
    as `text`, in file order, including the row for `text` itself. With
    `embed` (a callable from a list of strings to a matrix of unit-length
    vectors) two rows are the same when their cosine similarity is at or
    over `threshold`, the concern collections' own recurrence rule; without
    it, when they match after lowercasing and collapsing whitespace. With
    `promoted`, the rows considered are instead the would_promote rows that
    carry a concern_id: the times this theme already became or merged into
    a concern, each row naming which. Pure."""
    from utils.file_utils import read_jsonl
    key = ' '.join((text or '').lower().split())
    since = datetime.now(timezone.utc) - timedelta(days=days)
    rows: List[Dict[str, Any]] = []
    texts: List[str] = []
    for row in read_jsonl(path):
        if promoted:
            if not row.get('concern_id') or 'would_promote' not in row:
                continue
        elif 'would_promote' in row:
            continue
        ts = row.get('ts')
        try:
            when = datetime.fromisoformat(str(ts).replace('Z', '+00:00')) if ts else None
        except ValueError:
            when = None
        if when is not None and when.tzinfo is None:
            when = when.replace(tzinfo=timezone.utc)
        if when is not None and when < since:
            continue
        t = str(row.get('would_promote' if promoted else 'text') or '').strip()
        if t:
            rows.append(row)
            texts.append(t)
    if not texts:
        return []
    if embed is not None:
        try:
            vecs = embed([text] + texts)
            import numpy as _np
            m = _np.asarray(vecs, dtype=float)
            norms = _np.linalg.norm(m, axis=1, keepdims=True)
            norms[norms == 0] = 1.0
            m = m / norms
            sims = m[1:] @ m[0]
            return [r for r, sim in zip(rows, sims) if sim >= threshold]
        except Exception as e:                                     # noqa: BLE001
            logger.warning(f"candidate recurrence: embedding failed ({e}); using text equality")
    return [r for r, t in zip(rows, texts) if ' '.join(t.lower().split()) == key]


def candidate_recurrence(path, text: str, days: int = 7, embed=None,
                         threshold: float = _CONCERN_RECURRENCE_THRESHOLD,
                         promoted: bool = False) -> int:
    """How many candidate rows say the same thing as `text`; see
    matching_candidate_rows for the rule and the `promoted` variant. Pure."""
    return len(matching_candidate_rows(path, text, days, embed, threshold, promoted))

