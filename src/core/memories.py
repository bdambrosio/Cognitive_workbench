"""Long-term memories (FAISS-indexed Collection) — MemoriesMixin for
ChatLoop, moved verbatim from chat_loop.py in the 2026-06 mixin refactor."""

from __future__ import annotations

import json
import logging
import re
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

logger = logging.getLogger('chat_loop')

# Per-character collection holding episodic specifics across conversations.
# Auto-RAG searches this on every turn; post-turn reflection writes to it.
_MEMORIES_COLLECTION_NAME = "memories"

# Memory subtype, stored on the note's `properties.category`. Distinct from
# the existing `properties.kind="memory"` discriminator (which says what
# class of note this is — memory vs companion_state vs web_search etc).
# Reflection picks one per memory; default is `fact`. Unknown values from
# the model are coerced to `fact` rather than dropped.
_MEMORY_CATEGORIES = ('fact', 'preference', 'commitment')

# The fields that hold a memory's state. Every change of state goes through
# apply_memory_state, so each path leaves the same fields and logs the same
# event names: the write-time revision check, the `memory` tool, and the
# offline scripts.
_STATE_FIELDS = ('superseded_by', 'superseded_at', 'superseded_by_pass',
                 'retired', 'retired_at', 'retired_reason', 'flagged_by', 'flagged_at')
_STATE_EVENTS = {'supersede': 'superseded', 'retire': 'retired',
                 'keep': 'flag_kept', 'restore': 'restored'}


def stored_time(text: Any) -> datetime:
    """A time kept with a Note. create_note writes `created_at` as local time
    without a zone; every other time has its zone. Raises if it is neither."""
    return datetime.fromisoformat(str(text)).astimezone()


def memory_is_live(props: Optional[Dict[str, Any]]) -> bool:
    """A memory that is neither superseded nor retired, and so is recalled."""
    return not (props and (props.get('superseded_by') or props.get('retired')))


def apply_memory_state(props: Dict[str, Any], op: str, by: Optional[str] = None,
                       reason: str = '') -> Dict[str, Any]:
    """Change one memory's state in place, and return the event recording
    the change and the state it replaced (without ts, character, trigger).

    `op` is 'supersede' (by another memory), 'retire', 'keep' (the flag is
    cleared and the memory stays as it is) or 'restore' (undo a supersede or
    retire). Every op clears the flag: a superseded, retired or kept memory
    has nothing left to flag, and a restored one starts clean. The caller
    validates; this only applies."""
    now = datetime.now(timezone.utc).isoformat()
    before = {k: props[k] for k in _STATE_FIELDS if props.get(k) not in (None, '', [])}
    props.pop('flagged_by', None)
    props.pop('flagged_at', None)
    if op == 'supersede':
        props['superseded_by'], props['superseded_at'] = by, now
    elif op == 'retire':
        props.update(retired=True, retired_at=now, retired_reason=reason)
    elif op == 'restore':
        for k in _STATE_FIELDS:
            props.pop(k, None)
    event: Dict[str, Any] = {'event': _STATE_EVENTS[op], 'reason': reason, 'before': before}
    if by:
        event['superseded_by'] = by
    return event


def needed_memories_messages(agent: str, sender: str, previous_exchange: str,
                             message: str, texts: List[str]) -> List[Dict[str, str]]:
    """The request that asks which of the nearest memories a turn needs.
    `texts` are shown as m1, m2, ... in the order given. The wording is the
    one measured on 2026-12-08 (docs/proposals/2026-12-08-recall-judge.md),
    with the agent's and the sender's names filled in."""
    n = len(texts)
    sys_msg = (
        f"You choose which stored memories a chat agent named {agent} should be "
        f"shown before answering a message from {sender}.\n\n"
        f"You are given what {sender} and {agent} said just before, {sender}'s new "
        f"message, and {n} stored memories with ids m1 to m{n}. The memories were "
        "found by similarity to the message, and most of them are expected to be "
        "of no use.\n\n"
        f"A memory is needed when it states something {agent} would use to answer "
        "this message correctly: a fact the answer depends on, a preference or "
        f"rule from {sender} that applies to this specific message, or an earlier "
        "decision that the answer would otherwise contradict or repeat.\n\n"
        "A memory is not needed when it is about the same subject but the message "
        "could be answered equally well without it, or when it only repeats what "
        "the previous exchange already says.\n\n"
        "Return the ids of the needed memories, at most three, most needed first. "
        "Return an empty list when none is needed; that is the usual case. Answer "
        'with JSON only: {"needed": ["m4"]}')
    listing = "\n".join(f"m{i}: {t}" for i, t in enumerate(texts, 1))
    user_msg = (f"PREVIOUS EXCHANGE\n{previous_exchange or '(none)'}\n"
                f"NEW MESSAGE FROM {sender}\n{message}\n\nMEMORIES\n{listing}")
    return [{'role': 'system', 'content': sys_msg},
            {'role': 'user', 'content': user_msg}]


# Memory text longer than this is cut at a word boundary and the cut is
# logged. The prompt states the same limit, so a cut means the model
# ignored it.
_MEMORY_TEXT_LIMIT = 300


class MemoriesMixin:
    """Mixin for ChatLoop — moved verbatim from chat_loop.py."""

    # ------------------------------------------------------------------
    # Long-term memory — per-character "memories" Collection.
    # Notes carry kind=memory + entity; the Collection is FAISS-indexed so
    # `search_collection` returns ranked chunks. add_to_collection
    # auto-updates the index for indexed Collections.
    # ------------------------------------------------------------------

    def _init_memories(self) -> None:
        """Get-or-create the memories Collection, mark it persistent, ensure
        it has a semantic index. Idempotent: safe across restarts because
        load_from_file restores named_collections, and index_collection is
        a no-op for already-indexed collections."""
        try:
            cid = self.resource_manager.named_collections.get(_MEMORIES_COLLECTION_NAME)
            if not cid:
                success, cid, err, _ = self.resource_manager.create_collection(
                    self.character_name, [], "list", "chat-loop", "",
                    _MEMORIES_COLLECTION_NAME,
                    {"kind": "memories"},
                )
                if not success or not cid:
                    logger.warning(f"[{self.character_name}] create memories collection failed: {err}")
                    return
            self.resource_manager.mark_persistent(cid, self.character_name)
            self.resource_manager.index_collection(self.character_name, cid, index_type='semantic')
            self._memories_collection_id = cid
        except Exception as e:
            logger.warning(f"[{self.character_name}] _init_memories failed: {e}")

    # ------------------------------------------------------------------
    # Supersession at write time.
    #
    # Reflection is told not to re-emit a memory we already hold, but the
    # "## Existing memories" list it checks against is that turn's recall
    # top-k — so it is structurally blind to a near-duplicate that did not
    # happen to be recalled. Measured 2026-08-17 over 223 memories: 13% of
    # the store is redundant text, and 39% of recalling turns spend one of
    # their three slots on a near-duplicate (the user's name x4).
    #
    # The gate is at write because there is no removal path afterwards.
    # delete_resource only marks the note-level indexer; search_collection
    # reads the per-collection chunk store, which nothing removes from and
    # which add_to_collection only appends to. A deleted memory is still
    # recallable. Hence the soft-delete below: _recall already dereferences
    # the source note for category/created_at, so a `superseded_by`
    # property there is honoured immediately with no index surgery.
    # Reclaiming the chunks needs an offline rebuild.
    _MEMORY_SIMILAR_THRESHOLD = 0.80    # matches _CONCERN_RECURRENCE_THRESHOLD
    # The contradiction check (2026-12-02). A correction
    # is usually worded differently from the claim it corrects, so it is
    # compared with several neighbours at a lower score than the revision
    # gate above. Measured on her store: 5 of 6 uncaught corrections in a
    # sample of 120 memories lay within the 5 nearest at 0.70 or more
    # (docs/proposals/2026-12-02-behavior-acquisition-step1-corrections.md).
    _CONTRADICTION_THRESHOLD = 0.70
    _CONTRADICTION_NEIGHBOURS = 5
    # ------------------------------------------------------------------

    def _find_similar_memory(self, text: str,
                             entity: str = "") -> Optional[Tuple[str, str]]:
        """Top existing memory similar enough to `text` to be the same
        fact, as (note_id, its current text). None on miss. Skips notes
        already superseded — a chain should point at the live one.

        Same-entity only, and that is load-bearing rather than tidiness.
        "The user's name is Lee" (learned with one peer) and "The user's
        name is Ben" (learned with another) are one edit apart in text and
        score as the same fact, but they are two facts about two people —
        and the judge, asked which supersedes which, will pick the newer.
        A cleanup pass did exactly that on 2026-08-17 and left the agent
        believing the user had been renamed. Sameness of subject is
        structural here; it does not need a probe and must not depend on
        one."""
        if not self._memories_collection_id or not text:
            return None
        try:
            with self._faiss_lock:
                ok, results, _ = self.resource_manager.search_collection(
                    self.character_name, self._memories_collection_id, text,
                    mode='semantic', limit=1,
                    threshold=self._MEMORY_SIMILAR_THRESHOLD)
            if not ok or not results or not isinstance(results[0], dict):
                return None
            note_id = (results[0].get('metadata') or {}).get('source_note_id')
            if not note_id:
                return None
            note = self.resource_manager.get_resource(note_id)
            if not note:
                return None
            props = note.get('properties') or {}
            if not memory_is_live(props):
                return None
            if (props.get('entity') or '') != (entity or ''):
                return None
            existing = str(props.get('content', '') or '').strip()
            return (note_id, existing) if existing else None
        except Exception as e:
            logger.warning(
                f"[{self.character_name}] similar-memory lookup failed: {e}")
            return None

    def _memory_relation(self, new_text: str, existing_text: str) -> str:
        """How a new memory relates to the near-identical one already held:
        'restatement', 'revision', or 'distinct'.

        Similarity cannot decide this — "User is 79 years old" and "User is
        80 years old" score nearly identically to a pair of verbatim
        duplicates, and the right handling is opposite in each case. So it
        is a meaning question, asked as one. Fails open to 'distinct',
        which is today's behaviour: write it and keep both.
        """
        sys_msg = ("You compare two statements a system has recorded about "
                   "the same subject. Answer with exactly one word.")
        user_msg = (
            "HELD is a fact already stored. NEW is about to be stored.\n\n"
            f"HELD:\n{existing_text}\n\nNEW:\n{new_text}\n\n"
            "Answer with one word:\n"
            "restatement — NEW says the same thing as HELD and adds "
            "nothing; storing it would only duplicate.\n"
            "revision — NEW is the same fact with a changed or corrected "
            "value, so HELD is now out of date (an age that went up, a "
            "setting that changed, a plan replaced).\n"
            "distinct — NEW carries something HELD does not; both are "
            "worth keeping.\n\n"
            "Two statements about DIFFERENT subjects are always distinct, "
            "however alike they read. A fact about one person is never a "
            "revision of the same fact about another person.")
        try:
            raw = self.backend.chat(
                [{'role': 'system', 'content': sys_msg},
                 {'role': 'user', 'content': user_msg}],
                max_tokens=8, cot_profile='none',
                # See the process_text probe: eight tokens cannot carry a
                # thinking channel, and this one fails open by keeping both
                # memories, so a baseline would quietly restore the
                # duplication it exists to prevent.
                reasoning_effort='none')
        except Exception as e:
            logger.warning(
                f"[{self.character_name}] memory-relation probe failed: {e}; "
                f"keeping both")
            return 'distinct'
        verdict = (raw or '').strip().strip('.`"\'').lower()
        for known in ('restatement', 'revision', 'distinct'):
            if verdict.startswith(known):
                return known
        logger.warning(
            f"[{self.character_name}] memory-relation probe returned "
            f"{verdict[:40]!r}, no verdict; keeping both")
        return 'distinct'

    def _set_memory_state(self, note_id: str, op: str, by: Optional[str] = None,
                          reason: str = '', trigger: str = '') -> Optional[Dict[str, Any]]:
        """Apply one change of state to a memory note and log it to
        memories.jsonl. Returns the logged event, or None when the note is
        missing. _recall skips superseded and retired memories, so the
        effect is immediate; the chunks stay in the collection store."""
        note = self.resource_manager.get_resource(note_id)
        if not note:
            return None
        event = apply_memory_state(note.setdefault('properties', {}), op, by, reason)
        event.update(note_id=note_id, trigger=trigger)
        self._write_memory_event(event)
        return event

    def _mark_superseded(self, note_id: str, by_note_id: str) -> None:
        """The write-time revision check found that a new memory states the
        same fact with a changed value."""
        self._set_memory_state(note_id, 'supersede', by=by_note_id,
                               reason='the same fact with a changed value',
                               trigger='write-time revision check')

    def _contradiction_candidates(self, note_id: str, text: str,
                                  skip: Optional[str],
                                  before: Optional[str] = None) -> List[Tuple[str, str, str]]:
        """The nearest live memories, as (note_id, text, entity), nearest first, at
        most _CONTRADICTION_NEIGHBOURS. Any `entity`: it records the channel
        a memory came from, not what it is about, so the judge decides
        whether two memories concern the same thing. A wrong flag hides
        nothing and is cleared with `keep`.
        `before` (a created_at value) keeps only memories written earlier;
        the one-time pass over the existing store uses it, so each memory
        is compared only with those it could correct."""
        with self._faiss_lock:
            ok, results, _ = self.resource_manager.search_collection(
                self.character_name, self._memories_collection_id, text,
                mode='semantic', limit=self._CONTRADICTION_NEIGHBOURS * 3,
                threshold=self._CONTRADICTION_THRESHOLD)
        if not ok or not results:
            return []
        out: List[Tuple[str, str, str]] = []
        seen = {note_id, skip}
        for r in results:
            nid = ((r or {}).get('metadata') or {}).get('source_note_id')
            if not nid or nid in seen:
                continue
            seen.add(nid)
            props = (self.resource_manager.get_resource(nid) or {}).get('properties') or {}
            if not memory_is_live(props):
                continue
            if before and str(props.get('created_at') or '') >= before:
                continue
            held = str(props.get('content') or '').strip()
            if held:
                out.append((nid, held, str(props.get('entity') or '')))
            if len(out) >= self._CONTRADICTION_NEIGHBOURS:
                break
        return out

    def _flag_contradictions(self, note_id: str, text: str, entity: str = '',
                             skip: Optional[str] = None,
                             before: Optional[str] = None) -> List[str]:
        """Flag the older memories that a newly written one may correct.

        A flag does not hide anything (2026-12-02): a wrong verdict
        that hid a true memory would be the silent absence this exists to
        remove. A flagged memory is shown at recall with the memory that
        may correct it, and she settles it with the `memory` tool. Returns
        the ids flagged. Fails open: no flag."""
        try:
            held = self._contradiction_candidates(note_id, text, skip, before)
        except Exception as e:
            logger.warning(f"[{self.character_name}] contradiction search failed: {e}")
            return []
        if not held:
            return []
        def said(e):
            return f"(from a conversation with {e or 'an unknown party'})"
        listing = "\n".join(f"{i}. {said(e)} {h}" for i, (_, h, e) in enumerate(held, 1))
        sys_msg = ("You compare statements an agent has recorded in its memory. "
                   "Answer only with numbers separated by commas, or with the word none.")
        user_msg = (
            "NEW is a memory just stored. HELD are older memories on a similar "
            f"subject.\n\nNEW:\n{said(entity)} {text}\n\nHELD:\n{listing}\n\n"
            "Each memory names the conversation it came from. Words such as \"the "
            "user\" or \"you\" refer to the other party in that conversation, so two "
            "memories from different conversations can be about different people, "
            "and then both can be true.\n\n"
            "Which HELD memories does NEW make unreliable for what they would be "
            "recalled for? Count a HELD memory only if NEW and it cannot both be true "
            "as written, or NEW says that what it states was withdrawn, replaced or "
            "wrong. Two statements about different events, items, steps or dates "
            "can both be true, and so can a statement and a later development of it; "
            "do not count those. Most NEW memories make no HELD memory unreliable. "
            "Answer with their numbers, or none.")
        try:
            raw = self.backend.chat(
                [{'role': 'system', 'content': sys_msg},
                 {'role': 'user', 'content': user_msg}],
                max_tokens=16, cot_profile='none',
                # As for _memory_relation: a short answer leaves no room for a
                # thinking channel, and failing open only leaves no flag.
                reasoning_effort='none')
        except Exception as e:
            logger.warning(f"[{self.character_name}] contradiction probe failed: {e}; no flag")
            return []
        # Only an answer that is wholly numbers or "none" counts. Digits
        # anywhere else (a reasoning prefix the backend failed to strip, a
        # sentence) would otherwise become flags.
        answer = (raw or '').rsplit('</think>', 1)[-1].strip().rstrip('.').strip()
        if not re.fullmatch(r'(?i)none|\d+(\s*,\s*\d+)*', answer):
            if answer:
                logger.warning(f"[{self.character_name}] contradiction probe answer "
                               f"{answer[:40]!r} is not numbers or none; no flag")
            return []
        picked = sorted({int(n) for n in re.findall(r'\d+', answer)
                         if 1 <= int(n) <= len(held)})
        flagged: List[str] = []
        now = datetime.now(timezone.utc).isoformat()
        with self._faiss_lock:
            for n in picked:
                old_id = held[n - 1][0]
                note = self.resource_manager.get_resource(old_id)
                if not note:
                    continue
                props = note.setdefault('properties', {})
                by = list(props.get('flagged_by') or [])
                if note_id not in by:
                    by.append(note_id)
                props['flagged_by'] = by
                props['flagged_at'] = now
                flagged.append(old_id)
        for old_id in flagged:
            logger.info(f"[{self.character_name}] memory {note_id} may correct {old_id}; flagged")
            self._write_memory_event({'event': 'flagged', 'note_id': old_id,
                                      'flagged_by': note_id, 'trigger': 'contradiction check'})
        return flagged

    def _flag_for(self, note_id: Optional[str]) -> Optional[Dict[str, str]]:
        """For a flagged memory, the newest live memory that may correct it,
        as {'by', 'text', 'day'}; None when it has none. A flagging memory
        that was itself superseded is followed to its replacement, which
        restates the correction; one that was retired drops the flag."""
        if not note_id:
            return None
        props = (self.resource_manager.get_resource(note_id) or {}).get('properties') or {}
        for by in reversed(props.get('flagged_by') or []):
            seen = set()
            while by and by not in seen:
                seen.add(by)
                bp = (self.resource_manager.get_resource(by) or {}).get('properties') or {}
                if not bp or bp.get('retired'):
                    break
                if not bp.get('superseded_by'):
                    if by != note_id:
                        flag = {'by': by, 'text': str(bp.get('content') or '').strip(),
                                'day': str(bp.get('created_at') or '')[:10]}
                        # From a different conversation, "the user" in one
                        # may be another person than in the other; say so.
                        if (bp.get('entity') or '') != (props.get('entity') or ''):
                            flag['with'] = (bp.get('entity') or 'an unknown party',
                                            props.get('entity') or 'an unknown party')
                        return flag
                    break
                by = bp.get('superseded_by')
        return None

    def _remember(self, text: str, entity: str = "",
                  category: str = 'fact',
                  polarity: str = 'positive',
                  source_turn_seq: Optional[int] = None) -> Optional[str]:
        """Persist one memory string into the memories Collection. Returns
        the new note_id, or None on failure. `category` is one of
        _MEMORY_CATEGORIES; unknown values coerce to 'fact'. `polarity`
        is 'positive' (default) or 'negative' — negatives are explicit
        rejections / dispreferences. `source_turn_seq` is the turn it comes
        from; by default the last one ended.

        Held under _faiss_lock for the FAISS-touching span (create_note
        indexes the new note, add_to_collection updates the memories
        collection's vector store). Without the lock, a concurrent
        _recall in the main thread could race a background _remember
        and corrupt the FAISS index.
        """
        if not self._memories_collection_id:
            return None
        text = (text or "").strip()
        if not text:
            return None
        if category not in _MEMORY_CATEGORIES:
            category = 'fact'
        if polarity not in ('positive', 'negative'):
            polarity = 'positive'
        # Supersession gate. Only consulted when something close enough to
        # be the same fact already exists, so the common path (a genuinely
        # new memory) costs one vector search and no LLM call.
        prior = self._find_similar_memory(text, entity)
        prior_id: Optional[str] = None
        if prior:
            prior_id, prior_text = prior
            relation = self._memory_relation(text, prior_text)
            if relation == 'restatement':
                logger.info(
                    f"[{self.character_name}] memory restates {prior_id}, "
                    f"not stored: {text[:80]!r}")
                self._write_memory_event({
                    'event': 'restatement_skipped',
                    'note_id': prior_id,
                    'text': text,
                    'category': category,
                    'polarity': polarity,
                    'entity': entity,
                    'source_turn_seq': source_turn_seq or getattr(self, '_turn_seq', None),
                    'trigger': 'reflection',
                })
                return prior_id
            if relation != 'revision':
                prior_id = None
        written: Optional[str] = None
        try:
            with self._faiss_lock:
                success, note_id, err, _ = self.resource_manager.create_note(
                    self.character_name, text, "text", "chat-loop", entity or "",
                    "",
                    {
                        "kind": "memory",
                        "category": category,
                        "polarity": polarity,
                        "entity": entity,
                        # Provenance: same turn pointer memories.jsonl
                        # records, kept on the note itself so audit tools
                        # can walk memory → reasoning_trace turn without
                        # the sidecar. (created_at is auto-stamped by
                        # create_note; passing it here was a silent drop.)
                        "source_turn_seq": source_turn_seq or getattr(self, '_turn_seq', None),
                    },
                )
                if not success or not note_id:
                    logger.warning(f"[{self.character_name}] memory create failed: {err}")
                    return None
                self.resource_manager.mark_persistent(note_id, self.character_name)
                ok, _, add_err = self.resource_manager.add_to_collection(
                    self._memories_collection_id, note_id, self.character_name)
                if not ok:
                    logger.warning(f"[{self.character_name}] memory add_to_collection failed: {add_err}")
                # Trace: append to memories.jsonl for provenance audit and
                # remember-subagent visibility. Trigger is hardcoded
                # 'reflection' since that's currently the sole writer; if
                # other writers appear (manual /recall, autonomous), pass
                # trigger as a parameter instead.
                # Retire the fact this one revises, now that its
                # replacement exists and has an id to point at.
                if prior_id:
                    self._mark_superseded(prior_id, note_id)
                    logger.info(
                        f"[{self.character_name}] memory {note_id} "
                        f"supersedes {prior_id}")
                event = {
                    'event': 'write',
                    'note_id': note_id,
                    'text': text,
                    'category': category,
                    'polarity': polarity,
                    'entity': entity,
                    'source_turn_seq': source_turn_seq or getattr(self, '_turn_seq', None),
                    'trigger': 'reflection',
                }
                if prior_id:
                    event['supersedes'] = prior_id
                self._write_memory_event(event)
                written = note_id
        except Exception as e:
            logger.warning(f"[{self.character_name}] _remember failed: {e}")
            return None
        # Outside the lock: the check makes a model call.
        if written:
            self._flag_contradictions(written, text, entity, skip=prior_id)
        return written

    def _recency_adjust(self, score: float, created_at_iso: Optional[str]) -> float:
        """Apply a saturating age penalty so recall ties break toward
        newer memories. Stable facts older than ~6 weeks lose at most
        ~20% of score; iteration-accumulation stops promoting outdated
        playbook revisions over fresh ones. Failure-tolerant: any
        parse/arithmetic error returns the raw score unchanged."""
        if not created_at_iso:
            return score
        try:
            import math
            t = stored_time(created_at_iso)
            age_days = max(
                0.0,
                (datetime.now(timezone.utc) - t).total_seconds() / 86400.0)
            factor = 1.0 - self._RECALL_RECENCY_MAX_PENALTY * (
                1.0 - math.exp(-age_days / self._RECALL_RECENCY_TAU_DAYS))
            return score * factor
        except Exception:
            return score

    def _recall(self, query: str, k: int = 3, threshold: float = 0.5,
                record_near_misses: bool = False
                ) -> List[Tuple[str, str, str, Optional[str], Optional[str]]]:
        """Semantic search over the memories Collection. Returns ranked
        (text, category, polarity, note_id, created_at, telemetry) tuples,
        highest score first. `telemetry` carries the arithmetic that chose
        this hit — see the comment at the return. Category is read from the source note's properties;
        pre-taxonomy memories without a category default to 'fact'.
        Polarity is 'positive' or 'negative'; pre-J memories without a
        polarity default to 'positive'. note_id/created_at are None when
        the chunk's source note is missing — they carry provenance
        (claim-level citation, recency display) and must survive to the
        prompt render and the reasoning trace, not die in this tuple.
        Empty list on miss / not yet indexed / any error.

        Re-ranks by recency-adjusted score: fetch up to 2*k candidates
        from FAISS, apply a saturating age penalty (see _recency_adjust),
        then return the top-k. Raw similarity still dominates — recency
        only flips ties within the same topical band.

        `record_near_misses` appends every above-threshold loser
        (`scored[k:]`) to <memory>/near_misses.jsonl. The turn path sets
        it; the reflection's dedupe search does not, since that search is
        about what to write, not what came close to being read. See
        near_miss_recurrent for why the losers are kept."""
        if not self._memories_collection_id or not query:
            return []
        try:
            fetch = max(k * 2, 6)
            with self._faiss_lock:
                ok, results, err = self.resource_manager.search_collection(
                    self.character_name, self._memories_collection_id, query,
                    mode='semantic', limit=fetch, threshold=threshold)
            if not ok or not results:
                return []
            scored: List[Tuple[float, str, str, str, Optional[str], Optional[str]]] = []
            for r in results:
                if not isinstance(r, dict):
                    continue
                doc = r.get('document')
                if not isinstance(doc, str) or not doc.strip():
                    continue
                # Map chunk back to source note for category + polarity +
                # created_at. Chunks store source_note_id in metadata (per
                # _index_note_chunks). Missing note → fall back to 'fact'
                # category, 'positive' polarity, no recency adjustment.
                # No lock needed for this lookup — get_resource is a dict
                # read, not a FAISS operation.
                cat = 'fact'
                pol = 'positive'
                created_at: Optional[str] = None
                meta = r.get('metadata') or {}
                note_id = meta.get('source_note_id')
                if note_id:
                    note = self.resource_manager.get_resource(note_id)
                    if note:
                        props = note.get('properties') or {}
                        # Withdrawn: either replaced by a later revision of
                        # the same fact (superseded_by), or retired outright
                        # as false with nothing to replace it (retired). The
                        # chunk is still in the collection store — nothing
                        # removes from it, see the supersession note above —
                        # so this dereference is the only place a retirement
                        # can take effect.
                        if not memory_is_live(props):
                            continue
                        raw = props.get('category')
                        if isinstance(raw, str) and raw in _MEMORY_CATEGORIES:
                            cat = raw
                        raw_pol = props.get('polarity')
                        if isinstance(raw_pol, str) and raw_pol in ('positive', 'negative'):
                            pol = raw_pol
                        ca = props.get('created_at')
                        if isinstance(ca, str):
                            created_at = ca
                base_score = float(r.get('score') or 0.0)
                adj = self._recency_adjust(base_score, created_at)
                scored.append((adj, doc.strip(), cat, pol, note_id or None,
                               created_at, base_score))
            scored.sort(key=lambda x: x[0], reverse=True)
            # TELEMETRY, AND ONLY WHAT WAS COMPUTED. Two components exist here
            # and two are reported: the embedding score FAISS returned, and the
            # multiplicative age factor _recency_adjust applied. There is no
            # concern boost and no preference weighting — category and polarity
            # are read for display grouping and never enter the ranking — so
            # neither is reported. A telemetry line naming a component the code
            # does not compute is a confident, checkable-looking claim about a
            # calculation that never ran.
            #
            # `runner_up` is the best candidate that did NOT make the cut, and
            # it is free: the losers are already ranked here and were simply
            # discarded. It is the best ABOVE-THRESHOLD loser, since FAISS
            # filtered at `threshold` before returning — when nothing else
            # cleared, there is no runner-up and the field says so rather than
            # being omitted, which would read as "no competition" instead of
            # "nothing else qualified".
            total = len(scored)
            runner_up = None
            if total > k:
                r_adj, _t, _c, _p, r_nid, _ca, r_emb = scored[k]
                runner_up = {'note_id': r_nid, 'final': round(r_adj, 4),
                             'emb': round(r_emb, 4), 'rank': k + 1}
            if record_near_misses and total > k:
                self._record_near_misses(scored[k:], k, total, query)
            out = []
            for i, (adj, text, cat, pol, nid, ca, emb) in enumerate(scored[:k], 1):
                factor = (adj / emb) if emb else 1.0
                out.append((text, cat, pol, nid, ca, {
                    'emb': round(emb, 4),
                    'age_factor': round(factor, 4),
                    'final': round(adj, 4),
                    'rank': i, 'of': total,
                    'runner_up': runner_up,
                    # A later memory may correct this one: shown with it,
                    # so she decides with both in view.
                    'flag': self._flag_for(nid),
                }))
            return out
        except Exception as e:
            logger.warning(f"[{self.character_name}] _recall failed: {e}")
            return []

    # How many of the nearest memories the second pass reads, and the most
    # it may keep. Ten is where the needed memory was found on 2026-12-06
    # (28 of 29); three is what the prompt showed before.
    _RECALL_JUDGE_CANDIDATES = 10
    _RECALL_JUDGE_KEEP = 3

    def _recall_for_message(self, query: str, sender: str, previous_exchange: str
                            ) -> List[Tuple[str, str, str, Optional[str], Optional[str]]]:
        """The memories to show on a turn someone sent: the ten nearest are
        read by one model call, which keeps those this message needs, at most
        three and possibly none. Same tuples as _recall.

        Similarity finds the needed memory but does not rank it first: graded
        2026-12-06, 28 of 29 needed memories were among the ten nearest and
        11 among the three shown. When the call fails or its answer cannot be
        read, this returns what _recall(k=3) returns, which is what was shown
        before this pass existed.

        Near misses are recorded for ranks 4 to 6 of the candidates read,
        leaving out any the pass kept, since a memory that was shown did not
        come close to being shown. The candidates are ranked over a wider
        fetch than _recall(k=3) uses, so these are not always the rows it
        would have written."""
        import random
        import time
        from utils.json_utils import repair_json_string
        cands = self._recall(query, k=self._RECALL_JUDGE_CANDIDATES)
        # What the prompt says when nothing is shown: None when no selection
        # was made, else how many memories were read.
        self._recall_read_none_kept = None
        if not cands:
            return []
        order = list(range(len(cands)))
        random.shuffle(order)   # as measured: the order shown says nothing about rank
        picked: Optional[List[int]] = None
        started = time.time()
        try:
            raw = self.backend.chat(
                self._which_memories(sender, previous_exchange, query,
                                     [cands[j][0] for j in order]),
                max_tokens=4096, cot_profile='none') or ''
            answer = raw.rsplit('</think>', 1)[-1]
            body = answer[answer.find('{'):answer.rfind('}') + 1]
            parsed = repair_json_string(body) if body else None
            ids = parsed.get('needed') if isinstance(parsed, dict) else None
            # Every entry must be one of the ids shown. An answer with an
            # entry that is not is unreadable as a whole: dropping the entry
            # would show her nothing and record that the pass kept none.
            nums = [re.fullmatch(r'm(\d+)', str(i).strip()) for i in ids] \
                if isinstance(ids, list) else [None]
            if all(m and 1 <= int(m.group(1)) <= len(order) for m in nums):
                picked = []
                for m in nums:
                    j = order[int(m.group(1)) - 1]
                    if j not in picked:
                        picked.append(j)
                picked = picked[:self._RECALL_JUDGE_KEEP]
            else:
                logger.warning(f"[{self.character_name}] recall pass answer "
                               f"{answer.strip()[:60]!r} is not a list of the ids shown; "
                               f"showing the three nearest")
        except Exception as e:
            logger.warning(f"[{self.character_name}] recall pass failed: {e}; "
                           f"showing the three nearest")
        if picked is None:
            return self._recall(query, k=3, record_near_misses=True)
        if not picked:
            self._recall_read_none_kept = len(cands)
        from utils.file_utils import append_jsonl
        for j, (_t, _c, _p, nid, _ca, tel) in enumerate(cands):
            if 3 <= j < 6 and j not in picked and nid:
                append_jsonl(self._near_misses_path(),
                             {'note_id': nid, 'final': tel['final'], 'emb': tel['emb'],
                              'rank': tel['rank'], 'of': tel['of'],
                              'query_head': (query or '')[:80]},
                             character=self.character_name)
        out = []
        for j in picked:
            text, cat, pol, nid, ca, tel = cands[j]
            # The prompt's "closest not shown" line describes a cut by score.
            # Here the cut was made by the pass, so there is no such line.
            out.append((text, cat, pol, nid, ca,
                        dict(tel, runner_up=None,
                             kept={'n': len(picked), 'read': len(cands)})))
        logger.info(f"[{self.character_name}] recall pass kept {len(out)} of "
                    f"{len(cands)}: ranks {[cands[j][5]['rank'] for j in picked]}, "
                    f"{time.time() - started:.1f}s")
        return out

    # ---- near misses ----------------------------------------------------
    #
    # A memory that ranks just below the cutoff is discarded at turn end,
    # and the discarding loses a signal: a memory that comes close three
    # times in a week without being used is something the agent keeps
    # almost thinking of. It is one of
    # two places an agent's own concerns could come from (2026-09-07). The rows are the raw
    # record; the count is derived at read time, never stored, per the
    # capture principle in disposition.py.

    def _near_misses_path(self) -> 'Path':
        return self._memory_dir() / 'near_misses.jsonl'

    def _record_near_misses(self, losers, k: int, total: int, query: str) -> None:
        from utils.file_utils import append_jsonl
        path = self._near_misses_path()
        for i, (adj, _text, _cat, _pol, nid, _ca, emb) in enumerate(losers, k + 1):
            if not nid:
                continue
            append_jsonl(path, {'note_id': nid, 'final': round(adj, 4),
                                'emb': round(emb, 4), 'rank': i, 'of': total,
                                'query_head': (query or '')[:80]},
                         character=self.character_name)

    def _near_miss_recurrent(self, days: int = 7, min_count: int = 3,
                             limit: int = 5) -> List[Tuple[str, int, str]]:
        """(note_id, count, text) for memories that came close at least
        `min_count` times in the last `days` days and are not withdrawn.
        Text is dereferenced through the resource manager, as _recall does."""
        rows = near_miss_recurrent(self._near_misses_path(), days=days,
                                   min_count=min_count, limit=limit * 2)
        out: List[Tuple[str, int, str]] = []
        for nid, count, _final in rows:
            note = self.resource_manager.get_resource(nid)
            if not note:
                continue
            props = note.get('properties') or {}
            if not memory_is_live(props):
                continue
            text = str(props.get('content') or '').strip()
            if not text:
                continue
            out.append((nid, count, text))
            if len(out) >= limit:
                break
        return out

    def _memories_log_path(self) -> 'Path':
        """Path to <memory>/memories.jsonl — one JSON record per memory
        write. Append-only, separate from the live memories collection so
        provenance audit + temporal queries don't require iterating the
        Notes store. The `remember` subagent can grep this file for
        questions like 'when did I learn X?' or 'what memories were
        written from yesterday's turns?'."""
        return self._memory_dir() / 'memories.jsonl'

    def _write_memory_event(self, event: Dict[str, Any]) -> None:
        """Append one event record to memories.jsonl (stamps ts/character;
        best-effort — see utils.file_utils.append_jsonl)."""
        from utils.file_utils import append_jsonl
        append_jsonl(self._memories_log_path(), event,
                     character=self.character_name)

    def _memory_dir(self) -> 'Path':
        """Per-world per-agent memory directory — substrate the active-recall
        subagent will read. Layout: scenarios/<world>/<agent>/memory/.
        Derived from resource_manager.base_dir (which is
        scenarios/<world>/resources/<agent>/ once the resource manager
        applies its per-agent scoping) by going up two levels and over.
        Created on first write by callers."""
        return (
            self.resource_manager.base_dir.parent.parent
            / self.character_name / 'memory'
        )

    # ---- places that an extension fills in ----

    def _which_memories(self, sender: str, previous_exchange: str, message: str, texts: List[str]) -> list:
        """The question by which the memories a message needs are chosen."""
        raise NotImplementedError

    def _cut_logged(self, text: str, limit: int, what: str) -> str:
        """Cut text longer than `limit` at the last word boundary, and log
        the cut with what was lost."""
        if len(text) <= limit:
            return text
        cut = text[:limit + 1].rsplit(' ', 1)[0].rstrip(' ,;:') or text[:limit]
        logger.warning(f"[{self.character_name}] reflection {what} cut from "
                       f"{len(text)} to {len(cut)} chars; lost: {text[len(cut):]!r}")
        return cut


def near_miss_recurrent(path, days: int = 7, min_count: int = 3, limit: int = 5
                        ) -> List[Tuple[str, int, float]]:
    """Count near-miss rows per note_id inside the window; return
    (note_id, count, last_final) for those at or over `min_count`, most
    frequent first. Pure: reads the file, stores nothing. Unparseable lines
    are skipped."""
    from datetime import datetime, timedelta, timezone
    from pathlib import Path as _P
    p = _P(path)
    if not p.is_file():
        return []
    since = datetime.now(timezone.utc) - timedelta(days=days)
    counts: Dict[str, int] = {}
    last: Dict[str, float] = {}
    for line in p.read_text(encoding='utf-8', errors='replace').splitlines():
        try:
            row = json.loads(line)
        except ValueError:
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
        nid = row.get('note_id')
        if not nid:
            continue
        counts[nid] = counts.get(nid, 0) + 1
        last[nid] = float(row.get('final') or 0.0)
    rows = [(nid, n, last[nid]) for nid, n in counts.items() if n >= min_count]
    rows.sort(key=lambda r: (-r[1], -r[2]))
    return rows[:limit]

