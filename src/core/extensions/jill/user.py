from __future__ import annotations

import logging
from typing import Any
from typing import Dict
from typing import List
from typing import Tuple
from core.concerns import _FIRE_OUTCOME_DIGEST_CHARS
from core.concerns import _USER_CONCERN_PROMPT_BUDGET
from datetime import datetime
from datetime import timezone
from typing import Optional
from core.concerns import _CONCERN_WIP_MAX_CHARS
from core.concerns import _FIRE_DIGEST_MAX_ITEMS
from core.concerns import _FIRE_OUTCOME_EVIDENCE_CHARS
from core.concerns import _FIRE_OUTCOME_EXPIRY_DAYS
from core.concerns import _FIRE_OUTCOME_EXPIRY_TURNS
from core.concerns import _FIRE_OUTCOME_JUDGED
from core.concerns import _FIRE_OUTCOME_MAX_PER_REFLECTION
from core.concerns import _USER_CONCERNS_COLLECTION_NAME
from core.concerns import _USER_CONCERN_BUMP_AMOUNT
from core.concerns import _USER_CONCERN_BUMP_MAX_PER_TURN
from core.concerns import _USER_CONCERN_BUMP_THRESHOLD
from core.concerns import _USER_CONCERN_DECAY_PER_TURN
from core.concerns import _USER_CONCERN_HIGH_STRENGTH
from core.concerns import _USER_CONCERN_PRUNE_THRESHOLD
from core.concerns import _USER_CONCERN_STALE_DAYS
from utils.file_utils import atomic_write_json
import json
from pathlib import Path
from datetime import timedelta
from core.loop import HUMAN_COUNTERPART, is_sensor_source

logger = logging.getLogger('chat_loop')


class User:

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

    def _resolve_user_concern_by_text(
            self, text: str,
            shown: List[Tuple[str, str, float, Dict[str, Any]]]
    ) -> Optional[str]:
        """Resolve a reflection-emitted closure text to a user_concern
        note id (see _resolve_concern_by_text)."""
        return self._resolve_concern_by_text(
            text, shown, self._user_concerns_collection_id)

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

    def _init_own_collections(self) -> None:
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
        self._init_user_concerns()
        self._init_agent_threads()

    def _before_turn(self, source: str, text: str, autonomous: bool, concern_id: Optional[str]) -> None:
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
        if autonomous and concern_id:
            try:
                rev_note = self.resource_manager.get_resource(
                    concern_id) or {}
                if (rev_note.get('properties') or {}).get('wip_reviewer'):
                    self._wip_review_inventory = self._collect_concern_wip(
                        exclude_id=concern_id)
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
