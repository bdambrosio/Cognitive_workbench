from __future__ import annotations

import logging
from typing import List, Optional
from pathlib import Path
from typing import Tuple
import json
from core.react import _REPO_ROOT

logger = logging.getLogger('chat_loop')


class Code:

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

    def _handle_external_repo_query(self, query) -> None:
        """Bind / unbind / inspect the external-repo binding for this
        chat session. Payload: {"action": "set|clear|get", "path": "..."}.
        Responses:
          set  → {success, path}                  on success
                 {success: false, error: "..."}  on failure (e.g. bad path)
          clear → {success, was_bound: bool, path: <prior or null>}
          get   → {success, path: <str or null>}"""
        try:
            payload_bytes = query.payload.to_bytes() if query.payload else b'{}'
            params = json.loads(payload_bytes.decode('utf-8')) if payload_bytes else {}
            action = str(params.get('action') or '').strip().lower()
            if action == 'set':
                path_arg = str(params.get('path') or '').strip()
                if not path_arg:
                    self._reply(query, {'success': False, 'error': 'missing path'})
                    return
                ok, msg = self._set_external_repo(path_arg, persist=True)
                if ok:
                    self._reply(query, {'success': True, 'path': msg})
                else:
                    self._reply(query, {'success': False, 'error': msg})
            elif action == 'clear':
                prior = self._external_repo
                was_bound = self._clear_external_repo()
                self._reply(query, {
                    'success': True,
                    'was_bound': was_bound,
                    'path': str(prior) if prior else None,
                })
            elif action == 'get':
                bound = self._get_external_repo()
                self._reply(query, {
                    'success': True,
                    'path': str(bound) if bound else None,
                })
            else:
                self._reply(query, {
                    'success': False,
                    'error': f'unknown action {action!r}; expected set|clear|get',
                })
        except Exception as e:
            logger.error(f"[{self.character_name}] external_repo query failed: {e}")
            self._reply(query, {'success': False, 'error': str(e)})

    def _inspect_traces_dir(self) -> 'Path':
        """Where the inspect (codebase-query) subagent writes its per-call
        traces. Sibling of subagent_traces/ — kept separate so per-tool
        debugging stays clean. Layout:
        scenarios/<world>/<agent>/inspect_traces/."""
        return self._memory_dir().parent / 'inspect_traces'

    def _run_inspect(self, query: str, continue_id=None) -> str:
        """Backend for the ReAct `inspect` tool. Delegates to the
        codebase-inspection subagent (chat.subagents.code_subagent.inspect), which
        runs its own thin ReAct loop over src/ with read-only primitives
        (list, read, grep via ripgrep). Returns an OK:/EMPTY:/ERROR:
        prefixed observation per the ReAct tool-observation convention.

        Uses Jill's main backend (self.backend) — the same model the
        outer ReAct loop runs on. Per-scenario YAML decides the model;
        no per-subagent backend overrides. Per-call traces under
        inspect_traces/."""
        if not query or not str(query).strip():
            return "EMPTY: inspect query was empty"
        try:
            from chat.subagents.code_subagent import inspect as _inspect
            answer = _inspect(
                query=str(query),
                # Scenario may narrow this; see chat_loop's inspect_repo.
                repo_root=Path(getattr(self, '_inspect_root', None)
                               or _REPO_ROOT),
                llm_backend=self.backend,
                trace_dir=self._inspect_traces_dir(),
                reasoning_effort=self._reasoning_effort,
                map_enabled=getattr(self, '_subagent_map', True),
                continue_id=(str(continue_id).strip() or None) if continue_id else None,
            )
        except Exception as e:
            logger.warning(f"[{self.character_name}] inspect subagent raised: {e}")
            return f"ERROR: inspect subagent raised: {e}"
        text = str(answer or '').strip()
        if not text:
            return 'EMPTY: inspect subagent produced no answer'
        return 'OK: ' + text

    def _run_inspect_external(self, query: str, claims=None, continue_id=None) -> str:
        """Backend for the ReAct `inspect_external` tool. Delegates to the
        same subagent loop as `inspect`, geofenced to the bound external
        repo (see _set_external_repo / _get_external_repo). Returns ERROR
        if no repo is currently bound — the system prompt only advertises
        this tool when a binding exists, so a call here without binding
        means the model fabricated the tool.

        `claims`, when it is a list of integers, is written into the query
        as a `[claims N, M]` prefix. The subagent trace records the query
        verbatim, so the prefix is how a workflow later knows which
        enumerated claims an evidence request served (claims_audit reads it
        back with `trace_claims`)."""
        continue_id = (str(continue_id).strip() or None) if continue_id else None
        if (not query or not str(query).strip()) and not continue_id:
            return "EMPTY: inspect_external query was empty"
        query = str(query or '')
        ids = [int(c) for c in (claims or []) if isinstance(c, int)
               or (isinstance(c, str) and c.strip().isdigit())] \
            if isinstance(claims, list) else []
        # A resumed request keeps the query, and the claims, its first call
        # filed it under; the stored query already carries the prefix.
        if ids and not continue_id:
            query = f"[claims {', '.join(str(c) for c in sorted(set(ids)))}] {query}"
        repo = self._get_external_repo()
        if repo is None:
            return ("ERROR: no external repo is bound for this session "
                    "(use /set-external-repo <path> first)")
        try:
            from chat.subagents.code_subagent import inspect_external as _inspect_external
            answer = _inspect_external(
                query=str(query),
                repo_root=repo,
                llm_backend=self.backend,
                trace_dir=self._inspect_traces_dir(),
                reasoning_effort=self._reasoning_effort,
                excludes=getattr(self, '_evidence_excludes', None),
                map_enabled=getattr(self, '_subagent_map', True),
                continue_id=continue_id,
            )
        except Exception as e:
            logger.warning(f"[{self.character_name}] inspect_external subagent raised: {e}")
            return f"ERROR: inspect_external subagent raised: {e}"
        text = str(answer or '').strip()
        if not text:
            return 'EMPTY: inspect_external subagent produced no answer'
        return 'OK: ' + text

    def _security_traces_dir(self) -> 'Path':
        """Where the security (network-investigation) subagent writes its
        per-call traces. Sibling of inspect_traces/ — kept separate so
        per-tool debugging stays clean. Layout:
        scenarios/<world>/<agent>/security_traces/."""
        return self._memory_dir().parent / 'security_traces'

    def _run_security(self, query: str) -> str:
        """Backend for the ReAct `security` tool. Delegates to the
        network-security investigation subagent (chat.subagents.security.security),
        which runs its own thin ReAct loop with read-only typed primitives
        (discover, scan_services, system_state via nmap + iproute2).
        Returns an OK:/EMPTY:/ERROR: prefixed observation per the ReAct
        tool-observation convention.

        Uses Jill's main backend (self.backend) — see _run_inspect for
        rationale. Per-call traces under security_traces/."""
        if not query or not str(query).strip():
            return "EMPTY: security query was empty"
        try:
            from chat.subagents.security import security as _security, call_deadline
            # One deadline for all security work in this turn. Set on first
            # use (a turn that never asks doesn't start a clock) and reset
            # per turn by _process_user_turn. Without sharing it, the
            # per-call cap bounds nothing — this loop can call the subagent
            # again and again, each time with a fresh budget.
            if getattr(self, '_turn_security_deadline', None) is None:
                self._turn_security_deadline = call_deadline()
            answer = _security(
                query=str(query),
                llm_backend=self.backend,
                trace_dir=self._security_traces_dir(),
                baseline_dir=self._memory_dir() / 'security_baselines',
                deadline=self._turn_security_deadline,
                reasoning_effort=self._reasoning_effort,
            )
        except Exception as e:
            logger.warning(f"[{self.character_name}] security subagent raised: {e}")
            return f"ERROR: security subagent raised: {e}"
        text = str(answer or '').strip()
        if not text:
            return 'EMPTY: security subagent produced no answer'
        return 'OK: ' + text

    # External-repo binding for the inspect_external tool. Sticky for
    # the session (and across restarts via Note). Single bound dir at
    # a time; switching wipes prior binding. None when no repo is
    # bound — in that state, inspect_external is not advertised in
    # the ReAct system prompt and calls return ERROR.
    _external_repo: Optional[Path] = None

    def _code_it_may_read(self, character_config: dict) -> tuple:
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
                cand = Path(_REPO_ROOT) / cand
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

        return (self._external_repo, self._inspect_root, self._evidence_excludes)

    def _restore_own_state(self, kind: str, entity: str, content: str) -> None:
        if kind == "external_repo":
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

    def _open_own_wires(self) -> None:
        super()._open_own_wires()
        # External-repo binding control. CLI emits set / clear / get;
        # response carries the resolved path or an error.
        self._external_repo_q = self._zenoh_session.declare_queryable(
            f"cognitive/{self.character_name}/control/external_repo",
            self._handle_external_repo_query,
        )

    def _bg_run_tool(self, tool: str, query: str, backend) -> str:
        if tool == 'inspect':
            from chat.subagents.code_subagent import inspect as _inspect
            answer = _inspect(
                query=query,
                repo_root=Path(getattr(self, '_inspect_root', None) or _REPO_ROOT),
                llm_backend=backend,
                trace_dir=self._inspect_traces_dir(),
                reasoning_effort=self._reasoning_effort,
                map_enabled=getattr(self, '_subagent_map', True),
                continue_id=None)
            text = str(answer or '').strip()
            return ('OK: ' + text) if text else 'EMPTY: inspect subagent produced no answer'
        return super()._bg_run_tool(tool, query, backend)
