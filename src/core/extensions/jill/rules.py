from __future__ import annotations

import logging
import sys
from datetime import datetime
from typing import List
from typing import Tuple
from typing import Dict
from core.memories import needed_memories_messages
from typing import Any
from core.loop import HUMAN_COUNTERPART
from typing import Optional
from core.loop import cap_discourse_state

logger = logging.getLogger('chat_loop')


class Rules:

    def _run_remember(self, query: str) -> str:
        """Backend for the ReAct `recall` tool. Delegates to the
        active-recall subagent (chat.subagents.recall.recall), which runs its
        own thin ReAct loop over the memory dir. Returns an OK:/EMPTY:/
        ERROR: prefixed observation per the ReAct tool-observation
        convention. Subagent's full per-call trace lands under
        subagent_traces/ for debugging.

        Stage 4b: passes the active-threads inventory to the subagent
        as a system-prompt extension. The subagent gets activity-level
        structure for free without needing to grep files for it."""
        if not query or not str(query).strip():
            return "EMPTY: remember query was empty"
        try:
            from chat.subagents.recall import recall as _recall
            threads = self._get_threads(statuses=('active',))
            thread_context = self._render_threads_for_subagent(threads)
            answer = _recall(
                query=str(query),
                memory_dir=self._memory_dir(),
                llm_backend=self.backend,
                trace_dir=self._subagent_traces_dir(),
                thread_context=thread_context,
                reasoning_effort=self._reasoning_effort,
            )
        except Exception as e:
            logger.warning(f"[{self.character_name}] remember subagent raised: {e}")
            return f"ERROR: remember subagent raised: {e}"
        text = str(answer or '').strip()
        if not text:
            return 'EMPTY: remember subagent produced no answer'
        return 'OK: ' + text

    def _react_fallback_synthesis(self, log: List[Tuple[str, str]], fail_reason: str = '') -> str:
        """Force a Jill-voice reply when respond never fired.

        When `fail_reason` is set the loop did not merely run out of
        iterations — an LLM call raised (context overflow being the most
        likely cause, since the reasoning-history block stacks prior
        working logs onto every prompt). That path used to return a
        fluent, ordinary-looking reply whose only trace was a log line,
        so a degraded turn was indistinguishable from a good one. The
        marker below makes it visible wherever the reply goes: CLI,
        conversation.txt, and the trace.
        """
        if not log:
            return f"(I couldn't formulate a response.{(' — ' + fail_reason) if fail_reason else ''})"
        summary = "\n".join(f"{label}: {content[:400]}" for label, content in log)
        sys_msg = (f"You are {self.character_name}, speaking in first person. The ReAct "
                   "loop did not exit cleanly. Synthesize the log into a reply, in your voice. "
                   "If incomplete, say so honestly rather than fabricate.")
        user_msg = (f"Log:\n{summary}"
                    + (f"\n\n(Failure: {fail_reason})" if fail_reason else "")
                    + "\n\nWrite the response now. No preamble.")
        try:
            # Thinking off, stated: this writes a reply from a log already
            # in the prompt. An omitted field is the server's maximum on
            # Jill's container (2026-11-05).
            result = self.backend.chat(
                [{'role': 'system', 'content': sys_msg}, {'role': 'user', 'content': user_msg}],
                max_tokens=4096, cot_profile='none',
                reasoning_effort='none')
            text = (result or '').strip() or "(could not synthesize)"
        except Exception as e:
            text = f"(trouble formulating a response: {e})"
        if fail_reason:
            return (f"[degraded reply — a model call failed mid-loop and this "
                    f"was synthesized from a partial working log. "
                    f"{fail_reason[:200]}]\n\n{text}")
        return text

    def _which_memories(self, sender: str, previous_exchange: str, message: str,
                        texts: List[str]) -> List[Dict[str, str]]:
        return needed_memories_messages(self.character_name, sender, previous_exchange, message, texts)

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

    def _post_turn_work(self, source: str, close: bool,
                        turn_seq: Optional[int] = None,
                        from_sensor: bool = False,
                        silent: bool = False) -> None:
        """Background side-effect job for one turn: claim attribution,
        discourse update, reflection (memory writes), thread centroids,
        optional dialog close, autosave.

        Runs on the post-turn executor, which takes one job of a character at
        a time, in order. Each stage is isolated: one failing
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
                _stage('discourse', self._update_discourse_async, source, turn_seq)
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

    def _build_dialog(self, entity: str, limit: int,
                      until_turn: Optional[int] = None) -> List[Dict[str, str]]:
        """Build a list of {source, text} from the store, oldest-first. With
        `until_turn`, as it stood at the end of that turn."""
        end = (self._turn(until_turn) or {}).get('ts')
        if end:
            # The store writes local time without a zone.
            end = datetime.fromisoformat(end).astimezone().replace(tzinfo=None).isoformat()
            turns = [t for t in self.store.get_recent_turns(entity, limit=sys.maxsize, scope='all')
                     if str(t.get('timestamp')) <= end][-limit:]
        else:
            turns = self.store.get_recent_turns(entity, limit=limit, scope='all')
        return [{'source': t.get('source') or t.get('entity') or '?',
                 'text': str(t.get('text', ''))} for t in turns]

    def _update_discourse_async(self, entity: str, turn_seq: Optional[int] = None) -> None:
        """Run discourse + companion updates after a turn. Synchronous for now."""
        if not self.discourse_enabled:
            return
        self._affect.set_memory_op('companion_update')
        try:
            dialog = self._build_dialog(entity, limit=self.history_limit, until_turn=turn_seq)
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
