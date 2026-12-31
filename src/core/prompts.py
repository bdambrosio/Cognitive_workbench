"""Prompt assembly — system prompt, ReAct prompt variants, orientation
summary, reasoning-history rendering. PromptsMixin for ChatLoop, moved
verbatim from chat_loop.py in the 2026-06 mixin refactor."""

from __future__ import annotations

import json
import logging
import os
import sys
from datetime import datetime
from typing import Any, Dict, List, Optional, Tuple

# Make sibling src/ modules importable when launched from src/ as cwd.
_THIS_DIR = os.path.dirname(os.path.abspath(__file__))
_SRC_DIR = os.path.dirname(_THIS_DIR)
if _SRC_DIR not in sys.path:
    sys.path.insert(0, _SRC_DIR)

from core.concerns import (  # noqa: E402
    _AGENT_CONCERN_FIRE_THRESHOLD, _AGENT_CONCERN_POPULATION_CAP,
    _PERSONAL_CONCERN_CAP)
from utils.turn_record import steps  # noqa: E402

logger = logging.getLogger('chat_loop')

# Reasoning history (awareness feed): per-turn ReAct trace persisted as a
# Note in the `reasoning_history` collection. Last N entries surface in the
# user-message prefix between conversation history and current input. Most
# recent _REASONING_HISTORY_FULL render in full; older ones render as a
# compressed action-sequence digest.
_REASONING_HISTORY_COLLECTION_NAME = "reasoning_history"

# NOT APPLIED — deliberately. reasoning_trace.jsonl is append-only and
# pruning it would (a) discard the analytical history the provenance and
# disposition work reads, and (b) break turn_seq, which chat_loop seeds by
# counting lines in this file: after a prune the counter restarts mid-
# history and the sidecar joins (memories.jsonl / claims.jsonl
# source_turn_seq) silently point at the wrong turns. Per-record growth is
# bounded by _REASONING_HISTORY_OBS_CAP instead. Archiving old records is a
# manual operation; if it is ever automated, seed turn_seq from the last
# record's turn_seq rather than the line count first.
_REASONING_HISTORY_RING_SIZE = 50    # on-disk cap (unused; see above)

_REASONING_HISTORY_RECENT = 6        # surfaced in the prompt

# Characters of an earlier turn shown because something from it has come back.
_EARLIER_TURN_CHARS = 6000

# Per-turn ceiling on rendered conversation history.
#
# history_limit bounds the prompt by TURN COUNT, which ignores how big a
# turn is: a session with one large paste reached the context ceiling well
# before its twentieth turn (2026-08-15, a 400 at 57,145 prompt + 8,192
# reserved output against 65,336 — over by one token, whole turn lost).
#
# A global token budget with oldest-first eviction would be worse: a single
# large recent turn would evict everything behind it, leaving one turn of
# context. Capping the CONTRIBUTOR instead makes the worst case
# history_limit * cap, and no turn can crowd out its neighbours.
#
# Measured over 3,784 real turns: median 95 chars, p95 1,456, p99 2,718,
# max 17,630. At 4,000 this touches 14 turns (0.4%) and preserves 94% of
# all text — invisible in the common case, bounded in the pathological one.
# Elided text stays reachable: conversation.txt is on disk and `recall`
# greps it.
_HISTORY_TURN_MAX_CHARS = 4000


def _cap_turn(text: str) -> str:
    """Bound one rendered history turn. Keeps the head — the opening of a
    turn carries its intent; a truncated tail is what the agent can ask
    `recall` for."""
    if len(text) <= _HISTORY_TURN_MAX_CHARS:
        return text
    return (text[:_HISTORY_TURN_MAX_CHARS]
            + f"\n…[turn truncated at {_HISTORY_TURN_MAX_CHARS} chars of "
              f"{len(text)}; use recall to retrieve the rest]")

def _history_stamp(turn: Dict[str, Any]) -> str:
    """'[YYYY-MM-DD HH:MM] ' from a stored turn's timestamp: local time, as
    written by the conversation store and as the "Now" line shows it. Empty
    when the turn has none."""
    ts = str(turn.get('timestamp') or '')
    try:
        return f"[{datetime.fromisoformat(ts):%Y-%m-%d %H:%M}] "
    except ValueError:
        return ''


_REASONING_HISTORY_FULL = 3          # of those, how many in full vs compressed

# Per-iteration observation cap in the stored trace.
#
# Raised 1000 -> 4096 on 2026-08-26. 1,000 characters is smaller than a
# single configuration block, so evidence the model read verbatim reached
# the next leg as an ellipsis — a documented cause of citations being
# reconstructed rather than copied.
#
# Measured before changing it, over the five claims-audit runs on disk:
# the working log grows 1.22x to 1.54x, worst case +12,151 chars (~3k
# tokens) on one turn. It is affordable HERE because an audit runs 2-3
# turns, so only 2-3 records ever exist and _REASONING_HISTORY_FULL never
# binds. A long chat session has many more records and the multiplier does
# apply — that is where a recency-weighted retention policy belongs, and
# it is not built.
_REASONING_HISTORY_OBS_CAP = 4096

# When the cap above elides part of an observation, the untruncated text
# is kept under record['observations_full'] for claim attribution only —
# the attributor cannot otherwise distinguish "no evidence for this
# claim" from "the evidence was cut out of my view", and silently grades
# read-from-source facts as model_prior (live miss: turn 2349, where the
# cut fell mid-sentence and split one paper sentence across both
# groundings). Bounded by what the ReAct loop actually hands the model,
# so the trace never stores more than the model saw, and the field is
# omitted entirely on turns where nothing was truncated.
_ATTRIBUTION_OBS_CAP = 8000


class PromptsMixin:
    """Mixin for ChatLoop — moved verbatim from chat_loop.py."""

    # ------------------------------------------------------------------
    # Orientation pass (character_evaluator)
    # ------------------------------------------------------------------

    @staticmethod
    def _render_user_concerns_block(
            source: str,
            user_concerns: List[Tuple[str, str, float, Dict[str, Any]]]) -> str:
        """Render the surfaced user_concerns: ranked headline plus the
        concern's context (evidence + what the user appears to want) as an
        indented continuation line. The context is what makes a stale
        headline usable — display-capped so five concerns stay a modest
        prompt block."""
        uc_lines: List[str] = []
        for _nid, text, strength, props in user_concerns:
            uc_lines.append(f"- [{strength:.2f}] {text}")
            ctx = str((props or {}).get('context', '') or '').strip()
            if ctx:
                uc_lines.append(f"    {ctx[:200]}")
        return (
            f"## What {source} has been tracking (user_concerns, ranked by strength)\n"
            "Topics user has surfaced or returned to recently. Strength "
            "decays each turn unless user touches the topic again. The "
            "indented line under each is its context: the evidence and "
            "what the user appears to want regarding it — let that shape "
            "the response. Use to inform responses; do not act on these "
            "autonomously.\n\n"
            + "\n".join(uc_lines)
        )

    @staticmethod
    def _render_pending_fires_block(
            pending: List[Dict[str, Any]]) -> str:
        """Render the fire digest: autonomous acts awaiting the user's
        reaction, surfaced once each (chat_loop marks them) so the user
        gets a reaction opportunity inside the outcome-judgment window
        (docs/fire-outcome-capture.md §4)."""
        pf_lines: List[str] = []
        for rec in pending:
            turns = int(rec.get('user_turns_since', 0) or 0)
            ago = f"{turns} user turn{'s' if turns != 1 else ''} ago"
            concern = str(rec.get('concern_text', '') or '').strip()
            digest = str(rec.get('reply_digest', '') or '').strip()
            pf_lines.append(f"- [{ago}] {concern[:120]}\n    I said/did: {digest}")
        return (
            "## My recent autonomous acts the user may not have seen\n"
            "Work I did on my own concerns since the user last engaged "
            "with it. Where it fits naturally, mention one briefly (a "
            "clause is enough) so the user can react; the user's current "
            "input always takes priority, and if they are already "
            "reacting to one of these, just respond to that naturally — "
            "no need to re-announce it.\n\n"
            + "\n".join(pf_lines)
        )

    @staticmethod
    def _render_wip_review_block(
            inventory: List[Tuple[str, str, float, str]]) -> str:
        """Render the WIP inventory a wip_reviewer fire reviews: one
        entry per active concern carrying work-in-progress, activation
        descending (chat_loop collects it via _collect_concern_wip)."""
        lines: List[str] = []
        for _nid, text, activation, wip in inventory:
            lines.append(f"- [{activation:.2f}] {text[:120]}")
            for wl in wip.splitlines():
                lines.append(f"    {wl}")
        return (
            "## Work-in-progress across my active concerns (for this review)\n"
            "One entry per concern carrying WIP. Much of it is procedural "
            "— notes on how to do a job well; those are not reviewable "
            "items. The reviewable items are half-done arcs: a pending "
            "idea, an unfollowed finding, work stalled or blocked on "
            "something. An entry ending with a 'NEXT: ' line is naming "
            "its own most promising next step — weigh those first.\n\n"
            + "\n".join(lines)
        )

    def _render_agent_concerns_block(
            self, agent_concerns: List[Tuple[str, str, float, Dict[str, Any]]]
            ) -> Optional[str]:
        """The `## My active concerns` block, or None when there is nothing
        to show. `agent_concerns` is the ranked slice: fire-capable
        concerns only, top-K by activation (chat_loop passes
        _top_active_agent_concerns(fire_capable=True)). Concerns without
        an instruction are read here from the store and listed on one
        Standing line under the ranking, unranked (since
        2026-09-15): they cannot fire, so only a fire ever
        decrements them, so they sat at 1.00 and filled four of the five
        ranked rows for good. A lens and a queued action are different
        kinds; the ranking is for the second.

        EXPOSE THE COMPETITION, NOT JUST THE WINNERS. A list shown without
        its denominator reads as "these are my concerns" when it means
        "these five out of thirteen", so the block carries the rank, the
        total, and every unshown activation (the two aggregate figures
        asked for, 2026-09-14), plus the non-seed count against the
        population cap. The cap counts non-seed concerns only, so that
        count is over every active concern, ranked or standing.

        WHAT IS NOT REPORTED, AND WHY. Activation is a single running
        scalar: _grow_agent_concerns_per_tick and
        _apply_agent_concern_evidence_bump both do `activation = min(1.0,
        a + x)` in place, so no record survives of how much came from
        elapsed time and how much from evidence. What is shown instead is
        `last_bumped_at`, which is stored and does say whether evidence
        has touched a concern recently."""
        try:
            _all_active = self._iter_active_agent_concerns()
        except Exception as e:
            logger.warning(f"agent concern block: store read failed: {e}")
            _all_active = []
        ranked_pool = [(n, nt, a) for n, nt, a in _all_active
                       if (nt.get('properties') or {}).get('instruction')]
        standing = [(n, nt, a) for n, nt, a in _all_active
                    if not (nt.get('properties') or {}).get('instruction')]
        if not agent_concerns and not standing:
            return None
        fires = bool(getattr(self, '_autonomy_enabled', False))
        total_ranked = len(ranked_pool) if _all_active else len(agent_concerns)
        below = sorted((a for _n, _nt, a in ranked_pool),
                       reverse=True)[len(agent_concerns):]
        # Personal concerns are listed whole on every turn, whatever their
        # activation: the agent can only raise the thread in conversation
        # if she can see it there. They have their own cap, so they are
        # left out of the non-seed count.
        personal = [(n, nt, a) for n, nt, a in _all_active
                    if (nt.get('properties') or {}).get('personal_thread')]
        nonseed_active = (sum(1 for _n, _nt, _a in _all_active
                              if not (_nt.get('properties') or {}).get('seed'))
                          - len(personal)
                          if _all_active else None)
        ac_lines: List[str] = []
        for _rank, (_nid, text, activation, props) in enumerate(agent_concerns, 1):
            tags = []
            if props.get('seed'):
                tags.append('seed')
            if props.get('successor_of'):
                tags.append(f"successor d{props.get('successor_depth', 1)}")
            bumped = str(props.get('last_bumped_at') or '')[:10]
            if bumped:
                tags.append(f"last evidence {bumped}")
            tag_str = f", {','.join(tags)}" if tags else ''
            ac_lines.append(
                f"- [{activation:.2f}, rank {_rank}/{total_ranked}"
                f"{tag_str}] {text}")
            instr = (props.get('instruction') or '').strip()
            rhythm = props.get('rhythm_hours')
            if instr and rhythm:
                # WHOLE WHEN NOTHING FIRES. With autonomy on, a fire
                # passes the instruction complete as the turn's input and
                # this line is only an awareness summary, so 120 chars is
                # right for a list of up to five. With autonomy off no
                # fire ever comes, and this line is the ONLY place the
                # instruction reaches the agent — clipping it there
                # discards the remainder the yield was taken to preserve.
                # Measured on the ChatterMate GLM run 2026-08-29: 9,864
                # characters of stored remainder across four concerns,
                # 480 of them visible, and every window cut mid-word in a
                # preamble the four shared.
                #
                # Affordable only because a yield now supersedes the
                # previous continuation, so there is one live remainder
                # rather than a stack of replaced ones.
                body = instr if not fires else instr[:120]
                # The schedule is real only when firing is on. Stating it
                # unconditionally contradicted the autonomy line two lines
                # below, in the same block: "fires every ~1h" above
                # "nothing fires by itself".
                if fires:
                    ac_lines.append(
                        f"    fires every ~{rhythm}h when activation "
                        f"crosses {_AGENT_CONCERN_FIRE_THRESHOLD:.2f}: "
                        f"{body}")
                else:
                    ac_lines.append(
                        f"    held instruction, nothing will run it this "
                        f"session: {body}")
        # Whether firing actually happens is a launcher flag she
        # otherwise cannot see (_autonomy_enabled, chat_loop.py).
        # Without this she can describe the mechanism but not answer
        # "will you actually go do that?" about her own concerns.
        if fires:
            autonomy_line = (
                "Autonomous firing is ON this session: when one of these "
                "crosses threshold it runs on its own, with no user turn "
                "to prompt it.")
        else:
            autonomy_line = (
                "Autonomous firing is OFF this session (the launcher's "
                "--autonomy flag is not set). Nothing fires by itself, and "
                "activation no longer grows with elapsed time either — "
                "only new evidence in a turn moves it. These shape what I "
                "attend to on turns I am given, and I say so plainly if "
                "asked whether I will act on one unprompted.")
        # The growth clause holds only when firing is on. With autonomy
        # off `autonomy_line` states what actually moves activation, and
        # asserting both put a contradiction in adjacent sentences.
        mechanism = ("Pressure-driven: activation grows over wall-clock "
                     "time at each concern's rhythm; firing decrements "
                     "it. " if fires else "")
        standing_line = ""
        if standing:
            names = " \u00b7 ".join(
                str((nt.get('properties') or {}).get('content', '')
                    or nt.get('text', '')).strip().replace('\n', ' ')[:80]
                for _n, nt, _a in standing)
            standing_line = (
                f"\n\nStanding, not ranked (no instruction, so they never fire; "
                f"they shape what I attend to): {names}")
        personal_text = ""
        if personal:
            personal_text = (
                f"\n\nPersonal, {len(personal)} / cap {_PERSONAL_CONCERN_CAP} "
                "(things about the user's life I chose to return to; I retire "
                "each one once I have raised it):\n" + "\n".join(
                    f"- {n}: " + str((nt.get('properties') or {}).get('content', '')
                                     or nt.get('text', '')).strip().replace('\n', ' ')
                    + " | " + str((nt.get('properties') or {}).get('instruction')
                                  or '').strip().replace('\n', ' ')
                    for n, nt, _a in personal))
        ranked_text = ("\n".join(ac_lines) if ac_lines
                       else "(no fire-capable concern is active)")
        return (
            f"## My active concerns (agent_concerns, ranked by activation)\n"
            f"{mechanism}Concerns "
            "without an instruction don't fire — they shape what I "
            "attend to without driving action, and are listed under the ranking.\n"
            f"{autonomy_line}\n\n"
            + ranked_text
            + (f"\n\nShowing {len(agent_concerns)} of {total_ranked} "
               f"fire-capable. Not shown: "
               + ", ".join(f"{a:.2f}" for a in below) + "."
               if below else "")
            + standing_line
            + personal_text
            + (("\n" if (below or standing_line or personal_text) else "\n\n")
               + f"Non-seed {nonseed_active} / cap "
               f"{_AGENT_CONCERN_POPULATION_CAP} (seeds are exempt "
               f"from the cap)."
               if nonseed_active is not None else "")
        )

    def _firing_concern_entity(self) -> str:
        """Counterpart of the concern currently firing, for autonomous
        turns. 'User' when there is no concern id, the note has gone, or
        it names no entity — the value this replaced was that constant.
        A turn woken by a finished dispatch names its counterpart outright:
        the one the dispatching turn was with (chat/background.py)."""
        named = (getattr(self, '_current_turn', None) or {}).get('counterpart')
        if named:
            return named
        cid = (getattr(self, '_current_turn', None) or {}).get(
            'autonomous_concern_id')
        if not cid:
            return 'User'
        try:
            note = self.resource_manager.get_resource(cid) or {}
            entity = str((note.get('properties') or {}).get('entity')
                         or '').strip()
        except Exception as e:
            logger.warning(
                f"[{self.character_name}] firing-concern entity lookup "
                f"failed for {cid}: {e}; falling back to 'User'")
            return 'User'
        return entity or 'User'

    @staticmethod
    def _trace_origin(rec: Dict[str, Any]) -> str:
        """Who this trace's turn came from, for the record's header.

        The record has carried `source` and `autonomous` all along; until
        2026-08-16 neither was rendered, so a peer's turn and a concern fire
        both appeared under `USER INPUT:`. With several agents co-resident
        that is not a cosmetic gap — it is the prompt asserting a single
        relationship where there are three."""
        if rec.get('autonomous'):
            return 'autonomous concern fire'
        return f"turn from {str(rec.get('source') or '?')}"

    def _render_trace_record(self, rec: Dict[str, Any], full: bool) -> str:
        """Render a single per-turn record from reasoning_trace.jsonl
        for inclusion in the user-prompt's ## Recent reasoning block.
        full=True renders all per-turn-unique fields (used for recent
        traces and all traces in benchmark_mode); full=False renders a
        one-line digest (used for older traces, and for traces belonging
        to a different interlocutor — see _get_reasoning_history_block)."""
        seq = int(rec.get('turn_seq', 0))
        origin = self._trace_origin(rec)
        if not full:
            user_short = (rec.get('user_input') or '')[:60].replace('\n', ' ')
            resp_short = (rec.get('raw_response') or '').replace('\n', ' ')[:200]
            return (f"### trace #{seq} ({origin}): "
                    f"'{user_short}' → \"{resp_short}\"")
        parts: List[str] = [f"### trace #{seq} — {origin}"]
        ts = rec.get('ts')
        if ts:
            parts.append(f"TIMESTAMP: {ts}")
        if rec.get('orientation'):
            parts.append(f"ORIENTATION:\n{rec['orientation']}")
        if rec.get('active_concerns'):
            parts.append("ACTIVE CONCERNS:")
            for c in rec['active_concerns']:
                parts.append(f"  - {c}")
        if rec.get('recall_hits'):
            parts.append("RECALL HITS:")
            for r in rec['recall_hits']:
                parts.append(f"  - {r}")
        prefix_refs = rec.get('prefix_trace_refs') or []
        if prefix_refs:
            parts.append(
                f"PRIOR TRACES VISIBLE TO ME AT THIS TURN: {prefix_refs} "
                "(by turn_seq; resolve via reasoning_trace.jsonl line N)")
        if rec.get('autonomous'):
            parts.append(f"CONCERN INSTRUCTION: {rec.get('user_input', '')}")
        else:
            parts.append(f"INPUT FROM {str(rec.get('source') or '?')}: "
                         f"{rec.get('user_input', '')}")
        if rec.get('image_ref'):
            parts.append(f"IMAGE ATTACHED: {rec['image_ref']}")
        if rec.get('working_log'):
            parts.append(f"WORKING LOG:\n{rec['working_log']}")
        if rec.get('raw_response'):
            parts.append(f"RAW RESPONSE: {rec['raw_response']}")
        return "\n".join(parts)

    #: Heading and first words of an earlier turn, by what it was.
    _EARLIER_TURN = {
        'began': ('Where this began', 'It is not a new message: it was answered, or let be, at the time.'),
        'left': ('Where the work was left', 'What was still to be done is in the current input.'),
        'asked': ('Where I asked for this', 'It is not a new message: it was answered, or let be, at the time.')}

    def _render_earlier_turn(self, which: str, turn: Dict[str, Any]) -> str:
        """An earlier turn, shown because something from it has come back.
        If it is too long, what tools were given and returned is shortened
        first, since that can be looked up again (2026-12-29), and only
        then what was said and thought. One that is in this prompt already
        is only named."""
        heading, note = self._EARLIER_TURN[which]
        when = datetime.fromisoformat(turn['ts']).astimezone()
        if turn['turn_seq'] in self._turns_in_full:
            return f"## {heading}\ntrace #{turn['turn_seq']}, given above. {note}"
        self._turns_in_full.add(turn['turn_seq'])

        def cut(text: Any, most: int) -> str:
            text = str(text or '').strip()
            return text if len(text) <= most else text[:most].rstrip() + ' … [cut]'
        out = ''
        for tools, said, thought in ((600, 6000, 6000), (200, 6000, 6000), (80, 6000, 6000), (0, 6000, 6000),
                                     (0, 1500, 500), (0, 1000, 200)):
            work: List[str] = []
            for action, back in steps(turn):
                did = {k: v for k, v in action.items() if k not in ('thought', 'tool')}
                if action.get('thought'):
                    work.append(f"I thought: {cut(action['thought'], thought)}")
                if action.get('tool') != 'respond' and tools:
                    work.append(f"I used {action.get('tool')}: {cut(json.dumps(did, ensure_ascii=False), tools)}")
                    if back:
                        work.append(f"It returned: {cut(back.partition(':')[2], tools)}")
            out = '\n'.join([
                f"## {heading}",
                f"trace #{turn['turn_seq']}, the record of an earlier turn of mine, {when:%A %-d %B %Y, %H:%M} "
                f"({self._trace_origin(turn)}). {note} Things may have changed since.",
                f"What came in: {cut(turn.get('user_input'), said)}",
                *work,
                f"What I answered: {cut(turn.get('raw_response'), said)}"])
            if len(out) <= _EARLIER_TURN_CHARS:
                break
        return out

    def _get_reasoning_history_block(self, thread_entity: str = 'User') -> str:
        """Build the ## Recent reasoning block for the user-message prefix.
        Reads structured per-turn records from reasoning_trace.jsonl and
        renders per-turn-unique content (orientation, concerns at the
        time, recall, user input, working log, raw response, plus
        prefix_trace_refs as a faithful awareness-window record).

        Side effect: sets self._last_inject_trace_seqs to the list of
        turn_seqs that were rendered, used by the next
        _write_reasoning_history call to populate prefix_trace_refs.

        In benchmark_mode: surfaces ALL session records in full.
        In normal chat mode: last _REASONING_HISTORY_RECENT records,
        most recent _REASONING_HISTORY_FULL in full, older as one-line
        digest (token budget).

        thread_entity is the interlocutor whose conversation this turn
        belongs to. The trace file is a single stream across ALL of them,
        so with co-resident agents a turn answering a peer used to carry
        User turns at full weight. Records from another interlocutor now
        render as a digest whatever their recency: enough to know that
        exchange happened, not enough to dominate this one. Own
        autonomous fires count as this thread — they are continuation of
        my own work, not a different relationship."""
        self._last_inject_trace_seqs = []
        self._turns_in_full: set = set()
        records = self._load_reasoning_records()
        if not records:
            return ''
        bench = bool((self.config.get('chat') or {}).get('benchmark_mode'))
        selected = records if bench else records[-_REASONING_HISTORY_RECENT:]
        n = len(selected)

        def _same_thread(rec: Dict[str, Any]) -> bool:
            return (bool(rec.get('autonomous'))
                    or str(rec.get('source') or '') == thread_entity)

        # Budget the full renderings over THIS thread's records only. Taking
        # the last _REASONING_HISTORY_FULL of the mixed list instead would
        # let a burst on the other thread push every same-thread record into
        # digest — measured on a real two-agent trace, answering a peer gave
        # zero full traces while three of the six were his.
        same_idxs = [i for i, r in enumerate(selected) if _same_thread(r)]
        full_idxs = (set(range(n)) if bench
                     else set(same_idxs[-_REASONING_HISTORY_FULL:]))
        sections: List[str] = []
        for idx, rec in enumerate(selected):
            seq = int(rec.get('turn_seq', 0))
            if seq:
                self._last_inject_trace_seqs.append(seq)
                if idx in full_idxs:
                    self._turns_in_full.add(seq)
            sections.append(self._render_trace_record(
                rec, full=(idx in full_idxs)))
        if not sections:
            return ''
        return ("## Recent reasoning (my own ReAct traces from prior turns — "
                "per-turn orientation, concerns, recall, input, working "
                "log, and raw response. Each trace is headed by who its "
                "turn came from: traces from a different interlocutor are "
                "shown as a one-line digest, since they belong to a "
                "separate conversation. The static prefix and current state "
                "above also conditioned each turn; only per-turn-varying "
                "content is shown here.)\n"
                + "\n\n".join(sections))

    # ---- places that an extension fills in ----

    def _build_react_system_prompt(self, source: str, orientation: str, now_str: str, recall=None,
                                   agent_concerns=None, user_concerns=None) -> str:
        """All that an agent has before it in a turn, apart from what has come."""
        raise NotImplementedError

    def _build_react_user_prefix(self, source: str, user_text: str) -> str:
        """What was said lately, what the agent did, and what has just come."""
        raise NotImplementedError

    def _orientation_summary(self, source: str, text: str) -> str:
        """An account of how things stand, made just before the turn. '' for none."""
        return ''
