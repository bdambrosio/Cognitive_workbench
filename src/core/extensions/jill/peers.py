from __future__ import annotations

import logging
from typing import Any
from typing import Dict
from typing import Optional
from core.zenoh_io import _EXCHANGE_TTL_S
import json
import time
import uuid
from core.concerns import _AGENT_CONCERN_FIRE_THRESHOLD
from core.concerns import _CONCERN_SUCCESSOR_MAX_DEPTH

logger = logging.getLogger('chat_loop')


class Peers:

    def _live_exchange(self, peer: str) -> Optional[Dict[str, Any]]:
        """The exchange with `peer` a new message should join, or None to
        start one. A spent exchange is not live — that is what lets the
        hop-budget carrier resume on a fresh id and count."""
        ex = self._peer_exchanges.get(peer)
        if not ex:
            return None
        if time.monotonic() - float(ex.get('at') or 0.0) > _EXCHANGE_TTL_S:
            return None
        if int(ex.get('hops') or 0) >= self.hop_budget:
            return None
        return ex

    def _publish_agent_message(self, peer: str, text: str, hops: int,
                               xid: str) -> None:
        """Publish a message into a co-resident agent's sense_data inbox.
        Envelope matches the CLI's shape (inner-content JSON) so the
        receiving _on_sense_data needs no special case; `hops` counts the
        agent→agent legs of exchange `xid`. Raises on publish failure —
        callers decide how to report it."""
        if self._zenoh_session is None:
            raise RuntimeError("zenoh session not open")
        pub = self._peer_pubs.get(peer)
        if pub is None:
            pub = self._zenoh_session.declare_publisher(
                f"cognitive/{peer}/sense_data")
            self._peer_pubs[peer] = pub
        inner = json.dumps({'source': self.character_name, 'text': text,
                            'hops': hops, 'xid': xid})
        pub.put(json.dumps({'mode': 'text', 'content': inner}).encode('utf-8'))
        self._peer_exchanges[peer] = {
            'xid': xid, 'hops': hops, 'at': time.monotonic()}

    def _route_reply_to_peer(self, peer: str, reply: str,
                             incoming_hops: int, incoming_xid: str) -> None:
        """Deliver this turn's reply back to the agent that sourced it —
        the receiving half of an agent exchange (the sender's `respond`
        reaches its peer through here, not through agent-say). Stays on the
        incoming exchange. Enforces the hop budget: a suppressed leg still
        appeared on our own /action topic, so the human sees it end."""
        next_hops = incoming_hops + 1
        if next_hops > self.hop_budget:
            logger.info(
                f"[{self.character_name}] reply to agent {peer} NOT "
                f"forwarded — hop budget ({self.hop_budget}) exhausted")
            # Hand the undelivered leg to a concern rather than dropping
            # it. The turn is already over, so there is no observation
            # channel left to tell this agent its message went nowhere;
            # without a carrier the activity simply ends here.
            try:
                self._spawn_concern_from_hop_exhaustion(peer, reply)
            except Exception as e:
                logger.warning(
                    f"[{self.character_name}] hop-budget carrier spawn "
                    f"failed for {peer}: {e}")
            return
        try:
            self._publish_agent_message(peer, reply, next_hops, incoming_xid)
            logger.info(f"[{self.character_name}] reply routed to agent "
                        f"{peer} (hop {next_hops}/{self.hop_budget}, "
                        f"xid={incoming_xid})")
        except Exception as e:
            logger.warning(
                f"[{self.character_name}] reply routing to {peer} failed: {e}")

    def _run_agent_say(self, to: str, text: str) -> str:
        """ReAct `agent-say` backend: message a co-resident agent by name.
        Hop accounting: addressing the agent that sourced the CURRENT turn
        continues that exchange; addressing anyone else joins the live
        exchange with that peer, and starts a fresh one only if there is
        none — two concerns each opening a chain is what left Jack and Jill
        holding two interleaved conversations on 2026-08-17."""
        peers = getattr(self, '_peers', None) or []
        want = (to or '').strip().lower()
        target = next((p for p in peers if p.lower() == want), None)
        if target is None:
            return (f"ERROR: unknown agent {to!r}. Co-resident agents: "
                    f"{', '.join(peers) or '(none)'}.")
        body = (text or '').strip()
        if not body:
            return "ERROR: `text` is empty — nothing to send."
        turn_source = (getattr(self, '_current_turn', None) or {}).get('source')
        if target == turn_source:
            hops = getattr(self, '_current_turn_hops', 0) + 1
            xid = getattr(self, '_current_turn_xid', '') or uuid.uuid4().hex[:8]
        else:
            live = self._live_exchange(target)
            if live:
                hops = int(live['hops']) + 1
                xid = str(live['xid'])
            else:
                hops = 1
                xid = uuid.uuid4().hex[:8]
        if hops > self.hop_budget:
            return (f"EMPTY: the hop budget ({self.hop_budget}) for this "
                    f"exchange with {target} is exhausted — the message "
                    f"would not be delivered. Let the exchange rest; if "
                    f"something important remains, tell the user instead.")
        try:
            self._publish_agent_message(target, body, hops, xid)
        except Exception as e:
            logger.warning(
                f"[{self.character_name}] agent-say to {target} failed: {e}")
            return f"ERROR: send to {target} failed: {e}"
        logger.info(f"[{self.character_name}] agent-say -> {target} "
                    f"(hop {hops}/{self.hop_budget}, xid={xid}, "
                    f"{len(body)} chars)")
        return (f"OK: sent to {target}. Any reply arrives later as a NEW "
                f"turn from source '{target}' — do not wait for it in this "
                f"loop; finish this turn normally.")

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

    def _after_reply(self, source: str, reply: str) -> None:
        # Agent-exchange reply routing: a turn sourced by a co-resident
        # agent gets this reply delivered back to that agent's inbox
        # (hop-budgeted in _route_reply_to_peer). The /action publish
        # above still happens, so the human sees both sides.
        if source in self._peers and reply != '(no reply)':
            self._route_reply_to_peer(source, reply,
                                      self._current_turn_hops,
                                      self._current_turn_xid)
