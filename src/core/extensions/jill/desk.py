from __future__ import annotations

import logging
from typing import Optional
from datetime import datetime
import json
from datetime import timezone
from typing import Any, Dict, List, Tuple
from pathlib import Path
from utils.file_utils import atomic_write_json
import os
import re
import requests
from canvas.publisher import CanvasPublisher, default_key as canvas_default_key
from core.react import POPUP_CHOICES, _REACT_TOOLS, _REPO_ROOT

logger = logging.getLogger('chat_loop')


class Desk:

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

    def _publish_say(self, text: str, *,
                     turn_seq: Optional[int] = None,
                     trigger: Optional[str] = None,
                     popup: Optional[str] = None,
                     dispatch_result: bool = False) -> None:
        if not self._action_pub:
            return
        payload = {
            'type': 'say',
            'source': 'assistant',
            'text': text,
            'timestamp': datetime.now(timezone.utc).isoformat(),
        }
        # Display-layer only: the CLI shows this beside the timestamp so
        # the user can name a turn when asking for its provenance
        # ("justify 2393"). Deliberately NOT folded into `text` — that
        # would flow into the conversation store, discourse and memory,
        # and the character would start reading its own seq markers back
        # out of its prompt.
        if turn_seq is not None:
            payload['turn_seq'] = int(turn_seq)
        # Display-layer only, like turn_seq: what the turn answered, for
        # the outputs window (src/outputs/display).
        if trigger:
            payload['trigger'] = trigger
        # Display-layer only: her choice for this message's desktop popup
        # (src/desktop_popups.py).
        if popup:
            payload['popup'] = popup
        # Also for the popups: this turn was given a finished dispatch's
        # result, whatever started it.
        if dispatch_result:
            payload['dispatch_result'] = True
        try:
            self._action_pub.put(json.dumps(payload).encode('utf-8'))
        except Exception as e:
            logger.warning(f"[{self.character_name}] publish failed: {e}")

    _SUBSTRATE_MARKER = 'substrate_marker.json'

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

    def _compute_substrate_line(self, repo_root: Optional[Path] = None) -> str:
        """One-line harness provenance for the system prompt: current
        commit, uncommitted-file count, commit subjects since the last
        session's HEAD (tracked via <memory>/substrate_marker.json), and
        the backend model. Covers the working tree — what is actually
        running — not just pushed history. Returns '' when git is
        unavailable; the prompt section is simply absent."""
        import subprocess
        repo = repo_root or Path(_REPO_ROOT)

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

    def _preflight_proxy_imgs(self, content: str) -> Optional[str]:
        """If `content` references the local image proxy, GET each URL
        ahead of canvas publish. The proxy's Content-Type guard returns
        415 for non-image upstreams (most commonly a webpage URL the
        model mistakenly piped into <img>); preflight relays that to the
        ReAct loop as an ERROR observation so the next iteration can
        re-strategize instead of leaving a broken-icon on the canvas.

        Returns None if all proxy URLs validated, or a short reason
        string if any failed. Caller wraps with `ERROR:` prefix.
        """
        for m in self._PROXY_IMG_RE.finditer(content):
            url = m.group(1)
            try:
                r = requests.get(url, timeout=5)
            except requests.RequestException as e:
                return f"proxy unreachable for {url}: {e}"
            if r.status_code != 200:
                # The proxy emits an actionable hint in the body
                # (e.g. "upstream returned 'text/html', not an image…").
                # Relay it verbatim so Jill sees what to do next.
                hint = (r.text or '').strip().replace('\n', ' ')[:400]
                return (
                    f"proxy rejected {url} (HTTP {r.status_code})"
                    + (f" — {hint}" if hint else '')
                )
        return None

    def _run_display(self, content: str, fmt: str) -> str:
        """Backend for the ReAct `display` tool. Publishes the content to
        the canvas Zenoh key; the display window (launched separately or
        via launcher --canvas) renders markdown or HTML. Non-terminal:
        the ReAct loop continues after this — Jill should follow up with
        a `respond` so the conversation gets a textual reply too."""
        if content is None:
            return "ERROR: display content was None"
        body = str(content)
        if not body.strip():
            return "EMPTY: display content was empty"
        if fmt not in ('markdown', 'html'):
            fmt = 'markdown'
        # Validate any proxy URLs before publish so a page-URL-as-image
        # bug surfaces here, not as a broken-icon on the user's screen.
        if fmt == 'html':
            err = self._preflight_proxy_imgs(body)
            if err is not None:
                return f"ERROR: display preflight: {err}"
        try:
            n_bytes = self._canvas.set_content(body, fmt=fmt)
        except Exception as e:
            logger.warning(f"[{self.character_name}] canvas publish failed: {e}")
            return f"ERROR: canvas publish failed: {e}"
        return f"OK: rendered to canvas ({n_bytes} bytes, format={fmt})"

    def _own_settings(self, character_config: dict) -> None:
        # Set by the launcher: --head, for the character whose chat config
        # says `head: true`. Read before the embodiment probe runs.
        self._head_enabled = bool(character_config.get('head_enabled', False))

    def _look_around_first(self) -> None:
        # Substrate line: session-static harness provenance — HEAD,
        # dirty-tree count, commits since the last session's HEAD, and
        # the backend model. Push-shaped by design: she boots knowing
        # the harness changed rather than needing to think to ask
        # (docs/substack_sensors_vs_tools.md). '' → no prompt section.
        self._substrate_line = self._compute_substrate_line()
        self._embodiment_line = self._compute_embodiment_line()

    def _own_surfaces(self, character_config: dict) -> None:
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

    _ACTIONS = _REACT_TOOLS + ('inspect', 'inspect_external', 'security', 'justify', 'agent-say', 'actions', 'display')

    def _own_action(self, tool: Any, action: Dict[str, Any], log: List[Tuple[str, str]], source: str) -> Optional[str]:
        if tool == 'inspect':
            q = self._resolve_react_value(action.get('query', ''), log)
            obs = self._run_inspect(q, continue_id=action.get('continue'))
        elif tool == 'inspect_external':
            q = self._resolve_react_value(action.get('query', ''), log)
            obs = self._run_inspect_external(q, claims=action.get('claims'),
                                             continue_id=action.get('continue'))
        elif tool == 'security':
            q = self._resolve_react_value(action.get('query', ''), log)
            obs = self._run_security(q)
        elif tool == 'justify':
            raw_seq = action.get('turn_seq')
            try:
                want_seq = (int(raw_seq) if raw_seq not in (None, '')
                            else None)
            except (TypeError, ValueError):
                want_seq = None
                logger.warning(
                    f"[{self.character_name}] justify: unusable turn_seq "
                    f"{raw_seq!r}; auditing the most recent reply instead")
            obs = self._run_justify(source, want_seq)
        elif tool == 'agent-say':
            to = str(action.get('to') or '')
            msg_text = self._resolve_react_value(action.get('text', ''), log)
            obs = self._run_agent_say(to, msg_text)
        elif tool == 'actions':
            obs = self._run_actions(
                action.get('op'),
                {k: self._resolve_react_value(v, log) for k, v in action.items()
                 if k not in ('thought', 'tool', 'op')})
        elif tool == 'display':
            content = self._resolve_react_value(action.get('content', ''), log)
            fmt = (action.get('format') or 'markdown').strip().lower()
            obs = self._run_display(content, fmt)
            # Suppress auto-mirror on the final respond — the agent
            # has already chosen what belongs on the canvas this turn.
            if isinstance(obs, str) and obs.startswith('OK'):
                self._tool_displayed = True
        else:
            return None
        return obs

    def _turn_begins(self) -> None:
        # Episode boundary for canvas scrollback: publishes during this
        # episode (user turn or auto-fire) coalesce to one keyframe.
        self._canvas.new_turn()

    def _answer_ready(self, action: Dict[str, Any], text: str) -> None:
        # Published beside the reply for the desktop popups
        # (src/desktop_popups.py). Any other value counts as absent.
        popup = action.get('popup')
        if popup in POPUP_CHOICES:
            self._turn_popup = popup
        elif popup is not None:
            logger.warning(f"[{self.character_name}] respond: popup={popup!r} "
                           f"is not one of {POPUP_CHOICES}; ignored")
        # Auto-mirror: when the agent didn't push richer content
        # via `display` this turn, render the respond text on the
        # canvas as markdown. Keeps the surface in sync with the
        # latest reply for free.
        # Not in a tool-limited turn: the canvas renders markdown
        # and HTML, and an image tag in the reply would make the
        # canvas page request a URL chosen by whoever wrote the
        # mail the turn read.
        if (not self._tool_displayed and text and text.strip()
                and not self._turn_is_limited()):
            try:
                self._canvas.set_content(text, fmt='markdown')
            except Exception as e:
                logger.warning(
                    f"[{self.character_name}] canvas auto-mirror failed: {e}")

    def _tool_not_in_this_turn(self, tool: str, available: str) -> str:
        return (f"ERROR: {tool!r} is not available in this turn. Bruce's "
                f"schedule item limits this turn to: {available}")

    def _open_own_wires(self) -> None:
        super()._open_own_wires()
        self._canvas.attach_session(self._zenoh_session)
        self._voice_sensor.attach_session(self._zenoh_session)

    def _close_own_wires(self) -> None:
        super()._close_own_wires()
        try:
            self._canvas.close()
        except Exception as e:
            logger.warning(f"[{self.character_name}] canvas close failed: {e}")
        try:
            self._voice_sensor.close()
        except Exception as e:
            logger.warning(f"[{self.character_name}] voice_sensor close failed: {e}")
