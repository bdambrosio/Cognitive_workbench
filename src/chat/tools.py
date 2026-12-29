"""Discovered-tool registry (src/tools/*/SKILL.md + tool.py react_invoke):
discovery, lazy loading, dispatch, and prompt catalog. ToolsMixin for
ChatLoop, moved verbatim from chat_loop.py in the 2026-06 mixin refactor."""

from __future__ import annotations

import logging
import os
from typing import Any, Dict, List, Optional, Tuple

_THIS_DIR = os.path.dirname(os.path.abspath(__file__))
_SRC_DIR = os.path.dirname(_THIS_DIR)
_TOOLS_DIR = os.path.join(_SRC_DIR, 'tools')
_REPO_ROOT = os.path.dirname(_SRC_DIR)

logger = logging.getLogger('chat_loop')


def resolve_exec_scope(raw: Any, character_name: str,
                       materials: Optional[Tuple[Any, Any, List[str]]] = None
                       ) -> Optional[Dict[str, List[str]]]:
    """Turn a scenario's `exec_scope` into absolute paths, or None when unset.

    `read` and `write` are bound into exec-script's sandbox, read-only and
    writable; `mask` hides paths inside them. Relative paths resolve against
    the repo root. A read path that does not exist stops the run: binding
    less than the scenario asked for would leave the agent blind, and the
    scenario is the thing to fix. A write path is created. A mask that does
    not exist hides nothing and is dropped.

    `exec_scope: materials` is the workflow runs' setting: read the bound
    external repo and the inspect root, and mask the external repo's .git and
    the evidence excludes. `materials` is (external_repo, inspect_root,
    evidence_excludes) as the chat loop holds them.
    """
    if not raw:
        return None
    if raw == "materials":
        repo, inspect_root, excludes = materials or (None, None, [])
        if repo is None:
            raise SystemExit("exec_scope: materials needs an external_repo bound")
        repo = str(repo)
        raw = {"read": [repo] + ([str(inspect_root)] if inspect_root else []),
               "mask": [os.path.join(repo, ".git")]
                       + [os.path.join(repo, e) for e in excludes or []]}
    if not isinstance(raw, dict):
        raise SystemExit(f"exec_scope must be `materials` or a mapping with "
                         f"read/write/mask, got {raw!r}")

    def paths(key: str) -> List[str]:
        out = []
        for p in raw.get(key) or []:
            cand = p if os.path.isabs(str(p)) else os.path.join(_REPO_ROOT, str(p))
            out.append(os.path.realpath(cand))
        return out

    scope = {"read": paths("read"), "write": paths("write"), "mask": paths("mask")}
    for p in scope["read"]:
        if not os.path.exists(p):
            raise SystemExit(f"exec_scope read path {p} does not exist. Fix the "
                             f"scenario rather than running with less in view than it names.")
    for p in scope["write"]:
        os.makedirs(p, exist_ok=True)
    scope["mask"] = [p for p in scope["mask"] if os.path.exists(p)]
    logger.info(f"[{character_name}] exec-script scope: read {scope['read']}, "
                f"write {scope['write']}, masked {scope['mask']}")
    return scope


class ToolsMixin:
    """Mixin for ChatLoop — moved verbatim from chat_loop.py."""

    # ------------------------------------------------------------------
    # ReAct loop — continuing-computation style.
    # System prompt: persona + companion + tool catalog (stable).
    # User message: conversation history + current input + working log +
    # "Emit next action:" trailer (rebuilt each iteration).
    # The user input is part of the log text, NOT a separate user-role
    # message — that's what stops chat-trained models from defaulting to
    # direct prose reply.
    # ------------------------------------------------------------------

    # ------------------------------------------------------------------
    # Tool discovery — scan src/tools/, read SKILL.md frontmatter, register
    # tools that expose `react_invoke`. To add a tool: drop a dir under
    # src/tools/<name>/ with Skill.md (frontmatter: name, description,
    # args) and tool.py (function: react_invoke). No chat_loop edit
    # required. Add `read_only: true` to the frontmatter only if the tool
    # reads or computes and does nothing else; a research worker is given
    # the tools that declare it and no others.
    #
    # Tools without `react_invoke` (e.g. filter-semantic — kept in
    # src/tools/ for future enablement but list-shape input not yet
    # settled) are silently skipped — they won't appear in the catalog
    # or be dispatchable.
    # ------------------------------------------------------------------

    def _discover_tools(self) -> Dict[str, Dict[str, Any]]:
        """Scan src/tools/ and return a registry: {name → metadata}.

        Each metadata dict carries `description`, `args` (dict from
        Skill.md frontmatter), `module_path`, and `body` (Skill.md body
        text, for any future use). Tools whose `tool.py` lacks
        `react_invoke` are excluded.
        """
        import yaml
        registry: Dict[str, Dict[str, Any]] = {}
        entries = []
        for root in getattr(self, "_tool_dirs", None) or [_TOOLS_DIR]:
            if not os.path.isdir(root):
                logger.warning(f"[{self.character_name}] tool directory {root} does not exist")
                continue
            entries += [os.path.join(root, e) for e in sorted(os.listdir(root))]
        for tool_dir in entries:
            entry = os.path.basename(tool_dir)
            if not os.path.isdir(tool_dir):
                continue
            skill_path = os.path.join(tool_dir, "SKILL.md")
            if not os.path.isfile(skill_path):
                skill_path = os.path.join(tool_dir, "Skill.md")
            tool_path = os.path.join(tool_dir, "tool.py")
            if not os.path.isfile(skill_path) or not os.path.isfile(tool_path):
                continue
            try:
                with open(skill_path, "r", encoding="utf-8") as f:
                    content = f.read()
            except Exception as e:
                logger.warning(f"[{self.character_name}] could not read {skill_path}: {e}")
                continue
            # Quick `react_invoke` check by file text — cheap; avoids
            # importing the module (which may have heavy side-effects
            # or missing deps).
            try:
                with open(tool_path, "r", encoding="utf-8") as f:
                    tool_src = f.read()
            except Exception as e:
                logger.warning(f"[{self.character_name}] could not read {tool_path}: {e}")
                continue
            if "def react_invoke" not in tool_src:
                logger.debug(
                    f"[{self.character_name}] discover_tools: {entry} has no "
                    f"react_invoke; skipping")
                continue
            # Parse frontmatter.
            if not content.startswith("---"):
                logger.warning(
                    f"[{self.character_name}] {skill_path}: no frontmatter")
                continue
            parts = content.split("---", 2)
            if len(parts) < 3:
                logger.warning(
                    f"[{self.character_name}] {skill_path}: malformed frontmatter")
                continue
            try:
                fm = yaml.safe_load(parts[1]) or {}
            except Exception as e:
                logger.warning(
                    f"[{self.character_name}] {skill_path}: yaml parse failed: {e}")
                continue
            name = str(fm.get("name") or entry).strip()
            description = str(fm.get("description") or "").strip()
            args_spec = fm.get("args") or {}
            if not isinstance(args_spec, dict):
                logger.warning(
                    f"[{self.character_name}] {skill_path}: `args` must be a mapping")
                args_spec = {}
            if not description:
                logger.warning(
                    f"[{self.character_name}] {skill_path}: missing `description`")
                continue
            if name in registry:
                logger.warning(
                    f"[{self.character_name}] duplicate tool name {name!r}; "
                    f"keeping first")
                continue
            registry[name] = {
                "description": description,
                "args": args_spec,
                "module_path": tool_path,
                "body": parts[2].strip(),
                # Declared in the frontmatter as `read_only: true`: the tool
                # only reads or computes. It does not store anything Jill
                # later recalls, act outside the process, message anyone, or
                # start further work. A research worker (chat/background.py)
                # is given only tools that declare it; a tool that does not
                # declare it is left out.
                "read_only": fm.get("read_only") is True,
            }
        return registry

    def _read_only_tools(self) -> List[str]:
        """Names of the discovered tools that declare `read_only: true` and
        are not omitted for this scenario, in catalog order."""
        omitted = set(getattr(self, "_omitted_tools", None) or [])
        return [n for n, m in self._discovered_tools.items()
                if m.get("read_only") and n not in omitted]

    def _invoke_tool_outside_turn(self, name: str, tool_args: Dict[str, Any],
                                  backend, character_name: Optional[str] = None,
                                  exec_scope: Optional[Dict[str, List[str]]] = None,
                                  limits: Optional[Dict[str, int]] = None,
                                  on_image: Optional[Any] = None) -> str:
        """Call a discovered tool from a background worker and return its
        OK:/EMPTY:/ERROR: observation. Unlike `_dispatch_discovered_tool`
        this touches no per-turn state: no $stepN resolution, no canvas, no
        image slot, no provenance slot, and the caller's own backend.
        `character_name` is the name the tool is called under when it is not
        the character's own (a research worker's name). A tool that runs in
        the sandbox (it takes `exec_scope`) is called only with a scope the
        caller names: without one the sandbox would show the whole checkout
        with no masks, so the call is refused. An image the tool returns
        (view-image) is handed to `on_image(data_uri, label)` when the caller
        gives one, and dropped otherwise."""
        mod = self._load_discovered_tool_module(name)
        invoke = getattr(mod, "react_invoke", None) if mod is not None else None
        if invoke is None:
            return f"ERROR: tool {name} failed to load"
        extra: Dict[str, Any] = {}
        import inspect as _inspect
        if "exec_scope" in _inspect.signature(invoke).parameters:
            if not exec_scope or not exec_scope.get("read"):
                return f"ERROR: {name} was not given a folder to work in"
            extra = {"exec_scope": exec_scope, "limits": limits}
        try:
            result = invoke(tool_args,
                            character_name=character_name or self.character_name,
                            backend=backend, logger=logger, **extra)
        except Exception as e:
            logger.warning(f"[{self.character_name}] tool {name} raised: {e}")
            return f"ERROR: {name} raised: {e}"
        if not isinstance(result, dict):
            return f"ERROR: {name} returned non-dict ({type(result).__name__})"
        text = str(result.get("text", "")).strip()
        status = result.get("status")
        if status == "ok":
            img = result.get("image")
            if on_image is not None and isinstance(img, dict) and img.get("data_uri"):
                label = str(img.get("label") or "image").strip()
                if backend.supports_image_input:
                    on_image(img["data_uri"], label)
                    text = (text + f" [{label} attached as an image below]").strip()
                else:
                    text = (text + f" [{label} not attached: this model route "
                                   f"does not accept images]").strip()
            return "OK: " + text
        if status == "empty":
            return "EMPTY: " + (text or f"{name} produced no result")
        return "ERROR: " + (text or f"{name} failed")

    def _render_discovered_tool_entry(self, name: str, meta: Dict[str, Any]) -> str:
        """Render one discovered tool's catalog entry as a prompt block."""
        # Build the example JSON shape from args.
        arg_keys = list((meta.get("args") or {}).keys())
        # Lead with `thought` + `tool`, then args by key.
        shape_parts = ['"thought": "<one terse sentence>"', f'"tool": "{name}"']
        for k in arg_keys:
            shape_parts.append(f'"{k}": <...>')
        shape = "{" + ", ".join(shape_parts) + "}"
        lines = [f"`{shape}` — {meta['description']}"]
        if arg_keys:
            arg_lines = []
            for k, v in (meta.get("args") or {}).items():
                arg_lines.append(f"    {k}: {v}")
            lines.append("  args:\n" + "\n".join(arg_lines))
        return "\n  ".join(lines) if len(lines) > 1 else lines[0]

    def _load_discovered_tool_module(self, name: str):
        """Lazy-load a discovered tool's module. Cached on the instance."""
        if not hasattr(self, "_tool_module_cache"):
            self._tool_module_cache: Dict[str, Any] = {}
        if name in self._tool_module_cache:
            return self._tool_module_cache[name]
        meta = self._discovered_tools.get(name)
        if meta is None:
            return None
        try:
            import importlib.util
            spec = importlib.util.spec_from_file_location(
                f"_chat_tool_{name.replace('-', '_')}", meta["module_path"])
            if spec is None or spec.loader is None:
                self._tool_module_cache[name] = None
                return None
            mod = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(mod)
            self._tool_module_cache[name] = mod
            return mod
        except Exception as e:
            logger.warning(
                f"[{self.character_name}] could not load tool {name}: {e}")
            self._tool_module_cache[name] = None
            return None

    def _canonical_tool_name(self, tool: Any) -> Optional[str]:
        """Resolve an emitted tool name against the discovered registry,
        tolerating hyphen/underscore drift ('fetch_text' → 'fetch-text').
        Exact match wins; the separator-swapped spelling is the only
        fallback. Returns None when neither spelling is registered, or
        when the tool is omitted for this scenario.

        Omitted tools resolve to None rather than being dispatched. Dropping
        them from the catalog alone is not enough: the last few turns'
        working logs are re-injected into every prompt, so a tool used
        before an ablation — or before an embodiment switch — is still
        demonstrated in context and gets re-emitted from memory (live miss:
        turn 2360, fac-status called under --world with the fac-* family
        already dropped). Returning None routes it to react.py's
        unknown-tool branch, whose error lists what *is* available, so the
        correction is self-serving. It also makes the cspred ablation cells
        honest — an ablated tool is now genuinely unreachable, not merely
        unadvertised."""
        if not isinstance(tool, str):
            return None
        omitted = set(self._omitted_tools or [])
        for cand in (tool, tool.replace('_', '-'), tool.replace('-', '_')):
            if cand in self._discovered_tools:
                return None if cand in omitted else cand
        return None

    def _dispatch_discovered_tool(self, name: str, action: Dict[str, Any],
                                  log: List[Tuple[str, str]]) -> str:
        """Resolve $stepN args, load the tool module, call react_invoke,
        translate the result into an OK:/EMPTY:/ERROR: observation."""
        mod = self._load_discovered_tool_module(name)
        if mod is None:
            return f"ERROR: tool {name} failed to load (see warning log)"
        invoke = getattr(mod, "react_invoke", None)
        if invoke is None:
            return f"ERROR: tool {name} has no react_invoke entry-point"
        # Strip the framing keys; resolve any $stepN bindings in remaining args.
        tool_args: Dict[str, Any] = {}
        for k, v in action.items():
            if k in ("thought", "tool"):
                continue
            if isinstance(v, str):
                tool_args[k] = self._resolve_react_value(v, log)
            else:
                tool_args[k] = v
        extra: Dict[str, Any] = {}
        # Only a tool that declares `exec_scope` is handed it (exec-script);
        # the other tools' entry points do not take it.
        import inspect as _inspect
        if "exec_scope" in _inspect.signature(invoke).parameters:
            extra["exec_scope"] = getattr(self, "_exec_scope", None)
        # Likewise `turn`: who or what started this turn, and when. For a
        # tool that acts only after a person has replied (research-project).
        if "turn" in _inspect.signature(invoke).parameters:
            current = getattr(self, "_current_turn", None) or {}
            extra["turn"] = {k: current.get(k) for k in ("kind", "source", "started_at")}
        try:
            result = invoke(
                tool_args,
                character_name=self.character_name,
                backend=self.backend,
                logger=logger,
                **extra,
            )
        except Exception as e:
            logger.warning(f"[{self.character_name}] tool {name} raised: {e}")
            return f"ERROR: {name} raised: {e}"
        if not isinstance(result, dict):
            return f"ERROR: {name} returned non-dict ({type(result).__name__})"
        status = result.get("status")
        text = str(result.get("text", "")).strip()
        # Structured provenance (source URLs / queries / paths) returned by
        # the tool. Never enters the prompt text — stashed for the ReAct
        # loop to attach to this iter's trace record, mirroring the
        # `_pending_tool_image` single-slot pattern.
        meta = result.get("meta")
        if isinstance(meta, list) and meta:
            self._pending_tool_meta = {"tool": name, "meta": meta}
        if status == "ok":
            # A tool may optionally return HTML for the USER to see
            # (generate-image). It goes to the canvas here, so showing it is
            # not a second step the model can leave out.
            html = result.get("display")
            if isinstance(html, str) and html.strip():
                shown = self._run_display(html, "html")
                if shown.startswith("OK"):
                    self._tool_displayed = True
                    text = (text + " [shown on the user's canvas]").strip()
                else:
                    text = (text + f" [not shown on the user's canvas: {shown}]").strip()
            # A tool may optionally return an image for the model to SEE
            # (e.g. camera-capture). The image bytes never enter the text log:
            # we stash a data-URI in the single most-recent slot and the ReAct
            # loop injects it into the next iteration's multimodal content
            # array. A text breadcrumb keeps the log self-explaining.
            img = result.get("image")
            if isinstance(img, dict) and img.get("data_uri"):
                label = str(img.get("label") or "image").strip()
                if self.backend.supports_image_input:
                    self._pending_tool_image = {"data_uri": img["data_uri"],
                                                "label": label}
                    text = (text + f" [{label} attached as an image below]").strip()
                else:
                    # Sending it would fail the next model call; say so instead.
                    text = (text + f" [{label} not attached: this model route "
                                   f"does not accept images]").strip()
            return "OK: " + text
        if status == "empty":
            return "EMPTY: " + (text or f"{name} produced no result")
        return "ERROR: " + (text or f"{name} failed")

    def _build_react_tool_catalog(self) -> str:
        """Build the numbered tool list shown in the ReAct system prompt.
        Conditionally includes inspect_external — and the bound external
        repo path — only when an external_repo is currently bound.
        The `yield` action (intentional multi-loop continuation) is
        offered on every turn: autonomous fires continue via a successor
        concern; user turns spawn a fresh agent_concern carrying the
        remainder, so user-assigned work continues without prodding. Tools
        whose name appears in self._omitted_tools (set per scenario via
        chat.omitted_tools, used by the cspred bench cf-cells) are
        filtered out so the affordance representation matches what is
        actually invokable. Numbers shift accordingly; the model handles
        all layouts fine."""
        external_repo = self._get_external_repo()
        tools: List[Tuple[str, str]] = [
            ("process_text",
             "`{\"thought\": \"<one terse sentence>\", \"tool\": \"process_text\", \"source\": <string|$stepN>, \"instruction\": <string>}` — "
             "LLM pass over text in context. Use to formulate queries, render results in your voice, extract info."),
            ("recall",
             "`{\"thought\": \"<one terse sentence>\", \"tool\": \"recall\", \"query\": <string>}` — "
             "READ-ONLY active recall over your own memory: full reasoning trace, conversation history, "
             "current companion model, current discourse state, log of persisted memories. Use when the "
             "user asks about prior turns ('what did we discuss?', 'you mentioned X earlier'), your "
             "earlier reasoning, or persistent state that may not be in your current prompt. The query "
             "is opaque to you — a subagent reads the files and returns a synthesized answer in `$stepN`. "
             "Read-only. Memories are written by reflection after the turn; the log it reads also holds "
             "memories since superseded or retired."),
            ("inspect",
             "`{\"thought\": \"<one terse sentence>\", \"tool\": \"inspect\", \"query\": <string>, "
             "\"continue\": <id, optional>}` — "
             "query your own codebase. A separate subagent (geofenced read-only to the repo root — `src/`, "
             "`docs/`, `tests/`, `measure/`; list/read/grep primitives) navigates the tree and returns a "
             "synthesized answer with file:line citations. Use when the user asks how you work, where something "
             "is implemented, what a module does, to read a design doc, or to verify a claim about your own "
             "code. **Named paths are fair game**: a request to read a specific file under the repo root "
             "(`docs/foo.md`, `measure/README.md`, `src/chat/bar.py`) belongs here — put the path in the query "
             "(e.g. \"read docs/learned-disposition-design.md and summarize it\"). This is the ONLY tool for "
             "paths under your own repo"
             + ("; `inspect_external` reaches a different tree entirely and cannot see them"
                if external_repo is not None else "")
             + ". Otherwise phrase as a natural-language question (e.g. \"where is the ReAct dispatch "
             "defined?\"). An answer that ends with a continuation id was cut by the "
             "subagent's step cap; calling again with that id in `continue` resumes that "
             "request for another round of steps, once, instead of asking afresh."),
        ]
        if external_repo is not None:
            tools.append(("inspect_external",
                "`{\"thought\": \"<one terse sentence>\", \"tool\": \"inspect_external\", \"query\": <string>, "
                "\"claims\": [<int>, ...], \"continue\": <id, optional>}` — "
                f"query the external project repo currently bound to this session: `{external_repo}`. "
                "`claims` is optional: when the query gathers evidence for enumerated claims, list their ids "
                "and the record of this request is filed under them. "
                "Same primitives as `inspect` (list/read/grep), different geofence — this is reading an external "
                "codebase as documentation, not introspection of your own substrate. Use ONLY when the user asks "
                "questions about THAT project (its code, README, structure, behavior). It cannot see your own "
                f"repo: a path like `docs/x.md` resolves under `{external_repo}` and will simply be missing — "
                "if the user names a file that is part of YOUR substrate, use `inspect` instead. Phrase as a "
                "natural-language question (e.g. \"how does this project structure its modules?\", "
                "\"what does the README say about installation?\", \"where is the main entry point?\"). "
                "An answer that ends with a continuation id was cut by the subagent's step cap; "
                "calling again with that id in `continue` resumes that request for another round "
                "of steps, once, and keeps it filed under the claims of the first call."))
        tools.append(("security",
            "`{\"thought\": \"<one terse sentence>\", \"tool\": \"security\", \"query\": <string>}` — "
            "investigate LAN state or local host security state. A separate subagent (read-only typed "
            "primitives: nmap host discovery + service scan, ss/ip for TCP+UDP sockets/routes/arp/interfaces "
            "with targets restricted to RFC1918 ranges; host probes for processes, logins, ssh auth failures, "
            "privilege events, SUID files, cron/systemd persistence points, user-level persistence "
            "(autostart, user units), accounts, authorized SSH keys, sshd config, containers, pending "
            "upgrades, the unattended-upgrades log, installed package versions; baseline diffing of SUID "
            "files / listening sockets / accounts / autostart / enabled units against the last stored "
            "snapshot; and — where a fenced sudoers entry is installed — the firewall ruleset, listener "
            "process attribution, and AppArmor detail) runs the probes and returns a synthesized answer. "
            "Use for LAN hosts, what's listening and what's exposed to the network, signs of intrusion or "
            "unexpected host activity, persistence-point review, and patch posture. No traffic capture, no "
            "root-only rootkit scanners. Phrase as a natural-language question (e.g. \"what hosts are on my "
            "LAN at 192.168.1.0/24?\", \"any signs of intrusion in the last day?\", \"what's listening on "
            "0.0.0.0 and does the firewall allow it?\")."))
        tools.append(("justify",
            "`{\"thought\": \"<one terse sentence>\", \"tool\": \"justify\", \"turn_seq\": <int, optional>}` — "
            "READ-ONLY provenance audit of one of your own replies in this conversation. Returns that "
            "reply's factual claims, each typed by grounding (retrieved / memory / user_asserted / context / "
            "inferred / model_prior) with the recorded evidence resolved: search sources with URLs, recalled "
            "memory notes with dates, the user's own words. Use when the user asks you to justify or source "
            "what you said ('justify your response', 'why should I believe that?', 'where did that come "
            "from?'). "
            "Omit `turn_seq` for your most recent reply — the normal case. Each reply is displayed to the "
            "user with its turn number, so they can name an OLDER one ('justify 2393', 'justify what you "
            "said in 2384'): pass exactly the number they gave. NEVER pass a number you inferred, "
            "remembered, or read off a memory note. If they refer to an earlier reply without giving a "
            "number, ASK which turn number rather than guessing — a trail for the wrong turn is real, "
            "well-formed, and about the wrong text, which is worse than no trail. The audit names the "
            "question it is answering; if that does not match what the user asked about, say so and stop "
            "instead of presenting it. NEVER reconstruct a provenance trail from recall or "
            "conversation memory — a remembered paraphrase is not a trail, and presenting one as "
            "justification defeats the audit. Present the returned "
            "trail faithfully: cite only the evidence it contains, never attribute sources to the original "
            "reply that the trail does not record. "
            "The source URLs and the verbatim quotes ARE the deliverable — a reply that describes evidence "
            "instead of naming it ('a comparative study', 'an academic analysis', 'a report on fatalities') "
            "is not a provenance reply at all. Carry each cited source's URL into your answer, and the quoted "
            "span for the claims that turn on one; the user has to be able to check them. "
            "Attribute at the granularity the trail records and no finer: when several claims cite ONE "
            "blended search step, say they came from that search over the sources it lists — do NOT pair "
            "individual claims to individual sources unless the trail records that pairing, and never name a "
            "source the trail does not contain. A quote is verbatim against the tool observation, which for a "
            "search step is a synthesis over its sources rather than the sources themselves — say so plainly "
            "instead of implying you read the primary documents. "
            "Report the grades as given and do NOT explain them: they are computed deterministically from "
            "grounding plus tags, so any rationale you offer for why something is graded as it is would be "
            "invented. Say plainly when a claim is model_prior (your "
            "background knowledge) or inferred rather than retrieved. Then AUDIT the trail before replying: "
            "each claim carries an ordinal grade (sourced > probable > unverified > suspect) and any "
            "'Audit note:' lines name specific checks for the weaknesses found — perform those checks with "
            "tools in this same turn, prioritizing the weakest link (e.g. verify a volatile model_prior "
            "fact; re-probe a negation drawn from an inadequate query). "
            "Report what you verify as a check performed now, separate from the recorded trail — "
            "and if it contradicts the original reply, lead with the correction rather than defending the "
            "reply. If justify returns EMPTY, relay the stated reason honestly."))
        if getattr(self, '_lived_sensors', None):
            # The same tools, not described as a program looking at itself.
            own_words = {
                "recall": "`{\"thought\": \"<one terse sentence>\", \"tool\": \"recall\", \"query\": <string>}` — "
                          "think back: search what I have said, been told, done, thought and kept, further back "
                          "than what is in front of me now. For what was talked of before, or anything I ought "
                          "to remember and do not see here. Changes nothing.",
                "inspect_external": "`{\"thought\": \"<one terse sentence>\", \"tool\": \"inspect_external\", "
                          "\"query\": <string>, \"continue\": <id, optional>}` — read the code and documents of "
                          f"the project at `{external_repo}` and get an answer with file and line. For a "
                          "question about that project; it sees no other. An answer that ends with a "
                          "continuation id was cut short; calling again with that id goes on with it, once.",
            }
            tools = [(n, own_words.get(n, d)) for n, d in tools]
        # Auto-discovered tools from src/tools/ (each exposes react_invoke).
        # Rendered between the built-in subagents and the display/respond
        # actions so the prompt's tool ordering matches its mental model:
        # think (process_text) → recall/inspect/security → real-world tools
        # (search-web, fetch-text, calculate, …) → present (display) →
        # finish (respond).
        for _name, _meta in self._discovered_tools.items():
            tools.append((_name, self._render_discovered_tool_entry(_name, _meta)))
        # Agent-to-agent messaging — only when the scenario has co-resident
        # peers (launcher injects config['peers'] from the character list).
        peers = getattr(self, '_peers', None) or []
        if peers:
            tools.append(("agent-say",
                "`{\"thought\": \"<one terse sentence>\", \"tool\": \"agent-say\", "
                "\"to\": <agent name>, \"text\": <string|$stepN>}` — "
                f"send a message to a co-resident agent (available: {', '.join(peers)}"
                + (", and Bruce" if getattr(self, '_lived_sensors', None) else "") + "). "
                "Non-terminal — the loop continues; follow with `respond` (or a silent "
                "exit on autonomous runs) as usual. The peer processes your message as "
                "its own turn; its reply, if any, arrives LATER as a new turn from that "
                "agent's name — never wait for it inside this loop. Use agent-say to "
                "INITIATE contact, delegate, or ask a peer something. When you are "
                "ANSWERING a turn that came FROM an agent, just use `respond` — it is "
                "delivered back to that agent automatically; agent-say would "
                "double-send. Exchanges carry a hard hop budget, so long ping-pong "
                "conversations get cut off: make each message complete and "
                "self-contained rather than chatty."
                + (" With `\"private\": true` Bruce is not shown what it says, only that "
                   "something private was sent; the one it goes to can read it."
                   if getattr(self, '_lived_sensors', None) else "")))
        # Self-minted concerns (2026-09-10, agreed with Jill). Offered in every
        # turn since 2026-09-22, fires included; live since 2026-10-04.
        from chat.concerns import (_MINT_RHYTHM_MIN_HOURS, _MINT_RHYTHM_MAX_HOURS,
                                   _PERSONAL_CONCERN_CAP, _PERSONAL_CONCERN_LIFETIME_RHYTHMS)
        tools.append(("mint",
            "`{\"thought\": \"<one terse sentence>\", \"tool\": \"mint\", "
            "\"text\": <one sentence>, \"instruction\": <string>, \"rhythm_hours\": <number>, "
            "\"personal\": <true, optional>}` — "
            "make something you noticed into a standing concern of your own. Use it when "
            "something snags mid-turn that the user did not ask about and that is worth "
            "following later: a thing that does not add up, a connection to earlier work, a "
            "question you want answered for its own sake. `text` is the interest in one "
            "sentence, as it will read in your prompt. `instruction` is what to do when it "
            "fires, written so a later run can act on it and tell whether it is settled: "
            "'check whether X still holds' rather than 'keep an eye on X'. `rhythm_hours` is "
            f"how often it fires, {_MINT_RHYTHM_MIN_HOURS} to {_MINT_RHYTHM_MAX_HOURS}. "
            "A concern too near an existing one revives that one instead; the population "
            "cap can refuse. One mint per turn. Set `personal` to true, and only you decide "
            "this, when the concern is something about the user's life that you want to "
            f"return to later. A personal concern has its own cap of {_PERSONAL_CONCERN_CAP} and "
            "does not count toward the other. It is shown in your prompt on every turn. When "
            "it fires, raise the thread only if the moment suits, and otherwise leave it. "
            "Retire it once you have raised the thread, whether in a fire or in conversation; "
            f"unretired, it is closed {_PERSONAL_CONCERN_LIFETIME_RHYTHMS} rhythms after its "
            "creation. Non-terminal — the loop continues."))
        # Read-only view of the live concern collections (2026-09-15, Jill's
        # proposal). Every turn, autonomous fires included: that is where the
        # agent reasons about its own queue.
        tools.append(("concern-state",
            "`{\"thought\": \"<one terse sentence>\", \"tool\": \"concern-state\", "
            "\"collection\": \"agent\"|\"user\"|\"both\", \"by_id\": <Note_N>, "
            "\"status\": \"active\"|\"satisfied\"|\"any\", \"has_instruction\": <bool>, "
            "\"min_activation\": <number>, \"seed\": <bool>}` — read your live concern "
            "collections, the same notes your prompt block is built from, with every field "
            "the block leaves out: the whole population against the cap, activation, seed "
            "or non-seed, whether a concern carries an instruction and can fire, rhythm, "
            "last fire, and for one `by_id` the instruction, wip and provenance in full. "
            "Every argument is optional; the default is the active agent concerns, highest "
            "activation first. Read-only: it changes nothing. Non-terminal — the loop "
            "continues."))
        # Retire by id (2026-10-30, agreed with Jill): the only way an agent
        # concern is abandoned from inside the loop.
        tools.append(("retire",
            "`{\"thought\": \"<one terse sentence>\", \"tool\": \"retire\", "
            "\"concern_id\": <Note_N>, \"reason\": <one sentence>}` — stop one of your "
            "active concerns for good: it no longer fires or revives, and is deleted "
            "after a week. Take the id from `concern-state`, never from memory. A "
            "concern you made with `mint` (`self_minted: True` in concern-state by_id) "
            "you may retire on your own judgement. Any other concern you may retire on your "
            "own judgement once everything it asks for has been done, in this turn or an "
            "earlier one. That includes follow-up work the system made from a turn that ended "
            "unfinished; for a message that did not reach another agent, done means "
            "delivered, not written. The reason you give "
            "says what was done. A watch that has found nothing yet is not done. "
            "Otherwise retire it only after the user has agreed to drop it: propose it in "
            "words first. Seed concerns and checks of your own claims "
            "are refused; user concerns are not yours to retire. The "
            "observation names the concern retired; check it is the one you meant. "
            "Non-terminal — the loop continues."))
        # Changing a concern through the concern rules (2026-12-02, Bruce's
        # request, agreed with Jill). chat/notes.py says what each kind of
        # concern allows.
        tools.append(("revise",
            "`{\"thought\": \"<one terse sentence>\", \"tool\": \"revise\", "
            "\"concern_id\": <Note_N>, \"text\": <one sentence>, \"instruction\": <string>, "
            "\"rhythm_hours\": <number>, \"wip\": <string>, \"context\": <string>, "
            "\"reopen\": true, \"reason\": <one sentence>}` — change one of your concerns. "
            "Give `concern_id` (from `concern-state`, never from memory), `reason`, and only the "
            "fields to change. On your own non-seed concerns: `text`, `instruction`, "
            "`rhythm_hours` (" + f"{_MINT_RHYTHM_MIN_HOURS} to {_MINT_RHYTHM_MAX_HOURS}" + "), "
            "`wip` (an empty string clears it), and `reopen` for one you retired or that was "
            "satisfied; the population cap applies to a reopen. On a seed concern only `wip`: "
            "its text, instruction and rhythm come from the scenario file, so propose a change "
            "to the user in words. On a user concern only `context`: it is your model of the "
            "user, and its text is theirs. System-spawned concerns cannot be revised. Every "
            "change is logged with what it replaced. Non-terminal — the loop continues."))
        # Correcting her memories (2026-12-02, agreed with Jill):
        # chat/notes.py _run_memory; the flag comes from memories.py.
        tools.append(("memory",
            "`{\"thought\": \"<one terse sentence>\", \"tool\": \"memory\", "
            "\"op\": \"supersede\"|\"retire\"|\"keep\"|\"restore\", \"id\": <Note_N>, "
            "\"by\": <Note_N>, \"reason\": <one sentence>}` — correct one of your memories. "
            "`supersede` (id, by): the memory `by` replaces `id`. `retire` (id): `id` was "
            "wrong and nothing replaces it. `keep` (id): a memory shown as `[flagged]` still "
            "holds; clears the flag. `restore` (id): undo a supersede or retire. A superseded "
            "or retired memory is no longer recalled. `reason` is required and says what was "
            "wrong or what replaced it; that you would rather not have a memory is not a "
            "reason. This covers memories about the user too. Find ids with `note` search, "
            "scope memories, or from a `[Note_N]` tag in your recalled memories. Every change "
            "is logged with the state it replaced. Non-terminal — the loop continues."))
        # Her own Notes and Collections (2026-12-02, Bruce's request, agreed
        # with Jill): a store of her own, chat/notes.py.
        from chat.notes import NOTE_MAX_CHARS, NOTE_CAP
        tools.append(("note",
            "`{\"thought\": \"<one terse sentence>\", \"tool\": \"note\", "
            "\"op\": \"create\"|\"read\"|\"update\"|\"delete\"|\"search\"|\"list\", "
            "\"name\": <string>, \"text\": <string|$stepN>, \"collections\": [<name>, ...], "
            "\"query\": <string>, \"collection\": <name>, "
            "\"scope\": \"mine\"|\"concerns\"|\"memories\", \"id\": <Note_N>, "
            "\"reason\": <one sentence>}` — "
            "your own Notes: text you keep on purpose and come back to by name, such as a "
            "working paper, a list, or the state of something you are following. They are not "
            "in your automatic memory recall; you reach them with this tool. "
            "`create` (name, text, optional collections to put it in) refuses a name that "
            "exists; `update` (name, text) replaces the whole text; `read` (name); "
            "`delete` (name, reason) keeps a copy in a graveyard file; `list` (optional "
            "collection) shows each Note's size and when it was last read and written, least "
            "recently used first. `search` (query, optional collection) returns the passages "
            "nearest in meaning, with the Note's name. "
            f"A Note holds at most {NOTE_MAX_CHARS:,} characters; you can keep {NOTE_CAP} "
            "Notes, and when that is full you choose one to delete. "
            "With `scope` \"concerns\" or \"memories\", `search` and `read` (by `id`) look "
            "at your concerns or your memories instead, read-only; change a concern with "
            "`revise`. Non-terminal — the loop continues."))
        tools.append(("collection",
            "`{\"thought\": \"<one terse sentence>\", \"tool\": \"collection\", "
            "\"op\": \"create\"|\"add\"|\"remove\"|\"read\"|\"delete\"|\"list\", "
            "\"name\": <string>, \"description\": <string>, \"note\": <note name>, "
            "\"reason\": <one sentence>}` — group your own Notes. `create` (name, description); "
            "`add` and `remove` (name, note) put a Note in or take it out, and the Note itself "
            "stays; `read` (name) shows the description and each member with its start; "
            "`delete` (name, reason) removes the Collection and keeps its Notes; `list`. "
            "Every Note is also in the Collection 'all', which cannot be changed. A Note can be "
            "in several Collections. `note search` with `collection` searches one of them. "
            "Non-terminal — the loop continues."))
        # Background work (2026-10-01, agreed with Jill): an existing tool run
        # on a thread, its result delivered into the next turn.
        no_inspect = 'inspect' in (self._omitted_tools or [])
        tools.append(("dispatch",
            "`{\"thought\": \"<one terse sentence>\", \"tool\": \"dispatch\", "
            "\"label\": <short name>, \"run\": "
            + ("" if no_inspect else "\"inspect\"|") + "\"search-web\"|\"research\", "
            "\"query\": <string>, \"tools\": [<tool name>, ...] (optional, research only), "
            "\"legs\": <1 to 4> (optional, research only), "
            "\"folder\": <path> (optional, research only), "
            "\"done_when\": <string> (optional, research only), "
            "\"measure\": <command> (optional, needs folder), "
            "\"rubric\": <string> (optional, needs measure)}` — "
            + ("run `search-web` or `research`" if no_inspect
               else "run `inspect`, `search-web` or `research`")
            + " in the background and carry on with this turn. "
            "`research` is a separate worker with no memory of this conversation: it gets only "
            "the query, so the query must say what to find, from which kind of source, and for "
            "what period, and when a person asked the question, include it in their own words. "
            "Anything you found or chose yourself before dispatching, such as a figure, a "
            "conclusion or a list of topics, goes in the query only under the heading "
            "\"Unverified leads:\", for the worker to check. Findings from an earlier "
            "worker's report may be given with their quotations and sources, as that report's findings. "
            "It works in legs of 12 steps and runs one leg unless you give "
            "`legs`. With more, when a leg runs out of steps the next starts from the "
            "worker's own notes, without waking you, up to `legs` legs, 30 minutes and 60 "
            "steps in all; give more than one for a question that needs several sources "
            "read. Its tools: "
            + ", ".join(self._research_tool_names()) + ". All of them only read or compute, "
            "except that `obsidian` can also write: a worker's notes go to "
            "`CW/<your name>-worker-<label>/` in the vault, not to your own area. `tools` "
            "narrows the list for one worker. The label of a research dispatch is the "
            "worker's name, so it may contain only letters, digits, hyphens and "
            "underscores. It reports findings as claim, exact quotation and source, then what it "
            "could not verify and what it did not reach. Under the report a program adds a "
            "QUOTE CHECK: each quotation compared with the text the worker's tools returned, "
            "marked found or NOT FOUND. With `folder`, the worker can also run code: it gets "
            "`exec-script` in a sandbox that shows it that one folder, read-only, and a "
            "directory of its own to write in, with no network and nothing else of the "
            "checkout. The folder must be one your own exec-script can read. Use it for "
            "work on data files, where the figures must come from a script, and for "
            "building a page or small app: such a worker also has a headless browser and "
            "`view-image`, so it can take a screenshot and look at it. What it "
            "writes is kept in `scratch/<your name>-worker-<label>/`. "
            "`done_when` is the condition for the work to count as finished. The worker "
            "works toward it and gives no verdict on it. Under the report the harness "
            "repeats the condition next to the QUOTE CHECK count, or, for bench work, "
            "next to what its own run of the measure printed. The verdict is yours to "
            "give: met, partly met or not met. Take each thing the condition asks for "
            "in turn and judge it from what the report contains (its findings, "
            "quotations, files and GAPS) and from those harness lines. A statement by "
            "the worker that the condition is met is not evidence that it is. Where the "
            "condition asks for a source, for a quotation, or for a figure taken from a "
            "source, a quotation marked NOT FOUND does not count toward it. For bench "
            "work the measure checks only what its command tests; anything else the "
            "condition asks for rests on the worker's word, and your verdict says "
            "which parts those are. When a person "
            "asks you to research something and says when it is done, run it as a "
            "research dispatch, give their condition as `done_when` in their own words, "
            "and choose the legs for the size of the job. A task does not go on by "
            "itself when its condition is not fully met. If more is worth doing, dispatch again with what "
            "the report found and what is still missing in the query: the new worker "
            "starts without the earlier worker's notes. Tell the person your verdict and "
            "the reason for it. "
            "`measure` makes it bench work: improving files in `folder` against a "
            "command the person gives, such as a benchmark, a test run or a script that "
            "takes screenshots. A measure reads the files to measure from the directory "
            "named by $TARGET and names its own script by its place in the folder, for "
            "example `python3 bench.py $TARGET/terrain.py`. Every run of it, including the "
            "run on the worker's copy, starts in the folder: the worker copies the whole "
            "folder to its own directory and measures the original with TARGET set to "
            "the folder and its copy with TARGET set to that directory. A script named "
            "under $TARGET (`$TARGET/bench.py`) would be the worker's copy of it. Give the "
            "person's measure as `measure` exactly as they wrote it, as with `done_when`: "
            "do not add a `cd` or change any path in it. If it does not read $TARGET, or "
            "names its script under $TARGET, tell the person and ask them to change it "
            "rather than changing it yourself. Write a measure yourself only when the "
            "person asks you to. The worker changes only what the query allows, and "
            "reports BASELINE, RESULT, FILES, CHANGES and GAPS in place of findings. Put "
            "what may change in the query. When the task ends the harness runs the "
            "command again on the worker's files and adds what it printed (the baseline "
            "is the worker's own run and is not run again), and a CHANGE LIST of the "
            "files and functions that differ. A command must finish within 5 minutes, "
            "or neither the worker nor the harness can run it; say so to the person if "
            "their measure would take longer. `rubric` is for quality that a person "
            "judges, such as how a game looks: a separate model call, not the worker, "
            "applies it to what the command printed and to the images it wrote under "
            "$SCRATCH (images written anywhere else are not found). Before "
            "a bench result is merged anywhere, someone reads its diff: you, a fresh "
            "review or the person, because a measure cannot show a change that works "
            "only for the case it measures, such as a hard-coded constant. "
            "A worker with a further leg still to run may end a "
            "leg with a question for you; it then waits, and you answer with `task`. "
            "It returns at once. Results are held until every dispatch you have running has "
            "finished; then each result, or its failure, is put "
            "in the input of your next turn of any kind under 'Background results', tagged "
            "with the label and the query, and is shown there once only. Give each dispatch "
            "a label you will recognise later; a label still running cannot be reused. At "
            "most three run at once. The result is a tool's output, not your own reasoning: "
            "check it as you would any other observation. Non-terminal — the loop continues."))
        # Research inside the turn, and the control of research tasks
        # (2026-11-27, agreed with Jill).
        tools.append(("research",
            "`{\"thought\": \"<one terse sentence>\", \"tool\": \"research\", "
            "\"query\": <string>, \"tools\": [<tool name>, ...] (optional)}` — "
            "the same worker as a research dispatch, run inside this turn: the turn waits "
            "for it: one leg of 12 steps, and after 3 minutes it is told to report (a tool "
            "call already under way finishes first). Use it when your reply will "
            "state a figure, a quotation or what a document says, and you have not read "
            "that source in this turn: the worker reads the source and its report carries "
            "the QUOTE CHECK. `search-web` returns a model's summary of sources and is "
            "not a substitute for that. For a question with several independent parts, "
            "or one that needs more than a few minutes, dispatch workers instead and "
            "tell the person you will report when they finish. For a fact you can state "
            "from the prompt or from this turn's observations, use neither. The worker "
            "gets only the query; what may go in it is as for a research dispatch. Non-terminal — the loop continues."))
        tools.append(("task",
            "`{\"thought\": \"<one terse sentence>\", \"tool\": \"task\", "
            "\"op\": \"list\"|\"status\"|\"answer\"|\"stop\"|\"resume\", "
            "\"label\": <the dispatch label>, \"text\": <string, for answer>}` — "
            "research tasks you dispatched. `list` shows every task and its state. "
            "`status` shows one: its legs, steps, time, its question if it is waiting, "
            "and its last interim report. `answer` gives a waiting worker your answer "
            "and starts its next leg. `stop` ends a task; it still reports what it had "
            "found, with the quote check. `resume` continues a task that a restart cut "
            "off. Non-terminal — the loop continues."))
        # The action list (2026-10-22, Bruce's request, agreed with Jill).
        tools.append(("actions",
            "`{\"thought\": \"<one terse sentence>\", \"tool\": \"actions\", "
            "\"op\": \"add\"|\"list\"|\"done\"|\"edit\", ...}` — Bruce's action list, kept "
            "for him; the tool makes every change, so you never rewrite it. "
            "`add`: `text` (what to do) and `context` (why it exists: who or what prompted "
            "it) are required; `due` (any wording), `remind_at` (local time, "
            "YYYY-MM-DD HH:MM) and `follows` (the id of a done item this reopens) are "
            "optional; returns the new item's id. `list`: `which` is \"open\" (default) "
            "or \"all\". `done`: `id`; done is final and cannot be undone. `edit`: `id` "
            "and any of `text`, `context`, `due`, `remind_at` (an empty value clears `due` "
            "or `remind_at`); a done item cannot be edited. A `remind_at` fires once at "
            "that time: Bruce is emailed, and you get a turn to put it on the canvas. "
            "Nothing repeats; a recurring job belongs in Bruce's schedule. Non-terminal "
            "— the loop continues."))
        tools.append(("display",
            "`{\"thought\": \"<one terse sentence>\", \"tool\": \"display\", "
            "\"content\": <string|$stepN>, \"format\": \"markdown\"|\"html\"}` — "
            "**USE THIS** whenever the user asks to *show / display / draw / render / visualize / "
            "put on screen*, OR whenever the answer is fundamentally structured (multi-row tables, "
            "diagrams via inline SVG, side-by-side comparisons, multi-section walk-throughs). "
            "Pushes rich content to the canvas window so the user can SEE it, not just read it. "
            "Non-terminal — the loop continues; immediately follow with a brief `respond` so the "
            "chat conversation gets a textual reply too (e.g. \"posted it on screen — let me know if "
            "you want X\"). "
            "**Even if your data is incomplete or imperfect, render what you DO have** — the user "
            "asked to see it; don't decline because the picture isn't full. Acknowledge the gap "
            "verbally in `respond`. "
            "Default `format=markdown` (safer, easier to author). Use `format=html` for inline "
            "SVG (diagrams, drawings, illustrations), multi-column layout, or custom styling. "
            "**Line breaks matter**: markdown needs real `\\n` newlines in the content string "
            "for headings, lists, and paragraphs to render — don't collapse your source to a "
            "single line, or `### Title` and `- bullet` show up as literal text. "
            "**Drawings / illustrations**: when the user says *draw / sketch / illustrate / "
            "diagram*, generate inline `<svg>...</svg>` yourself — cheap, immediate, no "
            "external dependency. Image search is for *photos* or specific existing images "
            "the user named — not for whimsical drawings you can produce yourself. "
            "**Photos from the web**: `format=html` with "
            f"`<img src=\"http://127.0.0.1:{os.environ.get('CANVAS_HTTP_PORT', '8789')}"
            "/proxy?url=<url>\">`. The URL must be a "
            "**direct image-file URL** (e.g. `cdn.example.com/photo.jpg`), NOT a webpage that "
            "contains the image. Page URLs through the proxy produce broken-image icons — "
            "the proxy faithfully returns whatever bytes the URL yields, and `text/html` "
            "cannot render inside `<img>`. If you only have a page URL (a search hit, a "
            "stock-photo landing page, an article), `fetch-text` it first and use "
            "`metadata.html_metadata.images.og_image` — that's what that field is for."))
        tools.append(("respond",
            "`{\"thought\": \"<one terse sentence>\", \"tool\": \"respond\", \"text\": <string|$stepN>}` — "
            "final reply, exits loop. Must be in your voice; pass search-web/fetch-text results through process_text "
            "first or write the reply yourself. "
            "Describe only work you ACTUALLY DID in this run — the actions above are the "
            "whole record of it. Never report being partway through, having vetted or "
            "polished or narrowed something, unless the steps that did so are visibly in "
            "this run. If you owe work you have not started, either start it now or exit "
            "with `yield`; do NOT `respond` with a progress report on work that has not "
            "happened. Saying 'I haven't started this yet' is always available and always "
            "better than inventing a status."
            + (" When you answer one of the others, `\"private\": true` keeps what you write "
               "from Bruce's screen. An answer to a private message is private unless you "
               "put `\"private\": false`. What you write to Bruce himself cannot be private."
               if getattr(self, '_lived_sensors', None) and getattr(self, '_peers', None) else "")))
        from chat.react import REACT_MAX_ITERS
        tools.append(("yield",
            "`{\"thought\": \"<one terse sentence>\", \"tool\": \"yield\", "
            "\"next\": <string>, \"text\": <string, optional>}` — "
            f"this run has a hard cap of {REACT_MAX_ITERS} actions. When the task genuinely "
            "needs more than the remaining budget, or the next step must wait on a slow "
            "external process (smelting, a long transfer, someone else acting), end at a "
            "CLEAN boundary with `yield` instead of stopping with the plan unexecuted: a "
            "follow-up run will execute `next` as its instruction, without anyone prodding. "
            "Write `next` imperatively and self-contained — state what is "
            "already done, what remains, and every specific the follow-up must not rediscover "
            "(names, ids, paths, values found so far). `text` posts a brief status "
            "line to the conversation — ALWAYS include it when answering a user turn, so they "
            "hear where things stand; on autonomous runs omit it to stay silent. Exits the "
            "loop. Use `respond` when the work is DONE. Work remaining is not by itself a "
            "reason to `yield`: while you can still make progress in this run, keep "
            "working. `yield` is for when you cannot."))

        omitted = set(self._omitted_tools or [])
        if omitted:
            kept = [(name, descr) for name, descr in tools if name not in omitted]
            dropped = [name for name, _ in tools if name in omitted]
            logger.info(f"[{self.character_name}] _build_react_tool_catalog: omitted_tools active, dropped={dropped}")
            tools = kept
        # A schedule item's tool limit for this turn (chat/background.py).
        tools = [(name, descr) for name, descr in tools
                 if not self._turn_refuses_tool(name)]

        numbered = "\n".join(f"{i}. {descr}" for i, (_, descr) in enumerate(tools, start=1))
        return "Tools (each emission picks ONE):\n" + numbered + "\n"
