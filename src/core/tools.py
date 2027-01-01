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
                # only reads or computes. It does not store anything the agent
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
            extra["limits"] = getattr(self, "_script_limits", None)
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

    # ---- places that an extension fills in ----

    def _build_react_tool_catalog(self) -> str:
        """The list of what can be done, as the prompt gives it."""
        raise NotImplementedError

