"""Codebase-inspection subagent — a thin, persona-less ReAct loop that
answers queries about a source tree by reading files within a fixed root.

Two entry points share the same loop, parser, and primitives:

  - inspect(...)          — self-introspection over the agent's own src/.
  - inspect_external(...) — read an external project repo bound for the
                            session (sticky binding via Note + YAML).

Both go through Jill's ReAct loop. The ReAct LLM picks tools by referent
("about myself" → inspect, "about <named repo>" → inspect_external) and
calls them with the same shape ({tool, query}); the geofence and prompt
framing differ, the rest is shared.

Architectural notes:
- Backend is whatever the caller passes — by default this is the main
  character's backend (self.backend in chat_loop), so per-scenario YAML
  decides the model. No per-subagent backend overrides.
- Primitives are intentionally minimal and read-only: list, read (with
  optional line range), grep (via ripgrep), respond.
- All file paths resolve within repo_root; path traversal AND symlink
  escape are rejected.
- list is git-aware when repo_root is a git checkout (uses
  `git ls-files -co --exclude-standard` so tracked + uncommitted-not-
  ignored files are visible, gitignored noise is hidden). Falls back to
  raw filesystem with a small deny-list for non-git directories.
- grep shells out to `rg` (ripgrep), which already respects .gitignore
  inside git checkouts and skips binaries by default. Required at
  runtime; absence produces an ERROR observation rather than a silent
  fallback so the failure is loud.
- read refuses gitignored paths (via `git check-ignore`) so all three
  primitives respect the same boundary. The geofence (_safe_resolve)
  is the authoritative path-traversal layer; the gitignore check is an
  additional discipline layer keeping generated / runtime artifacts
  out of read output.
- `excludes` (2026-09-05): paths the caller names as documentation, not
  evidence — the engagement's claim sources and any docs directory. read
  and cite refuse them, grep skips them, list still shows them marked, so
  a claim about a document's existence can be settled while its text
  cannot be cited as evidence for a claim about the software. Enforced
  here because instruction alone did not hold: told that its own claim
  source was not evidence, the auditor still cited README lines.
"""

from __future__ import annotations

import json
import logging
import re
import shutil
import subprocess

from chat.subagents.subagent import Subagent
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

from utils.repo_map import get_map, render_map

logger = logging.getLogger(__name__)

_MAX_ITERS = 12
_MAX_READ_CHARS = 10_000
_MAX_GREP_HITS = 50
#: Files enumerated in a capped result's list; past this the pattern is
#: too broad to be a targeted question and the note says so.
_MAX_GREP_FILES_LISTED = 200
_MAX_LIST_ENTRIES = 200
#: The most lines one `cite` carries. A span this long is a file, not a
#: citation, and the auditor's context is what it would land in.
_MAX_CITE_LINES = 200
#: Spans one `cite` call may carry (Jill, 2026-09-12): an extraction order
#: over a file group then finishes inside the step cap. The product with
#: _MAX_CITE_LINES bounds one observation; the subagent chose the spans.
_MAX_CITE_SPANS = 10

# Filesystem-fallback deny list (used when repo_root isn't a git checkout).
# Inside git checkouts, .gitignore handles this and the deny list is
# unused. Names match common cache / build / vendored-deps directories
# across language ecosystems.
_LIST_DENY_NAMES = {
    '__pycache__', '.git', '.mypy_cache', '.pytest_cache', '.ruff_cache',
    'node_modules', '.venv', 'venv', 'dist', 'build', 'target',
    '.next', '.cache', '.tox',
}
_LIST_DENY_SUFFIXES = ('.pyc', '.pyo', '.so', '.bak', '.faiss', '.meta')


# ---------------------------------------------------------------------------
# System prompt
# ---------------------------------------------------------------------------


_MAP_TOOL_ENTRY = (
    '{"thought": "<one sentence>", "tool": "map", "path": '
    '"<relative_dir>?"} — the repository map: directories with '
    "recursive file and line counts and a role word for the kind of "
    "files each holds, plus the files of the directory asked for. "
    "Without `path`, the root and two levels below it; with `path`, "
    "that subtree. Generated once per tree state and cached, so a "
    "call is cheap. Roles describe organization, not behavior."
)

_TOOL_ENTRIES = [
    ('{"thought": "<one sentence>", "tool": "list", "path": '
     '"<relative_dir>?"} — list files and subdirs. `path` is '
     "optional, defaults to repo root. Pass a relative subdir "
     "(e.g. `chat`, `tools/search-web`) to navigate deeper. "
     "Output: one entry per line, format `<name>\\t<size_or_DIR>` "
     "for each file/subdir; in git checkouts, gitignored entries "
     "are hidden automatically."),
    ('{"thought": "...", "tool": "read", "file": "<relative_path>", '
     '"start_line": <int?>, "end_line": <int?>} — read a file. Omit '
     "start_line/end_line to read the whole file (capped at ~10K "
     "chars; use line ranges for larger files). Lines are 1-indexed; "
     "output format is `lineno|content`."),
    ('{"thought": "...", "tool": "grep", "pattern": "<regex>", '
     '"path": "<relative_path>?"} — ripgrep over the repo. `path` is '
     "optional and may be a single file OR a subdirectory. Pattern "
     "is a regex (rg's default syntax). Output format is "
     "`<relative_path>:<lineno>:<content>` per hit, grouped by file, "
     f"densest file first, {_MAX_GREP_HITS} lines in all shared across the "
     "matching files. The first line gives the totals; a file cut short "
     "ends with `(+N more in this file)`; files that got no line are "
     "listed after with their hit counts, so you can grep or read them."),
    ('{"thought": "...", "tool": "cite", "spans": [{"file": '
     '"<relative_path>", "start_line": <int>, "end_line": <int>}, ...]} — '
     "carry those lines into your answer VERBATIM. The tool copies them "
     "from the files and appends them under a CITED heading after your "
     "respond text, in the order you gave; you never retype them. Up to "
     f"{_MAX_CITE_SPANS} spans per call, each at most {_MAX_CITE_LINES} "
     "lines; the single-span form `\"file\", \"start_line\", \"end_line\"` "
     "also works. Use it for every span the caller will quote as evidence. "
     "Cite spans as soon as you have located a group; do not defer citation "
     "to a final step. Cited spans are carried forward even if you hit the "
     "step cap."),
    ('{"thought": "...", "tool": "respond", "text": "<answer>"} — '
     "final answer to the query, exits the loop. Refer to what you cited "
     "by path and line numbers (`src/chat/chat_loop.py:1860`) and say what "
     "each span shows — the lines themselves follow your text, copied by "
     "the tool."),
]


def _build_system_prompt(repo_root: Path, mode: str,
                         map_enabled: bool = True) -> str:
    """Static system prompt — describes the subagent's role, the geofence
    root, and read-strategy discipline for code. Stable across all calls
    in a session, caches well on the anthropic route.

    `mode` is 'self' (the agent's own substrate) or 'external' (a project
    repo bound for this session). The two differ only in the framing line
    above the geofence; primitives and discipline are identical.

    `map_enabled` False drops the `map` primitive, its tool entry and the
    two sentences that send the model to it. The claims workflow runs
    that way (chat_loop's `subagent_map`); Jill's own calls keep it.
    """
    if mode == 'external':
        framing = (
            "You are a codebase-inspection subagent. You answer questions "
            "about an external project repo by reading its files. You have "
            "no persona, no goals beyond the current query, and no memory "
            "of your own past calls — each invocation is independent.\n"
            "\n"
            "This is an external project, not your own substrate. Read it "
            "as documentation. "
            + ("When the query does not name a specific path, call `map` "
               "first, then drill in; when it names a path, go straight to "
               "it. " if map_enabled else
               "When the question is about overall shape or unfamiliar "
               "terrain, list the root and read README.md / similar "
               "top-level docs first; then drill in. ")
            + "The repo's conventions may not match anything in your "
            "training — verify by reading."
        )
    else:
        framing = (
            "You are a codebase-inspection subagent. You answer questions "
            "about a source tree by reading its files. You have no persona, "
            "no goals beyond the current query, and no memory of your own "
            "past calls — each invocation is independent."
        )
    return (
        f"{framing}\n"
        "\n"
        f"Repo root (geofence): {repo_root}\n"
        "All file paths are relative to this root. Navigation outside "
        "the root is not possible.\n"
        "\n"
        "## Read strategy\n"
        "\n"
        "**Read cap: ~10K characters per `read` call.** Long files "
        "truncate. For source files larger than ~300 lines, prefer "
        "`grep` for a literal symbol / phrase / definition keyword, "
        "then a narrow `read` line range (e.g., 30-line window) around "
        "the hits. Whole-file reads are appropriate for short modules "
        "(~<300 lines) where you need full context.\n"
        "\n"
        "Code-specific reading patterns that work well:\n"
        "- 'Where is X defined?' → grep `def X\\b|class X\\b`, then read "
        "  a window around the hit.\n"
        "- 'What calls Y?' → grep `\\bY\\(` (or just `Y` for broader "
        "  matches), inspect each call site.\n"
        "- 'How does Z work?' → list the directory, identify the right "
        "  file from filenames, then read the function body or the "
        "  whole file if short.\n"
        "- 'Show me the test for W' → list the tests/ or measure/ tree, "
        "  then grep for `W` within tests.\n"
        "\n"
        "## Tools (one JSON object per emission)\n"
        "\n"        + "\n".join(f"{n}. {entry}" for n, entry in enumerate(
            ([_MAP_TOOL_ENTRY] if map_enabled else []) + _TOOL_ENTRIES, 1))
        + "\n"
        "\n"
        "## Discipline\n"
        "\n"
        "- **You have no model of the codebase prior to this call.** Do "
        "  not assume conventions, file locations, or APIs from training "
        "  data — verify by reading. The repo may have idiosyncratic "
        "  structure.\n"
        "- **Pick the right primitive for the query type before any "
        "  tool call:**\n"
        "    * 'Where is X' / 'what calls Y' → grep first.\n"
        "    * 'How does this directory work' → list first, then read the "
        "  obvious entry-point file (e.g. `__init__.py`, `main.py`, the "
        "  largest file by name relevance).\n"
        "    * 'Show me the implementation of Z' → if you know the file, "
        "  read directly; if not, grep then read around the hit.\n"
        + (("- **Orientation is one call.** If the query does not name a "
            "  specific path, call `map` first, then grep and read; a "
            "  subtree with `path` when the root view is not enough. If the "
            "  query names a path, skip the map and go to it.\n")
           if map_enabled else "")
        + "- **Don't loop blindly.** If grep returns 50 hits, narrow the "
        "  pattern rather than reading every hit. If a read truncates, "
        "  use a tighter line range.\n"
        "- **Cite paths and line numbers in the final answer.** Format: "
        "  `<relative_path>:<lineno>` or `<relative_path>:<start>-<end>`. "
        "  The caller verifies against actual source.\n"
        "- **Never retype file content as a quotation.** A span the caller "
        "  needs word for word goes through `cite`; a retyped quote is a "
        "  paraphrase the caller cannot resolve.\n"
        "- **If the codebase does not contain what's asked, say so "
        "  plainly** — do not speculate beyond evidence.\n"
        "- Output ONLY one JSON object per emission. No prose, no "
        "  markdown fences."
    )


# ---------------------------------------------------------------------------
# Path resolution and helpers
# ---------------------------------------------------------------------------

def _safe_resolve(repo_root: Path, name: str,
                  must_be_dir: bool = False,
                  must_be_file: bool = False) -> Optional[Path]:
    """Resolve a path within repo_root; reject path traversal AND symlink
    escape. Returns the resolved path or None on rejection."""
    if name is None:
        return None
    name = str(name).strip()
    if name in ('', '.', './'):
        candidate = repo_root.resolve()
    else:
        try:
            candidate = (repo_root / name).resolve()
        except Exception:
            return None
    try:
        root = repo_root.resolve()
    except Exception:
        return None
    try:
        rel = candidate.relative_to(root)
    except ValueError:
        return None
    # NOTHING UNDER .git IS READABLE OR CITABLE. Inside a checkout, read
    # gates on gitignore and list on `git ls-files`, and `.git` is neither
    # tracked nor ignored, so a model that guessed the path read
    # `.git/packed-refs` and three findings cited it (chhoto, 2026-09-12).
    # Checked here, the one place every primitive resolves through, on the
    # RESOLVED path's parts, so a tracked symlink into .git is caught too
    # (Jill, 2026-09-12). The call sites say why in their own message.
    if '.git' in rel.parts:
        return None
    if must_be_dir and not candidate.is_dir():
        return None
    if must_be_file and not candidate.is_file():
        return None
    return candidate


def _rel_to_root(repo_root: Path, p: Path) -> str:
    """Render a resolved path as a string relative to repo_root."""
    try:
        return str(p.relative_to(repo_root.resolve()))
    except ValueError:
        return str(p)


def _is_hidden_or_denied(p: Path) -> bool:
    """Filesystem-fallback filter for non-git directories."""
    if p.name.startswith('.'):
        return True
    if p.name in _LIST_DENY_NAMES:
        return True
    if p.is_file() and any(p.name.endswith(s) for s in _LIST_DENY_SUFFIXES):
        return True
    return False


def _excluded(rel: str, excludes: Optional[List[str]]) -> bool:
    """Whether a path relative to the root is one the caller excluded: the
    entry itself, or anything under an entry given as a directory."""
    if not excludes:
        return False
    rel = rel.strip().lstrip("./")
    for e in excludes:
        e = str(e).strip().lstrip("./").rstrip("/")
        if not e:
            continue
        if rel == e or rel.startswith(e + "/"):
            return True
    return False


def _is_git_checkout(repo_root: Path) -> bool:
    """True if `<repo_root>/.git` exists (as a dir for a normal checkout
    or as a file for a worktree). The `git` binary is also required."""
    try:
        if not (repo_root / '.git').exists():
            return False
    except Exception:
        return False
    return shutil.which('git') is not None


def _is_gitignored(repo_root: Path, target: Path) -> bool:
    """Return True if `target` is gitignored relative to repo_root.
    Used by `_tool_read` so the read primitive respects the same
    gitignore boundary that list (via `git ls-files -co
    --exclude-standard`) and grep (ripgrep, which respects .gitignore
    by default in git checkouts) already do.

    Returns False — fail-open — when:
      - repo_root isn't a git checkout, or
      - the git binary is unavailable, or
      - `git check-ignore` itself errors (rare; transient git issues).
    The geofence (`_safe_resolve`) is the authoritative path-traversal
    boundary; this is an additional discipline layer to keep generated/
    runtime artifacts out of read output."""
    if not _is_git_checkout(repo_root):
        return False
    try:
        proc = subprocess.run(
            ['git', 'check-ignore', '--quiet', '--', str(target)],
            cwd=str(repo_root.resolve()),
            capture_output=True, timeout=5.0, check=False,
        )
    except Exception as e:
        logger.warning(f"code_subagent: git check-ignore failed: {e}")
        return False
    # Exit 0 = ignored. Exit 1 = not ignored. Exit 128 = error / not in
    # repo. Treat anything other than 0 as not-ignored (fail-open).
    return proc.returncode == 0


# ---------------------------------------------------------------------------
# Tool: list
# ---------------------------------------------------------------------------

def _list_via_git(repo_root: Path, target: Path) -> Optional[List[Tuple[str, bool]]]:
    """List entries directly under `target` using git ls-files. Returns a
    list of (name, is_dir) sorted (dirs first, then files, both alphabetic),
    or None if the git invocation failed.

    Strategy: `git ls-files -co --exclude-standard` lists tracked +
    cached + untracked-not-ignored files relative to repo_root. We filter
    to entries whose first path segment under `target` is the entry, and
    derive directories from prefixes."""
    rel_target = _rel_to_root(repo_root, target)
    prefix = '' if rel_target in ('.', '') else rel_target.rstrip('/') + '/'
    try:
        proc = subprocess.run(
            ['git', 'ls-files', '-co', '--exclude-standard', '--', '.'],
            cwd=str(repo_root.resolve()),
            capture_output=True, text=True, timeout=10.0, check=False,
        )
    except Exception as e:
        logger.warning(f"code_subagent: git ls-files failed: {e}")
        return None
    if proc.returncode != 0:
        return None
    files: set = set()
    dirs: set = set()
    for raw in (proc.stdout or '').splitlines():
        path = raw.strip()
        if not path:
            continue
        if prefix and not path.startswith(prefix):
            continue
        rest = path[len(prefix):]
        if not rest:
            continue
        head, sep, _tail = rest.partition('/')
        if sep:
            dirs.add(head)
        else:
            files.add(head)
    rows: List[Tuple[str, bool]] = []
    for d in sorted(dirs, key=str.lower):
        rows.append((d, True))
    for f in sorted(files, key=str.lower):
        rows.append((f, False))
    return rows


def _tool_list(repo_root: Path, path: Optional[str],
               excludes: Optional[List[str]] = None) -> str:
    target = _safe_resolve(repo_root, path or '', must_be_dir=True)
    if target is None:
        return f"ERROR: list invalid or out-of-scope path: {path!r}"
    rel = _rel_to_root(repo_root, target) or '.'
    prefix = '' if rel in ('.', '') else rel.rstrip('/') + '/'

    def _mark(name: str) -> str:
        return "\t(excluded: documentation, not evidence)" if _excluded(prefix + name, excludes) else ""

    rows: List[str] = []
    if _is_git_checkout(repo_root):
        git_rows = _list_via_git(repo_root, target)
        if git_rows is not None:
            for name, is_dir in git_rows:
                if is_dir:
                    rows.append(f"{name}/\tDIR{_mark(name)}")
                else:
                    full = target / name
                    try:
                        size = full.stat().st_size
                    except Exception:
                        size = 0
                    rows.append(f"{name}\t{size} bytes{_mark(name)}")
                if len(rows) >= _MAX_LIST_ENTRIES:
                    rows.append(f"(list capped at {_MAX_LIST_ENTRIES} entries)")
                    break
            if not rows:
                return f"OK: {rel}/\n(empty)"
            return f"OK: {rel}/\n" + "\n".join(rows)
        # Fall through to filesystem on git failure.

    # Filesystem fallback (non-git or git invocation failed).
    try:
        entries = sorted(target.iterdir(),
                         key=lambda p: (not p.is_dir(), p.name.lower()))
    except Exception as e:
        return f"ERROR: list failed: {e}"
    for p in entries:
        if _is_hidden_or_denied(p):
            continue
        if p.is_dir():
            rows.append(f"{p.name}/\tDIR{_mark(p.name)}")
        else:
            try:
                size = p.stat().st_size
            except Exception:
                size = 0
            rows.append(f"{p.name}\t{size} bytes{_mark(p.name)}")
        if len(rows) >= _MAX_LIST_ENTRIES:
            rows.append(f"(list capped at {_MAX_LIST_ENTRIES} entries)")
            break
    if not rows:
        return f"OK: {rel}/\n(empty after filtering)"
    return f"OK: {rel}/\n" + "\n".join(rows)


# ---------------------------------------------------------------------------
# Tool: read
# ---------------------------------------------------------------------------

def _structure_only(path: Path, name: str) -> str:
    """What `read` returns for an excluded document: that it exists, how
    long it is, and its headings. Enough to settle a claim ABOUT the
    document ("the options are documented in docs/CONFIG.md"), which the
    first fixture run showed came back unsettled when the read was refused
    outright; not enough to quote the body as evidence for a claim about
    the software, which is what the exclusion is for."""
    try:
        lines = path.read_text(encoding='utf-8', errors='replace').splitlines()
    except Exception as e:
        return f"ERROR: read failed: {e}"
    heads = [f"{i}|{ln}" for i, ln in enumerate(lines, 1) if ln.lstrip().startswith('#')][:40]
    return (f"OK: {name} is documentation, excluded from evidence for this review: "
            f"its body is not shown and cannot be cited for a claim about the "
            f"software. It exists and has {len(lines)} lines"
            + (". Its headings:\n" + "\n".join(heads) if heads else ".")
            + "\nFor what the software does, read the code, configuration and build files.")

def _names_git(name: str) -> bool:
    """True when the path as asked for has a `.git` component. The resolved
    check lives in `_safe_resolve`; this is only so read and cite can say
    why, instead of the generic out-of-scope message, which reads as "not
    found" and sends the model to try other paths."""
    try:
        return '.git' in Path(str(name)).parts
    except Exception:
        return False


def _tool_read(repo_root: Path, name: str,
               start_line: Optional[int], end_line: Optional[int],
               excludes: Optional[List[str]] = None) -> str:
    if not name:
        return "ERROR: read requires a `file` argument"
    if _names_git(name):
        return (f"ERROR: read refused: {name} is repository metadata, not "
                f"materials; nothing under .git can be read or cited.")
    path = _safe_resolve(repo_root, name, must_be_file=True)
    if path is None:
        return f"ERROR: read invalid or out-of-scope file: {name!r}"
    if _excluded(_rel_to_root(repo_root, path), excludes):
        return _structure_only(path, name)
    if _is_gitignored(repo_root, path):
        return (f"ERROR: read refused: {name} is gitignored "
                f"(generated or runtime artifact, not source). list and "
                f"grep already hide such files; pick a tracked file.")
    try:
        with open(path, 'r', encoding='utf-8', errors='replace') as f:
            lines = f.readlines()
    except Exception as e:
        return f"ERROR: read failed: {e}"
    n = len(lines)
    if n == 0:
        return f"EMPTY: {name} is empty"
    s = max(1, int(start_line)) if start_line else 1
    e = min(n, int(end_line)) if end_line else n
    if s > n:
        return f"EMPTY: read start_line {s} > file length {n}"
    selected = lines[s - 1:e]
    out = ''.join(f"{s + i}|{ln}" for i, ln in enumerate(selected))
    if len(out) > _MAX_READ_CHARS:
        return ('OK: ' + out[:_MAX_READ_CHARS]
                + f"\n…(truncated; {len(out)} chars total, capped at "
                f"{_MAX_READ_CHARS}; narrow the line range)")
    if not out.strip():
        return f"EMPTY: read range {s}..{e} of {name} contains only blank lines"
    return 'OK: ' + out


# ---------------------------------------------------------------------------
# Tool: grep (ripgrep — already respects .gitignore inside git checkouts
# and skips binaries by default)
# ---------------------------------------------------------------------------

def _tool_grep(repo_root: Path, pattern: str,
               path: Optional[str], excludes: Optional[List[str]] = None) -> str:
    if not pattern:
        return "ERROR: grep requires a `pattern` argument"
    if shutil.which('rg') is None:
        return ("ERROR: ripgrep (`rg`) is not on PATH — install with "
                "`apt install ripgrep`")
    target = _safe_resolve(repo_root, path or '')
    if target is None:
        return f"ERROR: grep invalid or out-of-scope path: {path!r}"
    # Flags shared by the listing call and the count-mode call a capped
    # result makes below: same scope, same excludes, same ignore rules.
    base = [
        'rg',
        '--color=never',
        '--max-filesize=2M',
        '--glob=!__pycache__',
        '--glob=!*.pyc',
        '--glob=!*.bak',
        '--glob=!*.faiss',
        '--glob=!*.meta',
    ]
    # THE SAME BOUNDARY AS list AND read. Those two apply git's ignore
    # rules only when repo_root is itself a checkout; ripgrep applies the
    # rules of any checkout ABOVE the root, so a root that is an ignored
    # subdirectory of one — an engagement's merged/ and runs/ under this
    # repo — grepped as empty while list showed the files and read opened
    # them (continuation, 2026-09-03: "Redis" found nowhere in a record with
    # 45 occurrences). Outside a checkout root, search everything.
    if not _is_git_checkout(repo_root):
        base.append('--no-ignore')
    for e in excludes or []:
        e = str(e).strip().lstrip("./").rstrip("/")
        if e:
            base += [f'--glob=!{e}', f'--glob=!{e}/**']
    # RIPGREP ANCHORS A --glob WITH A SLASH AT ITS WORKING DIRECTORY, not at
    # the path it searches. Run from wherever the agent was started, an
    # exclude of `workflowsv2/claims_audit/engagements` matched every file of
    # a target that sits under that path in this repo: 131 of 131
    # directory-wide greps came back EMPTY across nine audits (cw-site,
    # 2026-09-19), while a grep of one file worked. Both passes run from the
    # root, as the git calls above do. Agreed with Jill 2026-09-19.
    rg_cwd = str(repo_root.resolve())
    # COVERAGE MUST BE KNOWABLE, AND THE BUDGET IS SHARED BY DISTRIBUTION.
    # Two ripgrep passes. The count pass reads no content and returns every
    # matching file with its hit count, so the number of files, the total
    # hits and the distribution are known before a line is shown. The
    # per-file limit L is then the largest number such that showing up to L
    # lines from every matching file fits the _MAX_GREP_HITS line budget:
    # one file with 189 hits gets 50 lines; sixteen files sharing 189 get
    # about three each; more files than the budget get one line each for
    # the densest _MAX_GREP_HITS files and the rest are listed by count.
    # The listing pass runs with that limit. Output is grouped by file,
    # files ordered by hit count descending then path (the same order in
    # the trailer), so the reader sees the density gradient rather than
    # ripgrep's walk order, and a tie at the cutoff is deterministic.
    #
    # THE CONTRACT, three states each marked only when true: a file whose
    # lines carry no annotation is complete; a file ending "(+N more in
    # this file)" was cut short by N; a file in the trailer got no line and
    # its count is there. The header line gives the totals first. Agreed
    # with Jill 2026-09-12 after the fixed five-per-file limit of 2026-09-11
    # doubled the reviewer's time on single large files (a re-review of the
    # 09-07 audit: 44 min against 22, same verdicts) — a fixed limit cannot
    # know the distribution, so it starves concentrated results and drops
    # files from spread ones. Before either, the first 50 lines in walk
    # order were kept and the tail discarded with no record of which files
    # it held: 46 capped greps in the ChatterMate audit of 2026-09-06, 12
    # files visible on average, once a single file.
    #
    # Lines are capped at 300 characters by --max-columns, so the budget is
    # at most ~15k characters, the exposure the primitive has always had.
    # Latency is linear in the bytes of matching files, scanned twice.
    count_cmd = base + ['--count', '--with-filename', '--', pattern, str(target)]
    try:
        cproc = subprocess.run(count_cmd, capture_output=True, text=True,
                               timeout=20.0, check=False, cwd=rg_cwd)
    except subprocess.TimeoutExpired:
        return "ERROR: grep timed out (>20s) — narrow the pattern or scope"
    except Exception as e:
        return f"ERROR: grep failed to launch: {e}"
    if cproc.returncode == 1:
        return f"EMPTY: no matches for pattern {pattern!r} in {path or '.'}"
    if cproc.returncode != 0:
        msg = (cproc.stderr or '').strip().splitlines()[:3]
        return f"ERROR: grep returned {cproc.returncode}: " + ' | '.join(msg)
    root_str = str(repo_root.resolve())

    def _rel(p: str) -> str:
        if p.startswith(root_str + '/'):
            return p[len(root_str) + 1:]
        if p.startswith(root_str):
            return p[len(root_str):]
        return p

    counts: List[Tuple[str, int]] = []
    for raw_line in (cproc.stdout or '').splitlines():
        p, sep, n = raw_line.rpartition(':')
        if sep and n.isdigit() and int(n) > 0:
            counts.append((_rel(p), int(n)))
    if not counts:
        return f"EMPTY: no matches for pattern {pattern!r} in {path or '.'}"
    counts.sort(key=lambda pn: (-pn[1], pn[0]))
    hits_total = sum(n for _, n in counts)
    limit = 0
    for cand in range(max(n for _, n in counts), 0, -1):
        if sum(min(n, cand) for _, n in counts) <= _MAX_GREP_HITS:
            limit = cand
            break
    if limit == 0:
        # More matching files than budget lines: one line each for the
        # densest _MAX_GREP_HITS files, the rest in the trailer.
        limit = 1
        shown = counts[:_MAX_GREP_HITS]
    else:
        shown = counts
    unshown = counts[len(shown):]

    cmd = base + [
        '--line-number',
        '--with-filename',
        '--no-heading',
        f'--max-count={limit}',
        '--max-columns=300',
        '--', pattern, str(target),
    ]
    try:
        proc = subprocess.run(cmd, capture_output=True, text=True,
                              timeout=20.0, check=False, cwd=rg_cwd)
    except subprocess.TimeoutExpired:
        return "ERROR: grep timed out (>20s) — narrow the pattern or scope"
    except Exception as e:
        return f"ERROR: grep failed to launch: {e}"
    if proc.returncode not in (0, 1):
        msg = (proc.stderr or '').strip().splitlines()[:3]
        return f"ERROR: grep returned {proc.returncode}: " + ' | '.join(msg)
    by_file: Dict[str, List[str]] = {}
    for raw_line in (proc.stdout or '').splitlines():
        if not raw_line:
            continue
        line = _rel(raw_line)
        file_part = line.split(':', 1)[0]
        by_file.setdefault(file_part, []).append(line)

    out_lines: List[str] = [f"{hits_total} hits across {len(counts)} file(s)"]
    for p, n in shown:
        lines = by_file.get(p, [])
        out_lines.extend(lines)
        if n > len(lines):
            out_lines.append(f"(+{n - len(lines)} more in this file)")
    if unshown:
        out_lines.append(
            f"({len(unshown)} matching file(s) not shown above, with hits:)")
        for p, n in unshown[:_MAX_GREP_FILES_LISTED]:
            out_lines.append(f"{p}  {n}")
        if len(unshown) > _MAX_GREP_FILES_LISTED:
            out_lines.append(
                f"(pattern matches over {_MAX_GREP_FILES_LISTED} files; too "
                f"broad to enumerate, narrow the scope)")
    return 'OK: ' + "\n".join(out_lines)


# ---------------------------------------------------------------------------
# Loop core
# ---------------------------------------------------------------------------

class CodeSubagent(Subagent):
    """Read-only navigation of a source tree under a fixed root.

    `inspect` and `inspect_external` are the SAME class with different
    configuration, not two subclasses: identical primitives, identical
    budgets, differing only in geofence root, prompt framing, and label.
    A subclass pair here would have carried one string each.

    Primitives are git-aware (`git ls-files`, `git check-ignore`,
    ripgrep). That is correct for a checkout and wrong for the recall
    subagent's gitignored world directory, which is why the two do not
    share primitive implementations.
    """

    max_iters = _MAX_ITERS

    def __init__(self, repo_root: Path, llm_backend, trace_dir: Path, *,
                 mode: str = 'self',
                 reasoning_effort: Optional[str] = None,
                 excludes: Optional[List[str]] = None,
                 map_cache_dir: Optional[Path] = None,
                 map_enabled: bool = True):
        super().__init__(llm_backend, trace_dir,
                         reasoning_effort=reasoning_effort)
        self.repo_root = Path(repo_root)
        self.mode = mode
        self.excludes = list(excludes or [])
        # Where `map` keeps its cache: beside the traces, in the world
        # directory, never inside the repo being read (utils.repo_map).
        self.map_cache_dir = (Path(map_cache_dir) if map_cache_dir
                              else Path(trace_dir).parent / 'repo_maps')
        self.map_enabled = bool(map_enabled)
        # A capped request can be resumed once (Subagent.run); the log is
        # kept beside the traces, never inside the repo being read.
        self.continuable = True
        self.state_dir = Path(trace_dir).parent / 'subagent_continuations'
        self.last_word = True
        self.label = 'inspect_external' if mode == 'external' else 'inspect'
        # Spans `cite` carried this run: (file, start, end, numbered text).
        self._cited: List[Tuple[str, int, int, str]] = []

    def precheck(self, query: str) -> Optional[str]:
        if not query or not query.strip():
            return f"({self.label}: empty query)"
        if not self.repo_root.is_dir():
            return (f"({self.label}: repo_root does not exist: "
                    f"{self.repo_root})")
        return None

    def system_prompt(self) -> str:
        text = _build_system_prompt(self.repo_root, self.mode,
                                    map_enabled=self.map_enabled)
        if self.excludes:
            text += ("\n\n## Excluded from evidence\n\nThese paths are documentation "
                     "for this review: " + ", ".join(self.excludes) + ". They "
                     "restate the claims and are not evidence for them. `read` on one "
                     "returns only that it exists, its length and its headings; `cite` "
                     "refuses it; `grep` skips it; `list` shows it marked. That is enough "
                     "for a claim about the document itself. For what the software does, "
                     "answer from the code, configuration and build files.")
        return text

    def primitives(self):
        prims = {'map': self._tool_map} if self.map_enabled else {}
        prims.update({
            'list': lambda a: _tool_list(self.repo_root, a.get('path'), self.excludes),
            'read': lambda a: _tool_read(self.repo_root, a.get('file', ''),
                                         a.get('start_line'),
                                         a.get('end_line'), self.excludes),
            'grep': lambda a: _tool_grep(self.repo_root,
                                         a.get('pattern', ''), a.get('path'),
                                         self.excludes),
            'cite': self._tool_cite,
        })
        return prims

    def _tool_map(self, a: Dict[str, Any]) -> str:
        """The repository map, or one subtree of it. Cached per tree state
        by utils.repo_map, so only the first call after the tree changes
        pays for generation."""
        rel = str(a.get('path') or '').strip()
        if rel:
            path = _safe_resolve(self.repo_root, rel, must_be_dir=True)
            if path is None:
                return f"ERROR: map: {rel!r} is not a directory under the root"
            rel = _rel_to_root(self.repo_root, path)
            if rel == '.':
                rel = ''
        try:
            m = get_map(self.repo_root, self.map_cache_dir, self.llm_backend)
        except Exception as e:                                   # noqa: BLE001
            logger.warning(f"{self.label}: map failed: {e}")
            return f"ERROR: map failed: {e}"
        text = render_map(m, rel or None)
        if text.startswith('ERROR:'):
            return text
        return 'OK: ' + text

    def _tool_cite(self, a: Dict[str, Any]) -> str:
        """Copy a span of a file into the answer, verbatim.

        WHY (2026-09-04). Eight of the ten citation problems on the chhoto
        engagement were spans this subagent had read and then retyped in
        its answer a line or two off; the ninth was a paraphrase of a line
        it had read. The auditor quotes from the answer, so the answer has
        to carry the bytes. A top-level extract tool fixed that and cost the
        exploration that finds what nobody asked for; this keeps the loop
        and moves only the copying to the tool.
        """
        spans = a.get('spans')
        if spans is None:
            spans = [a]
        if not isinstance(spans, list) or not spans:
            return "ERROR: cite needs `spans`: a list of {file, start_line, end_line}"
        if len(spans) > _MAX_CITE_SPANS:
            return (f"ERROR: cite carries at most {_MAX_CITE_SPANS} spans per call; "
                    f"{len(spans)} given")
        results: List[str] = []
        for span in spans:
            results.append(self._cite_one(span if isinstance(span, dict) else {}))
        if len(spans) == 1:
            return results[0]
        ok = sum(1 for r in results if r.startswith('OK: '))
        head = (f"OK: cited {ok} of {len(spans)} span(s); carried verbatim into "
                f"your answer under CITED, in this order — refer to them, do not "
                f"retype them.")
        return head + "\n" + "\n".join(
            r[4:] if r.startswith('OK: ') else r for r in results)

    def _cite_one(self, a: Dict[str, Any]) -> str:
        name = str(a.get('file') or '').strip()
        try:
            s, e = int(a.get('start_line')), int(a.get('end_line'))
        except (TypeError, ValueError):
            return "ERROR: cite needs `file`, `start_line` and `end_line` (integers)"
        if not name:
            return "ERROR: cite needs a `file`"
        if s < 1 or e < s:
            return f"ERROR: cite lines {s}-{e} is not a range"
        if e - s + 1 > _MAX_CITE_LINES:
            return (f"ERROR: cite span of {e - s + 1} lines exceeds the cap of "
                    f"{_MAX_CITE_LINES}; cite the lines the caller will quote")
        if _names_git(name):
            return (f"ERROR: cite refused: {name} is repository metadata, not "
                    f"materials; nothing under .git can be read or cited.")
        path = _safe_resolve(self.repo_root, name, must_be_file=True)
        if path is not None and _excluded(_rel_to_root(self.repo_root, path), self.excludes):
            return (f"ERROR: cite refused: {name} is documentation, excluded from "
                    f"evidence for this review; its text cannot be carried as a quote.")
        out = _tool_read(self.repo_root, name, s, e, self.excludes)
        if not out.startswith('OK: '):
            return out
        text = out[4:].rstrip('\n')
        key = (name, s, e)
        if key not in {(f, a_, b_) for f, a_, b_, _ in self._cited}:
            self._cited.append((name, s, e, text))
        n = text.count('\n') + 1
        return (f"OK: cited {name}:{s}-{e} ({n} line(s)); carried verbatim into "
                f"your answer under CITED — refer to it, do not retype it.\n{text}")

    # -- continuation hooks (Subagent) ---------------------------------

    def continuation_preamble(self) -> str:
        return (f"This is a continuation of a request you did not finish. "
                f"Your prior working log follows the query. You have "
                f"{self.max_iters} further steps. Spans already cited are "
                f"shown in the log and are carried into your answer; do not "
                f"cite them again. Continue from where the log stopped and "
                f"do not repeat work the log already shows.")

    def continuation_state(self) -> Dict[str, Any]:
        return {'cited': [list(c) for c in self._cited]}

    def restore_continuation_state(self, state: Dict[str, Any]) -> None:
        self._cited = [tuple(c) for c in (state.get('cited') or [])
                       if isinstance(c, list) and len(c) == 4]

    def answer_suffix(self) -> str:
        if not self._cited:
            return ''
        parts = ['', '', 'CITED (verbatim, copied by the tool):']
        for name, s, e, text in self._cited:
            parts += [f'{name}:{s}-{e}', text, '']
        return '\n'.join(parts).rstrip('\n')


def _run_or_resume(sa: 'CodeSubagent', query: str,
                   continue_id: Optional[str]) -> str:
    """Run a fresh request, or resume the one `continue_id` names for
    another round of steps. The stored query is used for a resumed run so
    the record stays filed where the first call filed it."""
    if not continue_id:
        return sa.run(query)
    state = CodeSubagent.load_continuation(sa.state_dir, str(continue_id))
    if not state:
        return (f"ERROR: no continuation {continue_id!r} to resume — it was "
                f"already resumed, has expired, or never existed; ask afresh.")
    stored = str(state.get('query') or query)
    return sa.run(f"{stored} (continuation of {continue_id})", resume=state)


def inspect(query: str, repo_root: Path, llm_backend,
            trace_dir: Path, reasoning_effort: Optional[str] = None,
            map_enabled: bool = True, continue_id: Optional[str] = None) -> str:
    """Self-introspection: navigate the agent's own codebase under
    `repo_root` (typically the repo root) and answer the query.

    Args:
        query: natural-language question about the codebase.
        repo_root: directory the subagent is geofenced to. All file
            primitives reject paths outside this root.
        llm_backend: a _ChatBackend instance used to generate actions.
            By convention this is the main character backend; the
            per-scenario llm_config decides the model.
        trace_dir: where to write the per-call subagent trace.
        reasoning_effort: forwarded to the backend per call; None means
            the field is never sent (launcher --reasoning sets it).
    """
    sa = CodeSubagent(repo_root, llm_backend, trace_dir, mode='self',
                      reasoning_effort=reasoning_effort, map_enabled=map_enabled)
    return _run_or_resume(sa, query, continue_id)


def inspect_external(query: str, repo_root: Path, llm_backend,
                     trace_dir: Path,
                     reasoning_effort: Optional[str] = None,
                     excludes: Optional[List[str]] = None,
                     map_enabled: bool = True,
                     continue_id: Optional[str] = None) -> str:
    """External-codebase inspection: navigate a project repo bound for
    this session (sticky binding via `/set-external-repo` or the YAML
    `external_repo` field). Same primitives as `inspect`, neutral prompt
    framing — this is reading documentation, not introspection.

    Args:
        query: natural-language question about the external repo.
        repo_root: bound external repo root.
        llm_backend: same conventions as `inspect`.
        trace_dir: where to write the per-call subagent trace (same
            directory as `inspect`; filename prefix differentiates).
        reasoning_effort: same conventions as `inspect`.
        excludes: paths under the root that are documentation, not evidence
            (see the module docstring); None or empty excludes nothing.
    """
    sa = CodeSubagent(repo_root, llm_backend, trace_dir, mode='external',
                      reasoning_effort=reasoning_effort,
                      excludes=excludes, map_enabled=map_enabled)
    return _run_or_resume(sa, query, continue_id)
