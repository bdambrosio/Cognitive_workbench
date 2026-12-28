"""Write TRACE.html: one page with everything a research project was given, did
and produced, for a person to read. Made again after every session.

It is for people only. The sandbox does not show it, or the sessions/ folder
it is made from, to the worker or the reviewer.
"""
import json
import re
from html import escape
from pathlib import Path

METHOD = Path(__file__).resolve().parent / "method"

STYLE = """body{font:16px/1.5 system-ui;max-width:1100px;margin:2rem auto;padding:0 1rem;
color:#222;background:#fff}
pre{white-space:pre-wrap;overflow-wrap:anywhere;background:#f5f5f3;padding:.7rem;
font:13px/1.45 ui-monospace,monospace}
details{border-left:3px solid #bbb;margin:.35rem 0;padding:.1rem .7rem}
details.error{border-color:#c0392b}summary{cursor:pointer}.thought{color:#555}
nav a{margin-right:1rem}"""


def _pre(text: str) -> str:
    return f"<pre>{escape(text)}</pre>"


def _fold(title: str, body: str, kind: str = "") -> str:
    return f'<details class="{kind}"><summary>{title}</summary>{body}</details>'


def _file(title: str, path: Path) -> str:
    return _fold(escape(title), _pre(path.read_text(errors="replace"))) if path.is_file() else ""


def _step(x: dict) -> str:
    a = x["action"]
    about = next((a[k] for k in ("purpose", "query", "url", "title") if a.get(k)), "")
    parts = ([f"<b>private reasoning</b>{_pre(x['reasoning'])}"] if x.get("reasoning") else [])
    parts += [f"<b>{escape(str(k))}</b>" + _pre(v if isinstance(v, str) else
                                                json.dumps(v, indent=1, ensure_ascii=False))
              for k, v in a.items() if k not in ("thought", "tool")]
    parts.append("<b>result</b>" + _pre(x["result"]))
    return _fold(f"<code>{escape(x['at'][11:19])}</code> <b>{escape(str(a.get('tool')))}</b> "
                 f"{escape(str(about)[:150])}<br><span class=thought>"
                 f"{escape(str(a.get('thought') or ''))}</span>", "".join(parts),
                 "error" if x["result"].startswith("ERROR") else "")


def _session(log: Path) -> str:
    steps = [json.loads(ln) for ln in log.read_text().splitlines() if ln.strip()]
    start = log.with_suffix(".json")
    # Projects run before 2026-12-27 have no such file.
    info = json.loads(start.read_text()) if start.is_file() else {}
    body = _fold("Input at the start", _pre(info["briefing"])) if info.get("briefing") else ""
    body += "".join(map(_step, steps))
    if info.get("ending"):
        body += _fold("What it wrote at the end", _pre(info["ending"]))
    who = f", {info['kind']} by {info['model']}" if info else ""
    return (f"<h3>Session {int(log.stem)}{escape(who)}, {len(steps)} steps</h3>" + body)


def write(folder: Path) -> Path:
    reviews = sorted(folder.glob("review-*"))
    page = [
        f"<h1>{escape(folder.name)}: full trace</h1><nav><a href=#given>What it was given</a>"
        "<a href=#steps>Every step</a><a href=#made>Intermediate outputs</a>"
        "<a href=#final>Final report</a></nav>"
        "<p>Click a line to open it. A red edge marks a step that returned an error. Results "
        "are as the model saw them: a long one shows its start and end, and the whole of it is "
        "in the project's runs/ folder.</p>",
        "<h2 id=given>What it was given</h2>",
        _file("PROJECT.md, the assignment", folder / "PROJECT.md"),
        _file("METHOD.md, the worker's instructions (as they are now)", METHOD / "METHOD.md"),
        _file("REVIEW.md, the reviewer's instructions (as they are now)", METHOD / "REVIEW.md"),
        _file("CLOSING.md, the instructions for the last check (as they are now)",
              METHOD / "CLOSING.md"),
        "<h2 id=steps>Every step</h2>",
        *[_session(f) for f in sorted((folder / "sessions").glob("*.jsonl"))
          if re.fullmatch(r"\d+", f.stem)],
        "<h2 id=made>Intermediate outputs</h2>",
        _file("APPROACH.md, the page the person was shown", folder / "APPROACH.md"),
        _file("The local model's doubts about it", folder / "APPROACH_DOUBTS.md"),
        _file("NOTEBOOK.md", folder / "NOTEBOOK.md"), _file("PLAN.md", folder / "PLAN.md"),
        *[_file(f"{d.name}: {name}", d / f) for d in reviews
          for name, f in (("the report handed in", "REPORT.md"), ("the review", "REVIEW.md"),
                          ("the local model's doubts", "DOUBTS.md"))],
        "<h2 id=final>Final report</h2>"]
    final = folder / "REPORT.md"
    page.append(_pre(final.read_text()) if final.is_file() else "<p>None yet.</p>")
    out = folder / "TRACE.html"
    out.write_text(f"<!doctype html><meta charset=utf-8><title>{escape(folder.name)}</title>"
                   f"<style>{STYLE}</style>" + "".join(page))
    return out
