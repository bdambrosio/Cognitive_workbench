#!/usr/bin/env python3
"""Judge for the literal-points trial (docs/proposals/2026-12-04-literal-points.md).

    python3 measure/literal_points/judge.py --label before \\
            --since 2026-11-20T00:00 --until 2026-12-04T18:40
    python3 measure/literal_points/judge.py --label smoke --until 2026-12-04T18:40 --limit 5
    python3 measure/literal_points/judge.py --summarize before after

For each of Jill's turns that ended in a respond action carrying "points", one
LLM call reads the points and the claims that claims.py extracted from the
reply text (claims.jsonl), and returns:

- (a) for each point: is it a literal claim, or a metaphor, analogy or image;
- (b) for each reply claim: does some point state it.

(c), reply length on turns with no tool call, is counted without the judge.

THE INSTRUMENT. The judge is the local model on port 5000, the same model Jill
runs on. That is deliberate: her traces hold Bruce's conversations, and she
declined a hosted backend because prompts would leave the machine. The model
therefore judges its own output. The trial compares the two periods, and both
are judged by the same instrument in the same way, so the bias applies to both.
Run both periods with this script as it stands at the end of the trial; do not
compare a period judged by one version of the prompt with a period judged by
another.

Output goes to measure/literal_points/results/<label>.jsonl (not in git: the
rows quote her replies). Nothing in her memory directory is written.
"""

from __future__ import annotations

import argparse
import json
import re
import sys
from pathlib import Path
from typing import Any, Dict, List, Optional

REPO = Path(__file__).resolve().parent.parent.parent
sys.path.insert(0, str(REPO))
sys.path.insert(0, str(REPO / "src"))

from chat.backend import _ChatBackend                          # noqa: E402
from utils.json_utils import repair_json_string                # noqa: E402
from measure.trace import load_turns, window                   # noqa: E402

WORLD, AGENT = "jill_chat", "Jill"
OUT_DIR = Path(__file__).resolve().parent / "results"
CLAIMS_PATH = REPO / "scenarios" / WORLD / AGENT / "memory" / "claims.jsonl"
_TOKEN_BUDGET = 16000

_ACTION_RE = re.compile(r"^ACTION: (\{.*\})\s*$", re.M)

SYSTEM = """You check one reply written by an assistant against the rules it was given.

Before the reply, the assistant wrote a list of POINTS, each with a source label. Then it wrote the reply text. Separately, every claim in the reply text was extracted into a list of REPLY CLAIMS.

Judge two things.

1. For each point: is it a literal claim, or is it figurative? A point is figurative when a metaphor, analogy or image does the work of stating it: it says that something IS or IS LIKE something it literally is not ("the weights are the shadow of use", "a grammatical parasite with a more convincing host"). A literal claim may be abstract, speculative, wrong, or use an ordinary dead metaphor of the language ("the argument holds", "a branch of the code"); those are still literal. A technical term of a field is literal ("phenomenal transparency", "reification", "a locus"). A point that is ABOUT a metaphor (names it, quotes it, assesses it) is literal. Judge only the form, not whether the claim is true.

2. For each reply claim: does some point state it? Answer yes when a point says the same thing, in any wording, or the claim is a direct restatement of part of one point. Answer no when the claim adds content that no point states: a new fact, a new reason, a named source, a new conclusion. A claim that is merely consistent with the points, or could be inferred from them, but is not stated in any of them, is no.

Reply with one JSON object and nothing else:
{"points": [{"i": <point number>, "figurative": true|false}, ...],
 "claims": [{"i": <claim number>, "in_points": true|false}, ...]}
Include every point and every claim, numbered as given."""


def respond_action(working_log: str) -> Optional[Dict[str, Any]]:
    """The last respond action in a turn's working log, or None."""
    for m in reversed(_ACTION_RE.findall(working_log or "")):
        try:
            act = json.loads(m)
        except json.JSONDecodeError:
            act = repair_json_string(m)
            if act is None:
                print("  unparseable ACTION line skipped", file=sys.stderr)
                continue
        if isinstance(act, dict) and act.get("tool") == "respond":
            return act
    return None


def load_claims() -> Dict[int, List[str]]:
    out: Dict[int, List[str]] = {}
    for line in CLAIMS_PATH.open(errors="replace"):
        try:
            row = json.loads(line)
        except json.JSONDecodeError:
            continue
        seq = row.get("turn_seq")
        if isinstance(seq, int):
            out[seq] = [str(c.get("claim") or "") for c in (row.get("claims") or [])
                        if c.get("claim")]
    return out


def make_judge():
    # Local server, model resolved from what it serves; temperature and
    # top_p resolve in model_params; effort is the model's main level.
    backend = _ChatBackend(server="local", model="",
                           base_url="http://127.0.0.1:5000",
                           reasoning_levels="model")

    def judge(points: List[Dict[str, Any]], claims: List[str]) -> Optional[Dict[str, Any]]:
        pts = "\n".join(f"{i}. [{p.get('source')}] {p.get('point')}"
                        for i, p in enumerate(points, 1))
        cls = "\n".join(f"{i}. {c}" for i, c in enumerate(claims, 1)) or "(none)"
        raw = backend.chat(
            [{"role": "system", "content": SYSTEM},
             {"role": "user", "content": f"POINTS\n{pts}\n\nREPLY CLAIMS\n{cls}"}],
            max_tokens=_TOKEN_BUDGET)
        out = repair_json_string(raw or "")
        if not isinstance(out, dict):
            print(f"  judge output unparseable: {str(raw)[:200]!r}", file=sys.stderr)
            return None
        return out

    return backend, judge


def count(rows: List[Dict[str, Any]]) -> Dict[str, Any]:
    pts = fig = cls = unsup = 0
    lens: List[int] = []
    for r in rows:
        if r.get("toolless"):
            lens.append(r["text_chars"])
        v = r.get("verdict")
        if not v:
            continue
        for p in v.get("points") or []:
            pts += 1
            fig += bool(p.get("figurative"))
        for c in v.get("claims") or []:
            cls += 1
            unsup += not c.get("in_points", True)
    lens.sort()
    return {
        "turns": len(rows),
        "judged": sum(1 for r in rows if r.get("verdict")),
        "a_figurative_points": f"{fig}/{pts}" + (f" = {fig / pts:.1%}" if pts else ""),
        "b_claims_in_no_point": f"{unsup}/{cls}" + (f" = {unsup / cls:.1%}" if cls else ""),
        "c_toolless_median_chars": lens[len(lens) // 2] if lens else None,
        "c_toolless_turns": len(lens),
    }


def summarize(labels: List[str]) -> int:
    for label in labels:
        p = OUT_DIR / f"{label}.jsonl"
        rows = [json.loads(l) for l in p.open() if l.strip()]
        print(label, json.dumps(count(rows), indent=1))
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--label", help="output name, e.g. before or after")
    ap.add_argument("--since")
    ap.add_argument("--until")
    ap.add_argument("--limit", type=int, help="judge at most the last N turns")
    ap.add_argument("--summarize", nargs="+", metavar="LABEL")
    args = ap.parse_args()
    if args.summarize:
        return summarize(args.summarize)
    if not args.label:
        ap.error("--label is required unless --summarize")

    claims_by_seq = load_claims()
    todo = []
    for t in window(load_turns(WORLD, AGENT), args.since, args.until):
        act = respond_action(t.working_log)
        points = (act or {}).get("points")
        text = str((act or {}).get("text") or "").strip()
        if not isinstance(points, list) or not points or not text:
            continue
        todo.append((t, points, text))
    if args.limit:
        todo = todo[-args.limit:]
    print(f"{len(todo)} turns with points to judge")

    backend, judge = make_judge()
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    out_path = OUT_DIR / f"{args.label}.jsonl"
    rows = []
    with out_path.open("w", encoding="utf-8") as fh:
        for i, (t, points, text) in enumerate(todo, 1):
            claims = claims_by_seq.get(t.seq)
            verdict = None
            if claims is None:
                print(f"  [{i}/{len(todo)}] turn {t.seq}: no claims.jsonl row, (b) not judged")
            try:
                verdict = judge(points, claims or [])
            except Exception as e:                         # noqa: BLE001
                print(f"  [{i}/{len(todo)}] turn {t.seq}: judge FAILED {type(e).__name__}: {e}")
            if verdict is not None and claims is None:
                verdict["claims"] = []
            row = {"turn_seq": t.seq, "ts": t.ts.isoformat() if t.ts else None,
                   "toolless": t.is_toolless_reply, "text_chars": len(text),
                   "points": points, "claims": claims, "verdict": verdict}
            fh.write(json.dumps(row, default=str) + "\n")
            rows.append(row)
            print(f"  [{i}/{len(todo)}] turn {t.seq}: "
                  f"{'judged' if verdict else 'NO VERDICT'}")
    print(f"wrote {out_path}")
    print(json.dumps(count(rows), indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
