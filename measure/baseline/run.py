#!/usr/bin/env python3
"""Does the METHOD-and-runner audit beat a plain prompt on the same claims?

    python3 measure/baseline/run.py --arm a     # whole repository in context
    python3 measure/baseline/run.py --arm b     # embedding-retrieved passages

    python3 measure/known_answers.py --answers measure/known_answers/chhoto.yaml \
        --engagement cmp-chhoto-glm-med-c --merged measure/baseline/results/<arm>

WHAT IT MEASURES. The audit verdicts a short plain prompt gets on the frozen,
tested claims of a reference run, scored by the unchanged known-answers scorer.
The reference run is cmp-chhoto-glm-med-c (2026-10-24): its tested claims (the
findings in its merged.json) are re-adjudicated here with the same model
config, so the claim list, the ids and the scorer are held fixed and only the
way the verdict is reached changes. No METHOD.md, no ReAct legs, no review,
no materiality.

THE TWO ARMS. Both make one schema-constrained call (workflowsv2/emit.py,
claims_audit.schemas.audit_schema) per batch of up to 10 claims of one claim
source, with the same system prompt.
  a  every material file of the target (claims_audit.schemas.corpus_view: the
     tracked text files), line-numbered, ahead of the claims. The prefix is the
     same in every call.
  b  for each claim, the top-k 40-line chunks of the materials by embedding
     similarity to the claim's statement and quote (the duplicates pass's
     embedder); the batch gets the union, merged per file, line-numbered.

WHAT IT DOES NOT MEASURE. Enumeration, tiers, review and materiality: the
claims come frozen from the reference run. chhoto's materials (358k chars) fit
in one context, which favours arm a; a target that does not fit would need arm
b or an agent.

OUTPUT. results/<arm>/merged.json (the scorer's input shape: one finding per
claim, no review), results/<arm>/calls.json (each call's parse, finish, tokens
and time), results/<arm>/citations.json (each citation checked against the
materials with the audit's own quote check).
"""
from __future__ import annotations

import argparse
import json
import logging
import re
import sys
import time
from pathlib import Path
from typing import Any, Dict, List

HERE = Path(__file__).resolve().parent
REPO = HERE.parent.parent
for p in (str(REPO), str(REPO / "src"), str(REPO / "workflowsv2")):
    if p not in sys.path:
        sys.path.insert(0, p)

from workflowsv2.claims_audit import schemas                    # noqa: E402
from workflowsv2.claims_audit.duplicates import embed           # noqa: E402
from workflowsv2.claims_audit.runner import build_config        # noqa: E402
from workflowsv2.emit import emit, run_tasks, set_parallel      # noqa: E402

REFERENCE = REPO / "workflowsv2/claims_audit/engagements/cmp-chhoto-glm-med-c"
MODEL = REPO / "measure/models/fw_glm53flash.yaml"   # the reference run's --model
BATCH = 10
CHUNK, STRIDE, TOP_K = 40, 30, 8

SYSTEM = """You check what a seller says about their software against the software's own files.

Each claim below quotes the seller's document and states what the quote asserts. Decide, from the files you are given and nothing else, whether the software bears the claim out. Use one verdict per claim:

- real: the files show the claim holds as stated.
- real_with_caveat: it holds, but a reader would be misled without a qualification.
- partial: part of what it asserts holds and part does not.
- contradicted: the files show it does not hold.
- unverifiable: the files neither show it holding nor show it failing.

For real_with_caveat, partial and contradicted, write `gap`: one or two sentences naming the caveat, the part that does not hold, or the contradiction. Leave `gap` out for real and unverifiable. For unverifiable, set `unresolved_because` (usually not_in_the_materials).

Support each verdict with evidence of form `citation`: the file's path, the first and last line numbers, the cited lines quoted exactly as they appear (without the line-number prefix), and in `shows` what those lines show about the claim. A verdict other than unverifiable needs at least one citation. Something you looked for and did not find is not a citation.

Some claims are questions a buyer asked, restated as a statement about the software; judge them the same way. Give exactly one finding for every claim id listed, and set `claim_source` to the source named in the request."""


def numbered(lines: List[str], lo: int = 1) -> str:
    return "\n".join(f"{i}| {t}" for i, t in enumerate(lines, lo))


def claims_block(src: str, claims: List[Dict[str, Any]]) -> str:
    out = [f"Claim source: {src}", "", "Claims:"]
    for c in claims:
        out.append(f"- claim_id {c['id']}\n  quote: {json.dumps(c.get('quote') or '')}\n"
                   f"  statement: {c.get('statement') or ''}")
    return "\n".join(out)


def reference_claims() -> Dict[str, List[Dict[str, Any]]]:
    """The reference run's tested claims, from its frozen surfaces, by source."""
    merged = max((REFERENCE / "merged").iterdir()) / "merged.json"
    tested = [(f["claim_source"], f["claim_id"])
              for f in json.loads(merged.read_text(encoding="utf-8"))["findings"]]
    surfaces = {}
    for f in (REFERENCE / "surface").glob("*.surface.json"):
        s = json.loads(f.read_text(encoding="utf-8"))
        surfaces[s["claim_source"]] = {c["id"]: c for c in s["claims"]}
    out: Dict[str, List[Dict[str, Any]]] = {}
    for src, cid in tested:
        out.setdefault(src, []).append(surfaces[src][cid])
    return out


def chunks_of(docs: Dict[str, List[str]]) -> List[Dict[str, Any]]:
    out = []
    for key, lines in docs.items():
        for lo in range(0, max(len(lines), 1), STRIDE):
            hi = min(lo + CHUNK, len(lines))
            if hi > lo:
                out.append({"doc": key, "lo": lo + 1, "hi": hi,
                            "text": f"{key}\n" + "\n".join(lines[lo:hi])})
            if hi >= len(lines):
                break
    return out


def retrieved_block(docs, chunks, vecs, claims) -> (str, Dict[str, Any]):
    """The union of each claim's top-k chunks, merged per file into ranges."""
    q = embed([f"{c.get('statement') or ''}\n{c.get('quote') or ''}" for c in claims])
    spans: Dict[str, List[List[int]]] = {}
    for row in q:
        sims = vecs @ row
        for i in sims.argsort()[::-1][:TOP_K]:
            ch = chunks[int(i)]
            spans.setdefault(ch["doc"], []).append([ch["lo"], ch["hi"]])
    parts, picked = [], {}
    for doc in sorted(spans):
        merged: List[List[int]] = []
        for lo, hi in sorted(spans[doc]):
            if merged and lo <= merged[-1][1] + 1:
                merged[-1][1] = max(merged[-1][1], hi)
            else:
                merged.append([lo, hi])
        picked[doc] = merged
        for lo, hi in merged:
            parts.append(f"=== {doc} (lines {lo}-{hi}) ===\n"
                         + numbered(docs[doc][lo - 1:hi], lo))
    return "\n\n".join(parts), picked


def check_citations(findings: List[Dict[str, Any]], docs) -> List[Dict[str, Any]]:
    """Each citation through the audit's own document and quote checks."""
    rows = []
    for f in findings:
        for e in f.get("evidence") or []:
            if e.get("form") != "citation":
                continue
            key, why = schemas.resolve_document(docs, e.get("document"))
            row = {"claim_id": f.get("claim_id"), "document": e.get("document"),
                   "lines": e.get("lines")}
            lines = e.get("lines")
            if key is None:
                row["status"] = f"no such document ({why})"
            elif not (isinstance(lines, list) and len(lines) == 2
                      and all(isinstance(n, int) for n in lines)
                      and 1 <= lines[0] <= lines[1] <= len(docs[key])):
                row["status"] = "lines out of range"
            else:
                row["status"] = schemas.quote_at(docs[key], lines[0], lines[1],
                                                 e.get("quote") or "")[0]
            rows.append(row)
    return rows


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--arm", choices=("a", "b"), required=True)
    ap.add_argument("--parallel", type=int, default=4)
    args = ap.parse_args()
    out = HERE / "results" / args.arm
    out.mkdir(parents=True, exist_ok=True)

    usage: List[str] = []

    class _Grab(logging.Handler):
        def emit(self, record):
            usage.append(record.getMessage())
    ul = logging.getLogger("chat.backend.usage")
    ul.setLevel(logging.INFO)
    ul.addHandler(_Grab())

    target = REFERENCE / "target"
    docs = schemas.corpus_index(target)
    by_src = reference_claims()
    batches = [(src, cl[i:i + BATCH]) for src, cl in sorted(by_src.items())
               for i in range(0, len(cl), BATCH)]

    if args.arm == "a":
        repo_text = "\n\n".join(f"=== {k} ===\n{numbered(v)}" for k, v in sorted(docs.items()))
        included = {"files": sorted(docs), "chars": len(repo_text)}

        def request(s, c):
            return f"Repository files:\n\n{repo_text}\n\n{claims_block(s, c)}", included
    else:
        chunks = chunks_of(docs)
        vecs = embed([c["text"] for c in chunks])

        def request(s, c):
            text, picked = retrieved_block(docs, chunks, vecs, c)
            return (f"Repository passages (selected for these claims):\n\n{text}\n\n"
                    f"{claims_block(s, c)}", {"spans": picked, "chars": len(text)})

    from chat.chat_loop import ChatLoop                         # noqa: E402
    name, cfg = build_config(f"baseline_{args.arm}_{time.strftime('%Y%m%dT%H%M%S')}",
                             MODEL, external_repo=target)
    loop = ChatLoop(character_name=name, character_config=cfg)
    max_tokens = int((cfg.get("chat") or {}).get("react_max_tokens", 32768))
    set_parallel(args.parallel)
    schema = schemas.audit_schema()

    def task(user):
        def run(lp):
            t = time.time()
            r = emit(lp, SYSTEM, user, schema, max_tokens,
                     salvage=schemas.salvage_findings)
            r["seconds"] = round(time.time() - t, 1)
            return r
        return run

    # ONE RE-ASK. A call that answers some of its claims and stops (finish
    # `stop`, so nothing was cut) is asked once more for the rest, with the
    # context rebuilt for those claims; what a plain script would do.
    got: Dict[Any, Dict[str, Any]] = {}
    calls, context, results = [], [], []
    t0 = time.time()
    try:
        todo = batches
        for round_no in (1, 2):
            reqs = [request(s, c) for s, c in todo]
            res = run_tasks(loop, [task(u) for u, _ in reqs])
            again = []
            for (src, claims), (_, ctx), r in zip(todo, reqs, res):
                ids = {c["id"] for c in claims}
                for f in ((r.get("obj") or {}).get("findings") or []):
                    k = (src, f.get("claim_id"))
                    if f.get("claim_id") in ids and k not in got:
                        got[k] = f
                left = [c for c in claims if (src, c["id"]) not in got]
                if left:
                    again.append((src, left))
                calls.append({"round": round_no, "claim_source": src,
                              "claims": sorted(ids), "answered": len(claims) - len(left),
                              "parse": r["parse"], "finish": r["finish"],
                              "seconds": r["seconds"], "attempts": r["attempts"],
                              "context_chars": ctx["chars"],
                              "response_format_dropped": r["response_format_dropped"]})
                context.append(ctx)
                results.append(r)
            todo = again
            if not todo:
                break
    finally:
        try:
            loop._post_turn_executor.shutdown(wait=True)
        except Exception as e:                                 # noqa: BLE001
            logging.warning("executor shutdown failed: %s", e)
    wall = round(time.time() - t0, 1)

    findings, missing = [], []
    for src, claims in batches:
        for c in claims:
            f = got.get((src, c["id"]))
            if f is None:
                missing.append(f"{src}#{c['id']}")
                continue
            findings.append({"claim_source": src, "claim_id": c["id"],
                             "quote": c.get("quote"), "lines": c.get("lines"),
                             "statement": c.get("statement"),
                             "adjudication": f.get("adjudication") or {},
                             "evidence": f.get("evidence") or [], "review": {}})

    tok = {"prompt": 0, "cached": 0, "completion": 0}
    for line in usage:
        for k in tok:
            m = re.search(rf"\b{k}=(\d+)", line)
            if m:
                tok[k] += int(m.group(1))
    cites = check_citations(findings, docs)
    ok = sum(c["status"] in ("exact", "joined", "prefixed") for c in cites)
    summary = {"arm": args.arm, "model": str(MODEL.relative_to(REPO)),
               "resolved_model": loop.backend.resolved_model(),
               "batches": len(batches), "calls": len(calls),
               "findings": len(findings), "missing": missing,
               "wall_s": wall, "tokens": tok, "usage_lines": len(usage),
               "citations": {"total": len(cites), "resolve": ok}}
    if args.arm == "a":
        summary["included"] = {"files": len(included["files"]), "chars": included["chars"]}
    (out / "merged.json").write_text(json.dumps(
        {"engagement": REFERENCE.name, "baseline_arm": args.arm, "findings": findings},
        indent=1, ensure_ascii=False) + "\n", encoding="utf-8")
    (out / "calls.json").write_text(json.dumps({"summary": summary, "calls": calls,
                                                "context": context}, indent=1) + "\n",
                                    encoding="utf-8")
    (out / "citations.json").write_text(json.dumps(cites, indent=1) + "\n", encoding="utf-8")
    (out / "raw.json").write_text(json.dumps([r["raw"] for r in results], indent=1) + "\n",
                                  encoding="utf-8")
    print(json.dumps(summary, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
