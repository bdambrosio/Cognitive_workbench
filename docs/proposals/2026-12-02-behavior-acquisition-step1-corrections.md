# Step 1: uncaught corrections in Jill's memories (2026-12-02)

Offline, on a copy of her store. 120 active memories sampled (seed 20261202; 80 fact, 24 preference, 16 commitment) of 1,344 active, 65 superseded. Top 5 same-entity neighbours at score >= 0.55 (577 pairs) plus up to 5 cross-entity (98 pairs). All 675 pairs judged by one reader (a Claude subagent); no LLM call, no keyword matching. The judged pairs (pairs.jsonl) were kept in the session scratchpad only.

## Numbers (checked)
Contradiction or revision pairs: >=0.80: 1 same-entity, 1 cross-entity; 0.70-0.80: 3; 0.60-0.70: 1; 0.55-0.60: 0. Plus 3 unclear (0.70-0.80).

The existing gate caught 0 of the 6. Reasons:
- below 0.80 only (the older note was top-1): 3 (0.742, 0.756, 0.757)
- below 0.80 and not top-1: 1 (0.640)
- different entity: 1 (0.803)
- passed the gate, both kept, because the question is "same fact, changed value" and the newer note withdraws a proposal: 1 (15919 -> 15925, 0.857)

## The scratch pair (checked by Claude too)
Note_21721 (entity User) and Note_21735 (entity Claude), score 0.826, each the other's top-1. It passed the score and top-1 tests and was blocked only by the same-entity check. The entities User and Claude mark the channel a memory came from, not different subjects.
Other cross-channel corrections: 13471 -> 13484 (0.803); 7906 ("lacks the playwright module") -> 20798 ("includes a headless browser"), 0.755, both still active.

## Estimate (inference)
About 4.3% of active memories have an uncaught contradiction or revision partner (95% interval 2.3% to 10.5% on 6/120): about 29 stale pairs (13 to 70), against 65 supersessions made. A lower bound: corrections of a clause buried in a longer memory are not near the top 5 (11500 / 16678 at rank 27).

## Recommendation
- Compare with the top 5 at >= 0.70 (5 of 6 in the sample; about 3.4 candidates per write; about 1.5% of candidates are real corrections, so the judge's false-positive rate matters most).
- Treat User and Claude as one subject pool; keep Jack, Sentinel and Voice separate (the 2026-08-17 incident concerned those).
- Ask whether the new memory says any part of the old one is false, out of date or withdrawn.
- Buried clauses: Jill's flag-at-recall covers them better than a write-time check.

## Limits
One judge; 6 positives; top 5 only; the gate simulation is approximate (rebuilt index); probe failures (which default to "distinct") not distinguished from real verdicts.

## Side finding (checked)
`src/chat/reflection.py` (about lines 710-765) cuts memory text to 240 characters; 376 of 1,424 memories are exactly 240 characters and many end mid-word.
