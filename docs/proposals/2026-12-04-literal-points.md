# Literal points and text (2026-12-04)

**Change.** A paragraph added after "Points before text" in Jill's
`capabilities` (`scenarios/jill-chat.yaml`). Points are literal claims; a
metaphor is neither a point nor an inference; text makes no claim that is not
in a point; a claim from training is labelled `memory` and marked in text as
background not checked this turn. Reasoning level and thinking budget are
unchanged.

**Fault.** In turns 10184 and 10185 (2026-12-04, 17:17 and 17:20 UTC) her
points were metaphors labelled `inference`, and her text added claims and
closing images that were in no point. The post-turn grader (`claims.py`)
graded those claims `model_prior stable`, so no verification ran.

**Review.** Wording from her research dispatch
(`research_traces/research_2026-12-04T17-33-19Z_6146c1.txt`, item 12) and
her amendments (conversation.txt, 17:49:48 UTC). A fresh-context review found
four sentences that could be read two ways; they were fixed. Jill accepted the
diff at 18:24:58 UTC, on condition that measure (b) can be computed.

**Two vocabularies.** The prompt now labels a claim from training `memory`.
The post-turn grader still classifies the same claim as `model_prior`. They
do not conflict: the label is how she marks a point when writing, and the
grade is how the auditor classifies the reply afterwards.

**Trial.** 14 days from the restart that makes it live. At the end, an LLM
judge (not keyword matching) runs the same procedure over her respond records
from the 14 days before and the 14 days after:

- (a) the share of points that are figurative rather than literal claims;
- (b) the share of claims in text that no point supports. The text claims
  are the ones `claims.py` already extracts into `claims.jsonl`. The points
  are in each turn's `working_log` in `reasoning_trace.jsonl`. Nothing
  compares the two today. The judge does that comparison, and it is built at
  the end and run identically on both periods. Both inputs are recorded for
  both periods (431 traces with points since 2026-11-20), so there is no
  need to build it before the restart;
- (c) reply length on turns with no tool call;
- Bruce's own reports of drift.

**Revert** if (a) and (b) do not fall, or Bruce reports drift as often as
before, or he finds task replies losing content he needed.

**Judge smoke test.** Jill accepted the end-of-trial judge at 18:26:19 UTC,
asking that it be run on about five before-period traces within the first
one or two days of the trial, so a broken judge is found then and not on
day 14.

**Judge built and smoke-tested 2026-12-04:** `measure/literal_points/judge.py`,
local model on port 5000 (her traces stay on the machine). Five before-period
turns (10182-10188), run twice: every turn judged; it marks the shadow points
in 10184 figurative and the cortical and vertebrate claims in 10185 as in no
point. The two runs agreed on 21/25 point verdicts and 46/49 claim verdicts,
so a per-period difference of a few points is noise. Run both periods with the
same version of the script.
