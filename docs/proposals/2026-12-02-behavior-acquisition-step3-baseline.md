# Step 3: told-behavior baseline, replay, gap list (2026-12-02)

One reader (a Claude subagent); no LLM calls; candidates found by phrase search, every judgment by reading. The working data (commitments.jsonl, replay.json) were kept in the session scratchpad only. Window 2026-10-07 to 2026-12-02 (4,291 trace records).

## Baseline
16 commitments by Jill about her future conduct (K01-K16). 3 had no recurrence (including the Jack review, K14); K15 not judged.
- All: 20/37 occurrences followed; unprompted 16/33.
- Event-tied, no text in the situation that states the behavior: 0/15 (K02 ask `security` instead of relaying a dead job; K07 outreach pings are noise; K08 sender attribution on mail-watcher turns).
- Event-tied, where a concern instruction or schedule item text states it: 10/10. Control: the K08 rule was followed 4/4 in morning summaries (schedule text carries it) and 0/5 on mail-watcher sensor turns (it does not).
- Input-tied: 3/3. Action-tied: 7/9 (2/4 without the weak K01).
- Age: too few occurrences within 20 turns to compare; K07 and K08 failed on first recurrence (about a day); K13 broke 5 turns after it was made.
- 7 of 16 commitments have no memory recording Jill's own commitment; reflection records what Bruce or Claude said, not what she said she would do.
- K07, trace 8242 (checked by Claude): recall showed the stale Note_15158 "Outreach is paused until Monday"; her first thought reasoned from the pause.
- K02/K07: the per-turn orientation ("relay once, don't investigate") pushed against the commitment.

## Replay (direction 1)
16 occurrences with a commitment memory available. Real `_recall` on a store copy, memories created after the turn filtered out.
- Keyed on input: 3/16 at k=3, 5/16 at k=8. Keyed on her first thought: 3/16 at k=3, 3/16 at k=8. Either at k=3: 5/16. Actually shown in those turns: 0/16.
- The thought key hit only when the thought named the subject; routine first thoughts are generic.
- Fidelity: the replay matched what was actually shown on 27 of 78 top-3 slots (35%); absolute ranks are indicative only.

## Gap list (direction 2)
Trace record fields: turn_seq, ts, source, autonomous, exit_reason, iters, user_input, orientation, active_concerns, recall_hits, companion_state, discourse_state, prefix_trace_refs, working_log, raw_response, substrate_line, embodiment_line, tool_meta.
- Present: action (working_log, raw_response), rough situation (source, user_input, orientation, active_concerns), short reasons (thought), what was available (recall_hits).
- Missing: a short situation description or type; outcome (only concern fires have fire_outcome, 1,704/2,277 unobservable since 10-07, and no fire_id in the trace to join them); who judged; forward link to a later correcting turn; status (good, superseded, retired); recipient and delivery.

## Limits
One reader; small samples (stated as counts); occurrences capped at 5; replay fidelity 35%; supersession state is today's. Pre-existing: recall's recency code treats local created_at as UTC (7-8 h skew).
