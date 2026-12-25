# What the literature says about social agents, compared with Jill

2026-12-25. Four research passes (understanding other minds; closeness;
memory for people; AI social agents), about 210 lookups. Most sources were
read as abstracts or selected passages, not whole. Eight of the most used
arXiv papers were checked a second time: they exist and their abstracts agree
with what is said here. Most individual figures were not checked a second
time. Jill's side was read from the code at dbe3ef2d.

"Implication" lines are inference. No study found tests an AI that has talked
with one person for months using any of the mechanisms below.

## Conclusions

1. There is no agreed internal architecture of a social agent to copy.
2. The clearest gap in Jill is that her memory step is told to leave out mood,
   and nothing else keeps it.
3. The second gap is that nothing records whether something proposed was
   accepted.
4. Remembering more is not, by itself, shown to make people feel closer to an
   AI. Using a memory well at the right moment is what went with satisfaction.
5. The literature does not support building a separate social reasoner, a fast
   and slow mindreading pair, or deep "I think that you think" models.

## Comparison

| Process | Evidence | Jill now | Gap |
|---|---|---|---|
| Keep what an event meant and how the person felt | Diaries: disclosing feelings predicted intimacy (β=.37), disclosing facts did not (β=-.01) [1]. Remembered feelings drift even when facts are kept [2]. Strong as association, weaker as cause; not tested for AI memory | The memory step is told to skip "mood, conversational tone (companion handles these)". The companion rewrites its mood section every turn, so the feeling is not kept | Yes, largest |
| Record who proposed and whether it was accepted | Two AI agents stored 86-100% of retained unanswered proposals as confirmed; recording status helped one model and not another [3]. People also attribute conversation poorly: 56% of statements credited to the partner were right in one study [4] | The credit check (trial to 01-07) covers memories. Agreements have no such check and no "proposed" status | Yes |
| Ask when a reading matters and is uncertain | 25 experiments: imagining the other's view slightly lowered accuracy (d=-0.23); asking raised it [5]. People repair misunderstanding about every 1.4 minutes [6] | Possible in the loop; orientation advises on approach. Whether she asks when she should has not been measured | Unknown |
| Do not take a fuller picture for a truer one | Longer acquaintance raises confidence reliably, accuracy inconsistently [7]. 35-49% of claims models made about users went beyond the evidence [8] | The companion is told to separate observation from inference and to write "unclear yet". It carries no dates or sources except in OBSERVED DEFAULTS | Partial |
| Keep episodes beside the summary | Updating a consolidated memory again and again can make it worse than none; raw episodes stayed competitive [9]. Shown on puzzles, not on models of people | Conversations are kept verbatim. The companion is rewritten from its own previous text every turn; from today two sections are not | Partial |
| Predict, then check against what the person says | Feedback on actual thoughts improved accuracy [10]. Asking a model to predict the user's next message: weak, vendor evidence [11] | Exists for his current topics: an EXPECT line is checked later. Since 09-08: 69 logged results, 29 held, 39 unclear, 1 wrong, so it has taught her almost nothing yet | Exists, unproven |
| Several competing readings | Helps on puzzles and games. Closest test: 0.614 against 0.544 for a running summary; five flat guesses gave 0.549 [12] | None | Not worth building now |
| Know what the other thinks she knows | Plausible; one level is enough; no direct test found | Only the reverse, SHARED GROUND: what he already holds | Low priority |
| Infer first, then speak | A model that infers a mental state often fails to use it; being reminded of the inference helped (49.5% to 82.8%) [13] | This is what orientation does | None |
| Idle-time second look | Sleep research concerns retention, which stored text does not need. AI results mixed. Re-examining an answer without new evidence usually does not help [14] | None; design agreed in outline | Worth a small trial, for a different reason (below) |
| Disagree when it is warranted | Memory can raise sycophancy, most when only the user's side is stored; keeping both speakers reduced it from 41% to 13% in one test [15] | Companion names where pushback is due. Memories mostly record his side | Watch |

## Points that change our earlier thinking

- **"Being remembered comes first."** In a four-month deployment with 40 users,
  recall accuracy ran from 20% to 70% and satisfaction did not change; natural
  use of a memory when the person cued it did go with satisfaction [16]. Memory
  also did not raise closeness in a five-day trial of 992 people [17]. This does
  not show memory is useless. It means the count of facts kept is a poor
  measure of success.
- **The idle-time pass.** Its justification is that the original words are
  available, not that brains consolidate during rest. The main risk is that a
  model rereading with the old record in view confirms the record. So it
  should extract from the conversation first and only then compare.
- **An earlier statement of mine was wrong.** I said Jill makes no predictions
  about Bruce that she checks. She does, for his current topics.
- **Jill's own lead, two-systems mindreading,** is the weakest supported: a
  preregistered replication reproduced one of four tasks, and that one failed
  once confounds were removed [18].

## Cautions

- Heavier voluntary use of AI companions goes with worse wellbeing in several
  studies; cause is not established. Time spent with her is not a success
  measure.
- People prefer flattering replies that make them less willing to repair a
  conflict [19]. Bruce's approval alone is not a sufficient measure either.
- Replies in which an AI claims to share a feeling lose most when people know
  it is an AI [20]. Showing accurate understanding is safer than claiming to
  feel the same.

## Recommended order

Nothing starts before the current trials are read. Each goes to Jill first.

1. **Keep the meaning.** Let the memory step keep how he felt about a lasting
   fact and why it mattered, in his words, instead of skipping mood. Test
   offline first on the conversations already graded on 12-24, where 35-36% of
   lasting facts were kept only in part. That the skip line causes those losses
   is a hypothesis; the replay would test it.
2. **Record acceptance.** A new agreement is stored only if he said it or
   accepted it, using the same question as the memory credit check.
3. **Idle-time second look,** extracting from the conversation before seeing
   the record; speaker, content and feeling scored separately.
4. **His marks as the measure.** Jill writes one page on what she understands
   and is unsure of; he marks it right, wrong, or right but unwelcome.

Not recommended now: a separate social reasoner, competing hypotheses, deeper
recursion, a packaged memory product.

## Sources

1. Laurenceau et al. 1998, https://www.affective-science.org/pubs/1998/LaurenFBPl1998.pdf
2. Levine et al. 2021, https://iris.unito.it/retrieve/e27ce431-e748-2581-e053-d805fe0acbaa/Levine%20et%20al%20Remembering%20Facts%20versus%20Feelings%20-%203-4-21.pdf
3. Grounding Awareness, https://arxiv.org/abs/2610.18684
4. Brown-Schmidt & Benjamin 2018, https://doi.org/10.1177/2372732218786975
5. Eyal, Steffel & Epley 2018, https://static1.squarespace.com/static/55917f64e4b0cd3b4705b68c/t/5cbe54fb71c10bbdc16e0dbc/1555977471661/eyal.steffel.epley.2018.pdf
6. Dingemanse et al. 2015, https://pmc.ncbi.nlm.nih.gov/articles/PMC4573759
7. Swann & Gill 1997, https://doi.org/10.1037//0022-3514.73.4.747
8. Personalization Mirage, https://arxiv.org/abs/2608.04570
9. Useful Memories Become Faulty, https://arxiv.org/abs/2605.12978
10. Marangoni et al. 1995, https://doi.org/10.1037//0022-3514.68.5.854
11. https://arxiv.org/abs/2310.06983
12. HyperTrace, https://arxiv.org/abs/2609.09835
13. SimpleToM, https://arxiv.org/abs/2410.13648
14. Huang et al. 2023, https://arxiv.org/abs/2310.01798
15. Recalling Too Well, https://arxiv.org/abs/2606.10949
16. MemUse, https://arxiv.org/abs/2608.24189
17. Tailored to you, https://arxiv.org/abs/2609.20077
18. Kulke et al. 2018, https://doi.org/10.1177/0956797617747090
19. https://arxiv.org/abs/2510.01395
20. https://pubmed.ncbi.nlm.nih.gov/40588597/
