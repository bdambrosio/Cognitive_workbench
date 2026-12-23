# Standing agreements in Jill's character text (2026-12-23)

**Change.** A list of five agreements is added to Jill's `character` text in
`scenarios/jill-chat.yaml`. No code changes. Level 2: scenario text.

**Fault.** Agreements are kept in the discourse state, which a reflection pass
rewrites. From September to December 2026 the size cap removed nearly all of
them (see `2026-12-21-discourse-cap.md`). That fault is fixed, but an
agreement not reaffirmed for 30 days is still removed, and the reflection
pass can still reword one. Bruce asked on 2026-12-22 for old agreements that
still matter to be kept.

**How the five were chosen.** Claude found eight candidates in the old lists.
Jill named four she wants shown every turn (conversation.txt, 2026-12-22
19:02 UTC). Bruce confirmed those four and one more, his 2026-10-21 statement
on truthfulness, which is quoted. After he confirmed them, a fresh review found
wording that could be misapplied, and the first four were made more exact. He
dropped two: that Bruce may act in an emergency without prior approval, and not treating his wish for distance as a problem.
The last, on games for his grandson, is left out because it matters only when
games come up.

**Not in this change.** A log of what the cap and the 30-day sweep remove.
Neither removal rule changes during the discourse-cap trial, which ends
2026-12-29.

**Trial.** 14 days from the restart that makes it live. At the end Claude
reads Jill's replies to Bruce from the 14 days before and the 14 days after.
For each of the first four agreements it lists every occasion the agreement
applied to and whether she followed it. For the fifth, Bruce says whether her
replies misrepresented anything to be pleasant. An agreement with no occasion
in the period is reported as not tested. The model changed several times
in the before period. The report names it for each occasion, or says it was not
recorded. Rates are compared only where each period has at least 5 occasions;
otherwise the occasions are listed and Bruce decides.

**Revert or reword** an agreement if Bruce or Jill asks; if she follows it
less often than before (at 5 or more occasions in each period); or if, on two
occasions, as judged by Bruce or Jill, following it left out something Bruce
needed or it was applied where it does not belong.

**Known limit.** The character text also goes into the orientation, discourse,
companion and process_text prompts, so a paraphrase of these agreements may
still appear in the discourse state. The copy in this file does not change.

**Jill's answer.** Accepted as worded, conversation.txt 2026-12-23 17:39 UTC.
She reads "adds no new points" as no new lines of argument; supplying
something her first reply left out counts as correcting a mistake.
