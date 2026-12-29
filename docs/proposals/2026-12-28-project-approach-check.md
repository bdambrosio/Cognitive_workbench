# Research projects: an approach page first, one review, one correction

2026-12-28. Level 3: it changes the `research-project` tool, its description and what
its reports to Jill ask of her. Bruce asked for it and has approved the wording of
METHOD, REVIEW and CLOSING. Branch `approach-check`.

## The fault

The first design project run through the tool (68 minutes) was delivered with three
serious problems open. It did not fit Bruce's question, and two full reviews did not
say so: they checked figures and consistency. Two of the three open problems came from
the corrections.

## The change

1. `draft` requires `example`: one made-up case, from start to finish.
2. Before its main work the worker writes an approach page of at most 700 words. The
   local model checks it: three times whether it would give Bruce the answer he asked
   for, and three times whether it keeps his rules. The worker revises the page once.
3. The project then waits. Jill shows Bruce the page and the remaining doubts with
   `report`. His answer goes back with `message`, and only in a turn that he begins after
   the page was shown.
4. The report gets one full review and the same local check. If either names a problem,
   there is one round of corrections, then a check of the corrections alone.
5. The report is always delivered, with what is still wrong listed at its end.
   "Accepted" and "refused" are gone.
6. A new instruction from Bruce brings a full review again.
7. A review may write longer answers, and is told when few steps are left.

Projects begun before the change have no approach page and need none.

## What a test showed

The same assignment was run again under these steps (85 minutes, 25 of them in a review
that ended without a verdict, which item 7 is meant to prevent).

- The local check found, on the approach page, that the user's logs would be read before
  he agreed. On the final report it found that effects were counted per firing where
  his limits are per reply. The hosted reviewer named neither.
- Three serious problems were again open at the end. Two again came from the correction.
  The closing check found both.
- Nobody noticed that effects can take days or weeks. The assignment did not mention it,
  and Bruce did not see it on the page, which was then about 3,000 words long.
- The test had no `example` in its assignment, and came before the 700-word limit and
  item 7. Those have been run only with scripted models.

## Trial

The next 3 projects, or until 2027-01-25, which is the trial already agreed for the tool.
For each, record:

- whether Bruce's answer to the page changed the work;
- the doubts of the local check that Bruce judges right, and at which step they came;
- the serious problems left at the end, and how many came from the correction;
- hours used, and hours spent waiting for Bruce.

**Revert** if the page is shown for all three and changes nothing in any of them, if a
project's work goes on without Bruce's answer, or if Bruce or Jill asks.

**Stored state.** Nothing in Jill's memory changes. Each project's own folder gets new
files and fields. After a revert, a project that waits for an answer to its page can be
answered as an ordinary question.
