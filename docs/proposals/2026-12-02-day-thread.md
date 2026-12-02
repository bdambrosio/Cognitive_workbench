# Design: the day thread

Draft, 2026-12-02. Sent to Jill for discussion the same day. To ship after the 7-day
trial of the schedule move (`2026-12-02-schedule-move.md`) ends, so the two
changes to when she wakes do not overlap.

## The problem, as measured

Concerns do not carry work to completion. Two facts from her log, 18 Nov to
2 Dec:

- 304 of 492 concern fires were three recurring jobs (the PV check, the X
  feed, the Ramana saying). The schedule move takes those out.
- The concern cap (12 non-seed concerns) is full. Since 29 Nov, six
  concerns were refused because of the cap, and each was a real pursuit:
  finish the seismic Round 2 review; check the CADEM ADEM registration
  before the training; finish the Gen-Z employment dispatch; report the
  teortaxesTex findings; track the post-mortems of the Canada and UK
  attacks; monitor the research-brief trial. The cap was held by watches
  and by concerns whose instructions wait for an event ("When Claude
  presents a diff...", "pending User's go-ahead"), which a rhythm cannot
  serve.

Nothing looks across her open work and decides what the day is for.

## Design

Two schedule items and one Note. No code.

**The note:** her own Note named `day-thread`, written with the `note` tool
(live since 2026-12-02, d7b54b7d). Jill chose her own Note over the vault on
2026-12-02: it is continuity for her, which Bruce can read (in the resource
browser) but does not overwrite. If Bruce asks her during the day to change
it, she can, because the tool is available in her ordinary turns.

It has at most six lines:
- the first line: `Today:` and the day's question;
- up to five lines, one for each item where silence has a cost. Each line
  says what the item is, whose it is (hers, or Bruce's that he handed to
  her), when it falls due or what triggers it, and where it stands.

What qualifies as a line, in Jill's words of 2 December: commitments with
a due point or a trigger; Bruce's concerns about to expire with nothing
closing them; things she said she would do that the record does not show
she did. What does not qualify: recurring jobs, and anything with no due
point or trigger.

**Evening item**, 17:30 daily, tools `note` and `recall`. She rewrites
the note from what is open. She also says to Bruce, in two or three lines,
whether today's question moved, and if it did not, why not. If the machine
is shut down before 17:30, the item runs once at the next start, before the
morning item, because the schedule runs missed occurrences earliest first.
It is then told that it is running late, and writes about the previous
day.

**Morning item**, 07:05 daily (it runs at boot, about 08:30, after the
Morning mail summary), tools `note`, `check-calendar` and `recall`. She
reads the note and today's calendar and asks Bruce one question that the
day turns on, taken from what is open. She writes it as the note's first
line. The question names something specific that can be settled or moved
today. **"Nothing today" is not an allowed answer.** If the note is empty,
the question is to Bruce: what is today for.

She does not decide how the question comes out. The question is a reason
to choose: which concern to work on, what to raise, what to leave.

## What v1 leaves out, and the trade

- **The question in every prompt.** In v1 the question lives in the note
  and in her morning message. Later in the day the morning message may have
  left her conversation window, and she would have to read the note to see
  it again. v2 would add a line to her prompt showing the note's first line:
  a small code change at level 2 or 3. Build it only if v1 shows she loses
  the question by afternoon.
- **Concern triage that asks whether a fire serves today's question.** This
  is the strongest link between the question and what she does, and also the
  largest change to how concerns are weighed. It waits for evidence from v1.
- **Recent commits as input.** Not in v1. Reading them takes a repository
  tool, which would make the morning turn a tool loop, something Jill asked
  to avoid.

## Separate from this, and sooner

The cap is full of concerns that wait for an event. Asking Jill to review
her ten remaining non-seed concerns after the move, and to retire the ones
that are stale or event-shaped, frees room for pursuits at no cost. That is
her decision, not a code change. The day thread is also a better home for
event-shaped items ("due when Bruce says go") than a rhythm is.

## Review level and trial

Level 3: the items change when she wakes and write stored state (the
Note). No diff: the change is the text of the two items. Snapshot: her
directories as usual, including `resources/Jill-notes/`. Rollback: remove
the two items and delete the Note.

Trial: 7 days of machine uptime. Written before shipping:
- Measures: each morning, a question that names a specific open item; each
  evening, whether it moved or why not; the note never longer than six
  lines and never holding a recurring job; every line traceable to a turn
  in the record (no invented commitments); Bruce's judgment, day by day,
  of whether the question was the right one; the share of concern fires on
  pursuits.
- Revert if: Bruce judges it noise on 3 of the 7 days; or a line claims a
  commitment the record does not show; or recurring jobs appear in the note
  on 2 days.

## Decided by Bruce, 2026-12-02

- The evening item at 17:30 local.
- The morning question as its own message, separate from the mail summary.
- The note is her own Note, not a vault file.
- It ships after the 7-day trial of the schedule move, about 2026-12-09.
