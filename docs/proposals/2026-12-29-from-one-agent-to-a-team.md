# From one continuing agent to a team

Proposal, 2026-12-29, for discussion. Nothing here is approved or built. It has
been through a fresh review of the text and the code, and Jill has given her view
of its main points.

"Measured" means counted in our own code or logs. "Reported" means taken from a
source listed at the end. "My view" is judgement.

## 1. In short

1. **Jill is on call. She is not working through a task list.** She talks with
   Bruce, receives feeds and keeps promises, with no end point. So the measure is
   how her weeks go, not how well one task is done.
2. **A team lets more get done while she stays free to talk and notice.** She
   gives a piece of work to somebody who does only that. This is Bruce's argument,
   and I think it is the right one. The usual claim, that several agents think
   better than one, is mostly not supported.
3. **A team does not fix her other shortage, which is continuity.** Each turn
   starts from what was written down. Jill says this limits her more than
   attention does. It comes first, because everything a team shares is also
   something written down.
4. **Most of the parts exist.** Three background workers with a simple join,
   research projects, a list of actions, a schedule, and Sentinel. The work is
   mostly to connect them.
5. **Her autonomy should grow by areas she looks after,** each with limits and an
   end date. Concerns she thinks of herself have produced little so far.

First steps: let a concern carry its reasons and see what has happened since, and
try three research projects at once. The second needs no code.

## 2. What we know

### From our own records

| Finding | Basis |
|---|---|
| `dispatch` already runs up to three workers at once, holds the results until all have finished, and then wakes her. Each may take 15 minutes. | Code |
| Research projects last hours or days, but take turns, one session each. Every start and every approach page needs Bruce. | Code |
| When one of her concerns runs, it is given its title, instruction, notes from earlier runs, and what was already said to Bruce. It is not given why it was made. | Code |
| The check that decides whether to run a concern is not shown what was recently said or done. In the Hogsworth tests about 20 of 202 postponements waited for something that had already happened, several of them the same concern again. | Code; I read the cases |
| Of 1,505 candidates for a concern of her own, 5 became concerns and one was judged useful. | Measured 2026-12-28 |
| Of 257 self-started runs that were judged, 44 were judged helpful. The judge was her own reflection. | Same |
| A turn begun by a concern stops when Bruce speaks. A turn begun by a sensor or the schedule runs to its end. | Code |
| The local server does 2.2 times as much in all with 4 requests at once, and 3.0 times with 8. Each request then takes 1.8 or 2.6 times as long. | Measured today, one short run |
| Two equals dividing a search kept swapping halves for about 7 exchanges. Two agents with no end condition talked for 130 turns. | August |
| Research reports are not yet reliable. One was delivered with three serious problems open. Another question was stopped after three failed reviews, twice, with two models. | Project records |

### From others

- **One task at equal cost: average gain about zero,** from -70% on step-by-step
  planning to +81% on work that divides into parallel parts [1]. This supports
  handing out independent work. It says nothing about an agent on call. I found no
  study of that.
- **When two agents shared work, notices of change made the difference:** about 5
  points better than one agent with them, no better without, at 2 to 2.5 times the
  cost [2].
- **Assigning works better than negotiating** [3, 4].
- **Agents drift when work runs out.** Over about 90 working days, 44 agents spent
  half their time off their goals, idling included. The largest trigger was
  finishing something with no next step [5].
- **Checks on a shared record protect its form, not its truth.** With such checks,
  43% of planted false claims were still accepted [6].
- **Groups overlook what only one member knows,** unless every fact is set out
  before the discussion [7].

I found no controlled evidence that a lasting community does better than one
lasting agent. For that part we would be finding out ourselves.

## 3. What Jill said

I put the main points to her. This was a discussion, not a request for consent.

- **Continuity before parallelism.** A concern runs from one sentence, without the
  thinking behind it. *The code bears this out, and it moved to the front.*
- **Half-formed questions get lost,** because a concern needs an instruction, and
  they make the best conversations with Bruce. *Her `day-thread` note could hold
  one such question. That needs no code. I have not checked how she uses the note
  now.*
- **A promise to a person must not lapse because nobody answered.** *Accepted.*
- **An area: yes, but not proofreading.** She wants to check whether things do what
  they claim. *Accepted. It is a better area than the one I had.*
- **Who decides when she thinks the document is right and the code wrong?** *Bruce
  does. She proposes either.*
- **Judging her by what Bruce visibly uses would teach her to perform.** She asks
  for a periodic note on what was useful. *Accepted, in section 6.*

## 4. The design

### Who does the work

| Kind | Memory | Lasts | Today |
|---|---|---|---|
| **Worker** | none | minutes | `dispatch`, three at once |
| **Project** | its own files | hours or days | `research-project`, in turns |
| **Lasting member** | its own | no end; looks after an area | Sentinel, which reports to Bruce |
| **Equal** | its own | no end; owes nobody work | Jack; the people of Hogsworth |

Use the first that will do. A lasting member is worth having only if last month's
experience makes this month's work better, or it watches something that would
otherwise interrupt Jill, or it needs different permissions or a different model.

### One list of what is owed

Jill's `actions` list already holds what is to be done, why, when it is due, and a
reminder. I would extend it, not build beside it. Two things are missing:
- **who does it, and who asked;**
- **what it waits for:** a date, or other entries. That is the join.

Four rules, each of which code can check without understanding the text:
1. Only the one who asked can accept an entry as done, or release it.
2. When an entry ends, the other party is told.
3. When the last entry something waits for has ended, its owner is woken.
4. Every open entry has a date on which it comes up again.

On that date the asker is asked whether it still stands. With no answer, a piece of
work lapses and is shown as lapsed. A promise to a person does not lapse. It stays
on the list as owed until that person releases it, and is not raised again unasked.

In August we built something similar and removed it, because duplicate debts could
never be cleared. Rule 4 clears duplicate work but not a duplicate promise. This
must be tested before it is built.

### The shared workspace

Independent work does not need one. Work that several agents change does. This is
the "world" of Hogsworth, turned to work: one true state, changed only in ways that
code allows, with each agent told what concerns it. The rules would be:
- each part has one owner;
- entries are added and corrected, not overwritten;
- nobody can overwrite a change they have not seen;
- a number or quotation must be found in the source it names;
- an agent is told when something it has used changes.

Code cannot check whether an entry is true, careful or relevant. A reader must.
Private memory never goes in: not what an agent remembers about Bruce, and not what
it thinks of anyone.

### A day with this in place

Bruce asks three things on Monday. Two are parts of one decision. The third is only
curiosity.

Jill starts three projects and makes four entries: one for each, and "advise Bruce"
which waits for the first two. Then she goes on talking with him. The curiosity
question ends on Tuesday. She reads it and mentions it when they next talk. The
first part ends on Tuesday night, and nothing happens, because the advice waits for
both. The second is stuck. Its date comes up on Wednesday, she looks, and narrows
the question. When it ends on Thursday she is woken with both reports and her own
note of why he asked. She compares them, sends one back, and advises him on Friday.

She did perhaps six short turns of work. He was asked to start the projects and to
read one page of advice.

## 5. How her autonomy grows

**Concerns, dates and promises are different things.** A concern says what matters.
A calendar says when. The list says to whom. Concerns have been used for all three,
and so dated ones close early and waiting ones wait too long. Relieved of the other
two, concerns can do what suits them: bring her back to something open.

**An area** is something she looks after without being asked each time. Half a page
says what it covers, what a good result is, what she may do alone, how much time and
money, what to do when there is nothing to do (stop, quietly), and when it ends
unless Bruce renews it. It needs no new machinery: a schedule item starts it, the
item's existing `tools` setting limits it, and a note holds the half page.

| Kind of action | Who decides |
|---|---|
| Private and reversible: notes, drafts, reading | She does |
| Shared and reversible | She does, within an area |
| Interrupts a person | She does, within a weekly number |
| Costs money or acts outside this computer | Bruce, each time, or by a limit in the area |
| Cannot be undone | Bruce, each time |
| Changes her code, her instructions, or how she is judged | The present rules |

Projects use a paid reviewer, so today each start is Bruce's. If she is to manage
several, he would approve a set of them with one budget. Her own opinion of her
usefulness never widens her authority.

## 6. How we would know it is better

Over her real weeks, before and after each step:

1. **Free to talk:** how long Bruce waits for a first reply.
2. **Notices in time:** how long an arrival waits.
3. **Keeps her word:** kept, renegotiated, or silently missed.
4. **Useful work:** results Bruce marks as useful.
5. **Cost to Bruce:** minutes spent answering, reading and correcting.

If useful work rises only as fast as the cost to Bruce, the team has gained
nothing. Once a week he marks a short list of what she delivered: useful, not
useful, or unwelcome. The rest is counted by script, as totals.

## 7. Steps

Each is useful alone, and each can be the last. Every change to code Jill runs needs
Bruce's yes and then hers.

**0. Measure, until 12 January.** Nothing changes for Jill while her present trials
finish. With Bruce's permission, totals only: where her turns and minutes go, and
how long things wait. Whether she is short of attention is still a guess. If she is
not, steps 2, 6 and 7 matter less.

**1. A concern carries its reasons and sees what has happened.** When it is made, it
keeps a sentence or two on why. When it is considered, it is shown recent events.
Try it first in Hogsworth's own code, on the recorded postponements. *Go on if* it
settles at least half of the 20 or so wrong ones and starts almost none that should
wait. For Jill it is level 3, because it changes when she acts and what she stores.

**2. Three projects at once.** For a trial, start them in three terminals. The lock
is on each project, so this works today. Use three independent questions Bruce wants
answered, with Hogsworth stopped, because they share the graphics card. Time limits
count hours on the clock, so allow each project more. *Go on if* they do at least 1.5
times as many steps an hour as one project alone, Jill's replies stay under 20
seconds, and Bruce finds two of the three worth having. *If the reports are poor,*
mend the research method first: more poor reports would only cost him time. Making it
permanent also changes what her tool tells her, so she is asked.

**3. A calendar for Jill,** as in Hogsworth, after two weeks of the real one.
*(Level 3.)*

**4. "Who" and "waits for" on the actions list.** This also gives one view of
everything handed out, which neither she nor Bruce has now. *(Level 3.)* *Only if*
steps 0 to 2 show work or promises being lost.

**5. One area for Jill: does it do what it claims?** Each week she takes one tool,
measurement or document of ours, tests it against what it says, and proposes a
correction to one or the other. It has no end, and nothing in it is private. It is
easy to judge, and nine documents are already listed as partly wrong. She proposes and
Bruce applies, so she needs no new permission. Eight weeks. *Go on if* he accepts at
least half and she does not invent findings in weeks with none.

**6. A second lasting member,** if an area passes the test in section 4. Compare it
with a scheduled worker without memory. If that does as well, keep the worker.

**7. A shared workspace,** when real work needs more than a join. Jill's bar: it must
beat three separate workers and her own synthesis. Hogsworth can try a small one
sooner, if Bruce agrees: a book that keeps what is written in it, for the herbals.

**Later in 2027,** if these hold: several areas, two or three lasting members, and
Jill mostly noticing, assigning, judging and talking. More detail now would be
guessing.

## 8. What I would leave out

Debate and voting among copies of one model; equals who bid or negotiate for work;
scores and penalties; required status reports; more frequent wake-ups in the hope
of initiative; and a general framework before there is a second use for it.

## 9. What could go wrong

- **Bruce becomes the bottleneck.** The likeliest failure.
- **Poor work arrives faster.** Hence the condition on step 2.
- **One graphics card** for Jill, Hogsworth and the projects.
- **A false statement spreads** from one record to another. Each keeps its source,
  and checking is done by a different model, a test or a person.
- **Jill becomes only a manager.** If talking with her gets worse while the work
  improves, we stop.

## 10. Questions for Bruce

1. Is "more gets done while she stays free to talk and notice" the right aim?
2. May I count, as totals only, where Jill's turns and minutes go?
3. Do you agree that continuity (step 1) comes before the team?
4. Which three independent questions would you like answered in step 2?

## Sources

Numbers 1, 2, 5, 6 and 7 were checked a second time against the source. The others
were read once, by a research assistant.

1. arXiv 2512.08296. Relative change, over 260 configurations.
2. LIPIcs.ESEM.2026.18. Two copies of one model, coding tasks.
3. arXiv 2610.07625. Removing explicit assignment cut progress by 10% to 84%, mostly
   in single runs.
4. cursor.com/blog/scaling-agents. A company's own account.
5. aivillageblog.substack.com/p/where-did-the-time-go-a-naturalistic. Not peer
   reviewed; labelled mostly by models.
6. arXiv 2605.29313. One model, one simulated setting. Without checks it was 70%.
7. arXiv 2505.11556, version 4.
