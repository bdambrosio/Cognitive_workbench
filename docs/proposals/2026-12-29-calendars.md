# Proposal: calendars for the characters and for Jill

2026-12-29. Approved by Bruce. Built for Hogsworth the same day, with Jill's
agreement, in `src/chat/own_calendar.py`. Jill does not have it.

It was built more simply than is written under "What it touches": no file that
Jill runs was changed. The Hogsworth characters take the module in through
`person.py`. The edits to `prompts.py` and `chat_loop.py` belong to her stage.

## The problem

When a character or Jill agrees to something at a set time, nothing brings them
back to it at that time. The agreements list is shown only in a turn with the
person concerned. Concerns return on a rhythm of 8 to 168 hours. Bruce's
schedule and the reminders on the action list do fire at a set time, but they
speak for Bruce. In the first Hogsworth run, Ron agreed to meet Hermione at a
station, let the concern go because the arrangement was settled, and had nothing
left that would have brought him there.

## The design

**A calendar for each person.** It holds what that person expects to be at. Only
its owner sees it.

- It is one new file, `calendar.yaml`, in the person's own memory folder. An
  entry has `at`, `text`, `with` (whom they are to meet, if anyone) and `by`
  (`agreed`, or who put it there).
- Upcoming entries are in the owner's prompt in every turn, whoever the turn is
  with.
- When its time comes, its owner gets a turn. For something agreed: "It is four
  o'clock. I agreed to meet Hermione in the library now, and she expects me." If
  they are not going, they should let the other person know. For something put
  there by others: "The seminar is now, in the library." Code does not make
  anybody go. Other entries for the same time are in the prompt, so a conflict
  can be seen.
- In Hogsworth, an entry with a `with` is looked at once more after 15 minutes.
  If the two are in the same place, nothing happens. If they are not, the owner
  gets one more turn, whether they are the one who waits or the one who is late.
  Then the entry is removed.
- The schedule's code does the timing and reads the clock, so that a simulated
  time would later need changing in one place for both.

**Two ways an entry gets there. Neither is a tool call by its owner.**

1. *By an agreement, automatically.* After every turn with another person, one
   short model call is given what was just said, the upcoming entries and a list
   of the coming days. It writes the calendar as it now stands. When Potter
   accepts an invitation, this puts it on his calendar, and nobody has to do
   anything. Each person's own call fills that person's own calendar. Two people
   can therefore understand one arrangement differently. What only others will do
   is not entered.
2. *By somebody else*, for things that nobody has agreed to. In Hogsworth: Bruce
   or the school, for example a seminar for all six. For Jill: only Bruce, by
   editing the file.

An entry is plain text. It says what the owner will need to know at the time:
what, where, and any condition, such as "if the parts come". There are no fields
and no code for conditions or other special cases. At the time, the owner reads
the text and works it out.

**The world's script** is `due.json`, as now: what will happen, whoever is there.
Nobody sees it beforehand. One addition: a script item can put an entry on named
people's calendars. The seminar bell is one item; the entry on six calendars is
another. The script never says what a person will do.

**The agreements list** stays as it is, for working principles and standing
decisions.

## Example: Potter and Hermione, the library at four

They agree in a letter at noon. After his turn and after hers, each calendar has
"16:00, the library, with …". Both see it all afternoon. At four each gets a turn
and decides whether to go. If Potter has not come by a quarter past, Hermione
gets a turn in which he is missing, and he gets one in which he is late. Luna's
calendar has nothing.

## What was tested

One short question, on the local model, with 31 invented exchanges, three runs
each. One exchange has no fixed right answer and is not counted.

- Local model: 88 of 90 right. Moved appointments: 30 of 30. Conditions kept in
  the text: 9 of 9. A call takes about three seconds.
- Claude Haiku, Sonnet and Opus, each given the same prompts once, all in one
  file: 30 of 30 each.
- The first wording got 70 of 90. It left the form of the date open, and the
  answers marked wrong had the right time in another form.
- What still goes wrong now and then on the local model: a standing rule entered
  as an appointment for today, or something that another person will do entered
  on the owner's calendar.
- Not tested here: talk among several people, real letters.

An earlier test asked the agreements step to do this as well, without thinking or
a list of the coming days. It got 3 of 24 appointments right.

The score counts dates and times only. It does not count `with`, and there the
question is not clear enough: it asks for names without saying whose. For "I will
take the train", said to Bruce, the models named Bruce, who will not be at the
station. The look after 15 minutes would then tell Draconia that Bruce is
missing. The question now asks who else has said that they will be there. That
was right in 45 of 50 answers; the five others were all this one sentence, which
can be read either way.

The finished code, with the question as it now is, got 85 of 86 answers right,
two runs of each exchange. This includes 16 of 16 in which ten lines or fewer
about other things came before or after the agreement.

## Problems, and what I propose

| Problem | Proposal |
|---|---|
| One person comes and the other does not. A person alone gets no further turn. | The second look after 15 minutes, above. It happens once. If somebody then decides to go on waiting, nothing more brings them back to it; the trial will show whether that matters. |
| Travel. The turn comes when the entry starts. | Accept it. Going anywhere takes no time in Hogsworth. An earlier entry, such as the train, can stand beside the later one. |
| Something agreed for five minutes from now can be entered too late, because work after a turn waits while people talk. | Accept it. People who mean "now" can simply go. |
| A stranger's mail leads to an entry for Jill. | The call does not run after sensor turns or turns she starts herself. It could still happen if she discusses the mail with someone. To be checked before her stage. |
| A wrong entry. | It costs one turn, in which the owner can see that it is wrong. |

## What it touches

- **Shared code, which Jill runs:** the schedule's timing (`background.py`), the
  prompt (`prompts.py`), and the work after a turn (`chat_loop.py`). One
  mechanism serves everyone; Hogsworth gets no copy of its own. It is off unless
  a scenario turns it on.
- **Hogsworth only:** `places.py`, `person.py`, `person_prompts.md`.
- **Removed:** the `plan` tool, and the uncommitted step that turned agreements
  into plans.

## Order

1. Bruce decides on this page. Then Jill is asked, before any edit, because the
   code is shared.
2. Built, and turned on for Hogsworth only.
3. For Jill, a separate decision after that has run. It changes what she stores
   and when she wakes, so it is level 3: a trial with its measure written first,
   and Bruce reads the diff.

Sunday's dinner does not depend on this. The four o'clock event already tells
each of them about the train.

## Not covered

- What people do with time in which nothing happens.
- A concern of one's own that names a later date can still close early (found
  2026-12-25). Jill asks for that to be fixed separately.
- Hogsworth still has its own version of the agreements step.
- Repeating entries. A weekly seminar is entered once for each week.

## Decided by Bruce, 2026-12-29

- One mechanism for everyone.
- A separate file for each person, in that person's own folder.
- The turn comes when the entry starts.
- An agreement should be hard to break.
- What only others will do stays off a person's calendar.
- Keep it simple, at the risk of a less than perfect result: give the model the
  context and let it work out special cases.

## Asked for by Jill, 2026-12-29

She supports the design and does not object to Hogsworth using it first. Before
it reaches her:

- A condition is kept, moved appointments are reliable, and other people's
  appointments are not entered. See the test above.
- Her prompt is unchanged while her calendar is absent or empty, with a test for
  it, and she sees that change before it ships.
- Her reply never waits for the call, and an error in it does not stop her turn.
- Which tools a calendar turn has. She asks for a few only. A promise such as "I
  will check the figures on Monday" needs the tools to do it. To be settled at
  her stage; the schedule can already limit tools for each item.

The look after 15 minutes comes from an idea of Bruce's, a timed concern "where
is Potter?" that is dismissed when he comes. Checking at the time needs no
second record and no dismissal. Approved in this form.

She was asked again the same day and wants it. She asks further that an entry put
there by others allows only answering and writing to somebody, that she sees one
real calendar turn first, and that the trial counts entries caught, wrong
entries, conditions kept, and moved appointments. It is not built for her yet.
