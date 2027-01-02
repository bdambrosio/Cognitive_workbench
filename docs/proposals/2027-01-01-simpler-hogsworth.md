# Proposal: a simpler Hogsworth

1 January 2027. Bruce asked which mechanisms Hogsworth has and whether all are needed. Use was
counted in three test runs, of which two share their first part. Numbers below are from those.

## Done tonight, with Bruce's yes

| Removed | Why |
|---|---|
| The calendar's second look after 15 minutes, and the field that said who would be there | Six uses, none of them useful |
| The limit of 120 turns an hour, for Hogsworth and the working group | The busiest hour had 31 |
| `src/chat/person.py`, two texts that the core had already replaced, and the half of `measure/core_compare` that compared it | The characters run on the core. Git has the old code |

About 1,000 lines fewer. All tests pass, the calendar question was right 52 times of 52 on the real
model, and the comparison of Jill's old and new code is the same to the letter.

Three comments in Jill's files still name `person.py`. They can be corrected with the next change
that she agrees to.

## To decide

Bruce said yes to 2, 3, 4, 5 and 7 the same evening. 2 and 7 are done: on the real model the new
text for 2 was right 15 times of 15, and that for 7 kept what was written 10 times of 10.

### 1. Opening times: keep
A place can have a time before which nobody can go there. It kept people out of Hogsworth from
Wednesday until Sunday noon. After Sunday 18:00 all the times have
passed. An earlier draft proposed to remove the field. Bruce asked why a working capability should
go, and there is no good reason: it does what it is for, costs two lines, and does nothing where it
is not used. It is a single date, not opening hours that come round every day. If those are ever
wanted, that is a new proposal.

### 2. Each promise in one place
An arrangement is now kept on the calendar, under "what is settled" with that person, and often in
a memory. On Monday, one settled list still had Sunday's train. In the walking test three of
eight were reminded of the seminar twice.

**Proposed:** what has a day goes on the calendar only. "What is settled" keeps what holds without a
day, such as a promise not to ask about something. Memories stay as they are: to remember that
one promised something is natural. This changes one text and adds nothing.
**Risk:** something without a clear day falls between the two. Check it with past conversations first.

### 3. Hearing others before speaking: into the core
Before an answer goes out, the agent takes in what has meanwhile been said in the same
conversation, once. Now this works only in a room, in the part that Hogsworth and the group share.
**Proposed:** the rule is in the core, and each kind of agent says only where its waiting messages
are. It replaces code and is not added beside it. News and sensors do not count.
For Jill it stays off until she has moved and agreed. Joan tries it first.

### 4. How a turn arose: into the turn's own record
`came.jsonl` holds who was present and who spoke, in a file beside the record of turns. It was made
so as not to touch the code that Jill runs. In the core it can be part of the record.
**Risk:** the worlds that exist have the old file, so both have to be read for a while, or the old
one is converted once. hogsworth2 is not converted without Bruce's yes.

### 5. One call after a talk instead of three
Calendar, views and memories each read the same passage in a call of their own. Together they are
most of the work after turns, which is about a quarter of all model time.
**Proposed:** try one call on recorded talks against the three, and read both without knowing which
is which. Keep three if quality drops. The gain is time, and we are not short of it now.

### 6. The core without a user: a plan, for Bruce to review
**Correction.** An earlier draft said that the core is still an assistant's loop, of which 37
functions had to be replaced. Most of this was already done on 31 December. Of those 37, 24 fill
places that the core leaves empty on purpose, 12 add to what the core does, and one replaces it.
What Jill does for a user already stands in her own part, `src/core/extensions/jill/`.

**What the base is.** A superclass. Nobody ever runs it. It holds what every agent has: turns,
memory, concerns, tools, helpers, records. Three kinds of agent stand on it:

    the core (never run by itself)
      whoever lives among others  ->  Hogsworth, the working group
      Jill, and Joan for now

**What is left to do.** Some of the user is still in the core:
1. The list of what the user cares about: its rules in `concerns.py`, its heading in `prompts.py`,
   and its settings in `loop.py`. They move to Jill's `user.py`.
2. "What I did that the user may not have seen", in `prompts.py`. The same.
3. The names `User` and `Voice`, which the core assumes for whoever it cannot name. The agent
   says who that is.

Nothing is added, and no behaviour changes for anybody.

**How we know.** After each of the three, the comparison of Jill's present code with the new must be
the same to the letter, and the tests of Hogsworth and the group must pass. If a step cannot be made
without the core asking which agent it runs, it stops and comes back to Bruce.

**When.** In the week of 4 January, once Hogsworth is under way, and before Jill's move. She does not
run this code yet. She is told, and her consent is for the move itself.

### 7. What is written on a thing stays with it
A list in somebody's pocket became a note from a stranger, because the world kept the paper and not what was on
it. A thing already has a `note`. **Proposed:** one sentence in the text for `do`: when something is
written on or in a thing, its note says what. No new field.

## Leave, and look again at the review on 9 January

- **The extra turn when a room falls silent.** 17 of 23 led to nothing. But a turn is also what
  starts the settling of a talk that has died down, so it cannot simply go.
- **Small things noticed.** 327 in one run, none became a concern. They need three recurrences in a
  week, and no run has lasted a week. It is Jill's mechanism, and costs a few lines in one call.
- **Tools nobody used:** collections, the calculator and Draconia's scripts. Three days are too few.
- **About 42 bells and household events a day.** This is data, and easily thinned if it tires people.

## A question I should have asked first

Jill already had a shared world, `src/world`. By its description it is a landscape in which
figures walk and see each other, without rooms, letters or things. I do not think that it would have
served, but nobody weighed it at the time.

## Order

2 and 7 are done. 3 and 4 together, before Joan.
6 after that. 5 last.
