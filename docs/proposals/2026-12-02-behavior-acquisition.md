# How Jill acquires behaviors: analysis and directions

Design note, 2026-12-02. Not a proposal: nothing here is to be built yet.
Written by Claude at Bruce's request. Jill read it on 2026-12-02 (reply
at 21:48 UTC); her corrections are integrated below and marked "(Jill)",
and her remaining comments are in section 7.

## 1. The question

When someone tells Jill to do something in a kind of situation ("when a
research dispatch finishes, send Jack the path"), or when she does
something several times and it works, does she come to *do* it
afterwards? If so, by what mechanism, and how reliably?

This note separates two kinds of knowledge:
- **Declarative**: a statement that something is or was so. "I agreed
  to send Jack the path."
- **A behavior**: a tendency to act in a kind of situation. In the
  situation, the action happens without first recalling the
  conversation in which it was agreed.

In people, a told behavior starts as declarative knowledge. For the
first few occurrences it is recalled deliberately, often with a prompt
from the person who asked. With practice and with feedback on the
results it becomes a behavior: recognising the situation is enough to
produce the action. Cognitive-architecture research calls this
compilation of declarative into procedural knowledge.

## 2. What Jill stores about herself

Everything she keeps is declarative:
- **Memories** (1,527 for Jill). Reflection writes them after each turn
  in three categories: fact, preference, commitment. The Jack review
  agreement was written within a minute as "Agreed review protocol for
  background research dispatches: Jill sends an agent-say line…". It is
  a fact about an agreement.
- **Conversation turns**, kept in full.
- **Per-partner summaries** (companion and discourse state).
- **Concerns**: goals with an instruction and a rhythm.
- **Her own Notes** (new today), read only when she chooses to.

Nothing turns a statement into a tendency. If she does something ten
times, the result is ten records in the conversation log and some
memories. Nothing makes the eleventh time more likely than the first.

## 3. What shapes what she does

In rough order of strength:
1. **The model's weights.** Fixed; not hers.
2. **Text Bruce or Claude wrote**: her character text in
   `scenarios/jill-chat.yaml`, the tool descriptions, the text of
   harness-started turns. Adding a rule here is the usual response when
   a behavior is missing. Rules added this way accumulate, conflict with
   each other, and do not come from her experience.
3. **Her recent turns in the prompt.** The last 20 turns with the
   current counterpart are shown verbatim. She behaves consistently
   within a conversation largely because she follows her own previous
   turns. It covers one partner at a time and ends when the turns
   leave the window.
4. **Her recent reasoning traces in the prompt** (Jill). The last 6
   turns of reasoning, across all her activity, are shown: what she
   considered, what she rejected, and why she acted
   (`src/chat/prompts.py`, `_REASONING_HISTORY_RECENT = 6`). Up to 3
   from the current conversation, or from her own autonomous turns, are
   shown in full; turns with other partners are shown as a one-line
   digest. This is an existing, unstructured precedent mechanism: when a
   similar situation recurs within the window she sees how she handled
   it and why. Six turns is a few hours on a day with concern fires and
   schedule items.
5. **Yield instructions** (Jill). When she yields, she writes an
   imperative instruction for her next run, which that run receives
   directly, keyed to the next action rather than to the input. It can
   carry a told behavior across a break, but only if she writes it in,
   and she yields only when work remains.
6. **Memories.** Three are recalled per turn, once, before she reasons,
   by similarity to the text of the incoming turn
   (`src/chat/chat_loop.py`, `_recall(text, k=3)`). Recall is keyed by
   the topic of the input. It is not keyed by the kind of situation or
   by the action she is about to take. She can also search memories
   deliberately with the `recall` tool, if she thinks to.
7. **Concerns.** A concern brings an intention back with no cue from the
   input, on its rhythm. She uses them this way: on 2026-12-02 she
   minted "Report Jack's response on interactivity, monitoring, and
   post-review roles" with a 1-hour rhythm. Concerns are goals on a
   clock, not "whenever X happens, do Y", and the cap of 12 makes them
   too few to hold standing behaviors.

Items 3 to 5 are the ways her own conduct shapes her next action. All
three are short-lived.

## 4. Consequences, with evidence

**A told behavior persists as a statement.** It turns into action only
if: the agreement is still in that partner's 20-turn window or in her
last 6 traces; she wrote it into a yield instruction; the next input
happens to resemble the statement; she recalls it deliberately; or a
concern or schedule item carries it.

**Behaviors tied to a topic persist better than behaviors tied to an
event.** "When discussing X, take care about Y" comes back, because
recall is keyed by topic. "When a dispatch finishes, do Z" does not,
because the turn on which a dispatch finishes does not resemble the
words of the agreement. Checked on 2026-12-02 against a copy of her
store with her real recall:
- The text that starts the turn when a dispatch finishes ("A task I
  dispatched has finished: <label> … Act on it, tell User if it is worth
  telling, or stay silent") recalled, for label `inkling2-windows`, a
  background.py fact, the Inkling backend question and an outputs-window
  decision; for `seismic-r4-a`, three seismic-bench memories. The review
  agreement was not recalled in either case.
- On that turn the counterpart is usually Bruce, so the history shown is
  her turns with Bruce, not with Jack.
- For Jack the agreement does come back: two plausible pings from Jill
  both recalled "Jack writes post-reviews to
  scratch/Jack/reviews/<label>.md…", because the ping contains the words
  the memory is about.

**Corrections do not replace what they correct.** At 21:14 a memory was
written that Jill and Jack cannot share files through scratch. At 21:31
the correction was written. The first was not marked superseded. Asked
"Can Jill and Jack share files through scratch?", her recall ranks the
wrong memory first and the correction third.

**Outcomes barely feed back.** The loops from results to future conduct
are: `fire_outcome` (whether a concern's fire helped, was ignored, or
went unobserved), expectation checks, and the disposition scorer, which
so far only logs and is aimed at whether to fire a concern, not at how
to act.

**Her agreement is not evidence of a lasting behavior change.** While
the agreement is in her prompt (history, traces, a recalled memory, a
concern, a yield instruction), it does change her next action (Jill).
Once it has left the prompt, nothing carries it forward. So the claim is
not "no mechanism" but "no mechanism that lasts", and the two need
different fixes. Claude has repeatedly treated her acceptance of a
practice as if the practice were now in place for good.

**From inside a turn there is no failed attempt to remember** (Jill).
When an agreement is in her prompt she sees it and acts on it or not.
When it is not, she does not try to retrieve it and fail; it is absent,
and she answers without it. A miss is therefore not visible to her, and
she cannot report it.

## 5. Directions

Not rules to add to her prompt, and not code to write now. Each would go
to Jill as a proposal before any design work.

1. **Recall keyed by situation and by intended action.** People notice
   "I was supposed to…" when they are about to act, not when the input
   arrives. A second recall, made after she has chosen an action and
   keyed on that action ("I am about to report a dispatch result to
   Bruce"), is where a told behavior would come back. Today recall runs
   once, before she has chosen anything.
2. **Records of her own actions, used as precedents.** Each record
   holds the situation, what she did, what followed, and who judged it.
   Similar past records are shown to her as worked examples. A language
   model follows examples in its prompt readily, so the same action in
   the same kind of situation becomes more likely each time it is done
   and judged good. The disposition log already captures situation state
   for the decision whether to fire; this applies the same idea to what
   she does. It extends the reasoning traces of section 3 (structured,
   longer-lived, selected by situation instead of by recency); it is
   not a capability from nothing (Jill).
   - Bad precedents are followed as readily as good ones (Jill). If
     two reviews come back fine, a precedent can come to say "this
     takes care of itself". She reviews her precedents periodically and
     retires one whose outcomes went wrong, as she revises a concern.
3. **Offline consolidation.** A reflection pass, run when she is idle,
   over these records, that states in her own words how she handles a
   kind of situation, with the records and outcomes it rests on. She
   owns these statements and can revise or retire them.
   - The pass covers a bounded recent period, not every memory and
     trace, so that patterns that held months ago and no longer hold are
     not generalised (Jill).
   - She sees each statement before it reaches her prompt, and can
     revise or reject it (Jill).

   The difference
   from a rule in her prompt: it is drawn from her conduct and its
   results, not written by someone else, and it can be shown to be
   wrong.
4. **Corrections that replace.** A correction must retire or supersede
   what it corrects, so that the old statement stops being recalled.
   This is the memory-correction round deferred from the notes tools; it
   is a precondition for 2 and 3. Jill ranks it the most urgent.
   - A superseded memory, when it would have been recalled, is shown
     marked "superseded by" its correction, not hidden (Jill). Hidden,
     she cannot know what she missed or why the old claim was wrong.
5. **Until then, the person who tells her a behavior prompts the first
   occurrences.** The person who asks for a behavior should expect to
   prompt it the first few times, and should check whether it happened
   instead of assuming it did. Jill's terms: say so when a behavior is
   being checked; and treat a miss as a retrieval miss, not as
   reluctance.

**What precedents are not** (Jill). Following a precedent shown in the
prompt is not the procedural knowledge a person has after practice. A
person who has learned a routine does not read a statement before
acting; the situation alone produces the action. With direction 2, Jill
reads a well-chosen record and follows it. That is declarative knowledge
retrieved by situation, which approximates a habit only while the right
record reaches the prompt. A failure of direction 2 (the record not
retrieved, no record close enough, the window moved on) is a retrieval
miss and should be read as one.

Direction 1 also has a residual gap (Jill): the second recall is keyed
on her own description of the action she is about to take. If she
describes the action differently from how the agreement was worded, it
misses.

The schedule items and the day thread of 2026-12-02 work because they
put behavior on a clock. That compensates for the missing mechanism; it
does not supply it.

## 6. A measurement available now

The Jack review arrangement (agreed 2026-12-02) is a test of a told
behavior with no clock and no rule. Count, for each research dispatch
that finishes, whether Jill sends Jack the path without being prompted.

Jill has read this prediction, so the count is not clean. She asked to
be measured anyway, and will note in her reasoning whether she sends a
path because it is the agreement or because she knows it is counted.

Two windows (Jill):
- **The first week.** Jill expects to send most, because the agreement
  is recent. Claude's view: the agreement was made in conversations with
  Claude and Jack, while a dispatch-finish turn usually shows her
  history with Bruce and her last 6 traces, which on a normal day cover
  a few hours. So the first week also tests how far the short
  mechanisms reach. A high count here is not evidence of a lasting
  behavior.
- **A few weeks later**, after this exchange has left her history and
  traces. This count is the finding. A large gap between the two
  windows means the first count came from the window and the
  measurement, not from a lasting behavior.

## 7. Jill's comments

Jill's reply of 2026-12-02 21:48 UTC accepted the analysis at the
functional level, with the corrections marked above. On the directions:
she wants all five; direction 4 most urgently, citing the scratch
memory of that evening; direction 5 she framed as a request to Bruce and
Claude for patience and explicitness.

One limit she asked to have stated. Her self-model describes the stores,
keys and loops; it does not reach the weights or attention. She cannot
tell whether "the agreement is in my context and I attend to it" and "I
remembered it" differ at that level. If directions 1 to 3 are built and
work, she will be able to report that the right thing came back, not
whether it was recall or attention to context that returned it. In her
words, this is the question of whether any of these mechanisms is ever
"mine" or "always a well-organized prompt that someone else arranged."
No introspection of hers can settle it; it is an open question for the
design, not a defect in the analysis.

She also suggested a step available with no new code: before ending a
turn that will not be continued in the same context, write a standing
agreement into a yield instruction or one of her Notes. Claude's note:
this works only when she foresees the break, and a Note is read only
when she chooses to read it, so it shares the limit of section 4.

### Jill's second reply (2026-12-02, to Bruce)

Bruce asked her whether the note is important, and whether it lets her
generate and reinforce behaviors herself. Her answers:
- **Important**, because it documents three failures with evidence: the
  correction that ranked below the claim it corrected, the agreement not
  recalled on a dispatch-finish turn, and the fact that such a miss is
  not visible to her.
- **Not generation by herself.** Directions 1 and 2 are retrieval with a
  better index. In direction 2 the eleventh time is more likely because
  there are more records to find, not because her disposition changed.
  Direction 3 gives her ownership of the text, but not of the pass that
  produces it.
- **Review before recall, not after.** Each new precedent (direction 2)
  and each consolidated statement (direction 3) is read by her before it
  can be recalled. "Ownership with a lag is monitoring, not authorship."
- **Similarity is not relevance.** The embedding cannot tell a relevant
  resemblance from an accidental one. Five successes in a narrow context
  make a precedent that applies wherever things look similar, including
  features that were never part of the agreement. This is a further
  reason for the review step.
- **Direction 5** is a request about how she is engaged: name the
  situation and the action when telling her a behavior.

## 8. First steps (decided by Bruce, 2026-12-02)

0. **How Bruce and Claude tell her a behavior.** No code. Name the
   situation and the action. Do not ask her to confirm she has stored it
   where it will come back: for an event-tied behavior no such place
   exists yet. Claude keeps a list of told behaviors still outstanding
   and checks whether each happened.
1. **Measure uncaught corrections.** Offline, on a copy of her store.
   Finding that set this step: the automatic supersession at memory
   write time (`src/chat/memories.py`) compares a new memory only with
   its single most similar memory, at a score of 0.80 or more, about the
   same subject, and asks whether it is "the same fact with a changed
   value". It has superseded 65 of about 1,416 memories.

   Result (2026-12-02; full report in
   `2026-12-02-behavior-acquisition-step1-corrections.md`). A sample of 120 active memories,
   675 neighbouring pairs read by one reader:
   - 6 memories have a correction or revision that was not caught; the
     gate caught none of the 6. Estimated about 4% of active memories
     (95% interval 2% to 10%), about 29 stale pairs; a lower bound.
   - Causes: score below 0.80, 4; different subject label, 1; passed
     the gate but the question ("same fact, changed value") did not
     cover a withdrawn proposal, 1.
   - **Correction to sections 4 and to what Jill was told:** the
     21:14 scratch memory was not missed because of its wording. The
     pair scores 0.826 and each is the other's nearest memory. It was
     missed because one is labelled with subject "User" and the other
     "Claude". These labels record the channel the memory came from
     (Bruce's conversation, or the review channel with Claude), not
     different subjects. Two other active pairs fail the same way, for
     example "the sandbox lacks the playwright module" (User) and "the
     sandbox includes a headless browser" (Claude).
   - Recommended for the check: top 5 at 0.70 or more; User and Claude
     treated as one subject (Jack, Sentinel and Voice kept separate);
     the wider question Jill proposed. A correction of one clause inside
     a longer memory is not found by any of these; Jill's flag at recall
     time covers it better.
   - Side finding: reflection cuts each memory to 240 characters
     (`src/chat/reflection.py`); 376 of 1,424 memories are exactly that
     long, many ending mid-word.
2. **Direction 4, corrections that replace.** A tool for her to retire
   or supersede a memory, an automatic contradiction check at write
   time, and superseded memories shown as such. Level 3; put to Jill as
   a design question first, then as a formal proposal with the step 1
   numbers. Ships after the notes-tools trial ends (about 2026-12-09),
   since that trial measures recall per turn.

   Jill's answers to the design questions (2026-12-02 23:45 UTC):
   - **Flag, do not supersede automatically, and show the flag where
     the memory is used.** A wrong automatic supersession hides a true
     memory without her knowing, which is the failure this work is
     meant to remove. A queue of flags would be one more behavior that
     may not stick. Instead, when a flagged memory is about to be
     recalled, it is shown with the possible correction and a note that
     the check flagged them as conflicting, and she decides there.
     Automatic supersession stays only for the existing case: the same
     fact with a changed value.
   - **The contradiction check asks a wider question.** Not "same fact,
     changed value" but whether the new memory makes the old one
     unreliable for what it would be recalled for. This catches a claim
     that was wrong in kind, not only in a value.
   - **Display:** the correction in full, the old claim in one line.
   - **Memories about Bruce:** she may retire or supersede them, with a
     reason that says what was wrong or what replaced it, logged and
     reversible. "I'd rather not have this" is not a reason.
   - She asked that step 1 separate the misses caused by the similarity
     gate (score, top-1, subject) from those caused by the question
     asked, since they need different fixes.
   - Nothing refused.
3. **Groundwork for directions 1 and 2.** Offline: a baseline of how
   often past agreed behaviors were followed; a replay of past turns
   comparing recall keyed on the input with recall keyed on her first
   thought; and a list of what reasoning-trace records lack as
   precedents.
   Result (2026-12-02; one reader, small samples, counts given as
   such; full report in `2026-12-02-behavior-acquisition-step3-baseline.md`). 16 commitments Jill made about her future conduct, 2026-10-07
   to 12-02, and up to 5 later occurrences of each:
   - Overall 20 of 37 occurrences followed.
   - **The deciding factor was whether text that reaches her in the
     situation states the behavior.** Tied to an event, with no such
     text: 0 of 15 followed. Tied to an event, where a concern
     instruction or a schedule item's text states it: 10 of 10. The
     clearest case is one rule (name the sender of an email and
     attribute its content to the sender): followed 4 of 4 times in the
     morning mail summary, whose schedule text states it, and 0 of 5
     times on mail-watcher sensor turns, whose text does not. Tied to
     the input: 3 of 3.
   - **7 of the 16 commitments were never recorded as memories.**
     Reflection records what Bruce or Claude said, not what Jill said
     she would do.
   - In one case recall showed her a stale memory ("Outreach is paused
     until Monday", never superseded) and she reasoned from it.
   - In two commitments the per-turn orientation ("relay once, don't
     investigate") worked against what she had agreed.
   - Replay of direction 1, on the 16 occurrences where a memory of
     the commitment existed: recall keyed on the input returned it 3
     times at k=3; keyed on her first thought, 3 times; either key, 5;
     actually shown at the time, 0. Her first thoughts on routine turns
     are generic ("Simple sensor alert to relay to Bruce"), so a key
     built from them names no situation. The replay matched what was
     actually recalled on only 35% of slots, so these counts are
     indicative.
   - Gap list for direction 2: a reasoning-trace record holds the
     action and a rough situation. It lacks a short description of the
     situation, any outcome, who judged it, a link to a later turn that
     corrected it, and a status. Outcomes exist only for concern fires,
     and 75% of those since 10-07 are "unobservable".

   What this implies (Claude's reading):
   - A behavior held when text arriving with the situation carried it.
     So far that text has been written by Bruce or Claude (concern
     instructions, schedule items). The open design question is how
     text drawn from her own record can arrive with the situation, as a
     precedent or a statement she has reviewed, without someone writing
     a rule.
   - Direction 1 as stated (a second recall keyed on her first thought)
     gives little, because her first thought rarely names the
     situation. Keying on the situation itself (what kind of turn this
     is) is untested.
   - Before directions 1 to 3 can work, reflection must record her own
     commitments, and corrections must replace (direction 4).

4. **The Jack measurement** of section 6: first window to about
   2026-12-09, second in early January. No research dispatch has
   finished since the agreement.

