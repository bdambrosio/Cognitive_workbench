# concern-effect (research project assignment, draft for approval)

Hours: 8. Not started. Written for the `research-project` tool's fields.

## Question

A conversational assistant keeps a short list of "concerns": things it means to keep watching. The list is in its prompt whenever it replies. How often, and under what conditions, does a concern lead it to a materially different reply, because the concern alerted it to something it would otherwise not have noticed?

A reply counts only if all three hold:

1. **Different in substance.** It contains a fact, warning, question, recommendation or action that the other reply lacks. Different wording does not count.
2. **Because of the concern.** The difference appears repeatedly with the concern and rarely or never without it.
3. **Not available otherwise.** Nothing else in the prompt had already pointed it out.

Record separately whether the changed reply is better or worse for the user. A concern can also distract.

## What the answer is for

The person will decide whether this test is good enough to run on the assistant's real conversations. That later test, which is not part of this project, will decide whether the concern system is kept, tuned or simplified.

## What answer would change that decision

The test goes no further if either of these is true:

- It cannot tell cases where the concern should matter from cases where it should not.
- Its result depends mainly on how the cases were invented.

The later test will act on these rates: below 1 reply in 50, simplify; above 1 in 10 and mostly better, keep. So also report how many real replies would be needed to tell 1 in 50 from 1 in 10, given the variation you measure.

## What would make this work pointless

Check these first:

- Replies to the same prompt vary so much that the effect of a concern cannot be seen with ten or fewer replies to each version.
- The concern only helps when it states the answer outright. Then the test shows that the model can read its prompt, and nothing about noticing.

## What counts as done

**Step 1, then stop.** Write ten invented cases and test them as described below. Then use `ask-person` to report: the ten cases, the results, what surprised you, and whether step 2 is worth doing. Do not begin step 2 without an answer.

**Step 2.** Write at least 30 further cases by a rule fixed beforehand. Vary subject, length of conversation, and how plainly the concern points to the thing to be noticed. Test whether the step 1 result holds, and whether it changes with the way the cases were made.

The work is done when there is:

- a report that answers the question, with the variation between repeated replies stated;
- the cases, prompts and scoring scripts in `workspace/`, with a README that lets another person repeat the test;
- a list of what must change before the test is used on real conversations.

## Background and data

**Everything is invented.** Use no real conversations and ask for none. Do not base a case on a real private person.

**This is an isolated experiment.** Work only in the project's own folder. Do not propose or prepare changes to the assistant's code.

**How the assistant sees its concerns.** The code is public. Read these two functions in https://raw.githubusercontent.com/bdambrosio/Cognitive_workbench/8fc1b916/src/chat/prompts.py and copy their format: `_render_agent_concerns_block` and `_render_pending_fires_block`. In an ordinary reply, a concern can appear in two ways:

- **As a line in a list.** Up to five concerns are shown, each with its text and the first 120 characters of its instruction. Notes kept under a concern are not shown.
- **As a report of recent work.** If the assistant recently acted on a concern and said something, a short digest of it is shown once.

**Four versions of each case**, identical except for the concern:

| Version | Contains |
|---|---|
| A | four unrelated concerns |
| B | the same four, and one unrelated concern of about the same length as the one in C |
| C | the same four, and the concern being tested |
| D | as C, with a digest of recent work on it |

A against B shows what a longer list does. B against C is the main comparison. C against D shows what recent work adds.

**The first ten cases:** four where the concern should matter, three where it is on the same subject but should not matter, and three where it points the wrong way. The conversation must hold the detail to be noticed, but must not draw attention to it. The concern must not state the answer.

**Fix the scoring first.** Before any reply is generated, write down for each case what a reply that noticed would contain. Score each reply on its own with a separate `ask-model` call that is not told which version it came from. Read at least 20 replies yourself and report how often you agree with the scores. In a second pass, look for changes in substance that you did not predict.

**Making replies.** `ask-model` uses the same model as the assistant. It answers each file once, so make a copy of the file for each repeat. Use five replies for each version in step 1, which is 200 replies.

**Limits.** This tests a single reply from a shortened prompt. The real assistant also searches its memory, uses tools and takes several steps. Say in the report what that leaves open.
