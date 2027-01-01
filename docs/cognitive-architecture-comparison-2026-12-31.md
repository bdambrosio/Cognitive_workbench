# Cognitive Workbench in the landscape of agent architectures

**Architectural review · 31 December 2026**

**Scope.** Jill, Hogsworth, the research working group, and the common core.
This review describes the working tree at `570ac69e`, including work in progress
that was outside that commit. The links to local code are reading aids for that
snapshot. The code will move as the migration proceeds.

**Why the core exists.** At the time of this review, `src/core/` is two days old.
Several subprojects had begun to diverge in their own forks of the agent
codebase. The core project brings those implementations back together. Much of
the cognitive machinery discussed here predates the extraction. Its maturity
and the maturity of the shared implementation are separate questions.

## Overall judgment

I would put Cognitive Workbench (CW) in the category of an independent
research-grade cognitive architecture, with an unusually broad conception of
what an agent is and considerably less experimental validation than its
architecture warrants.

There are dimensions on which I think CW is ahead of sophisticated commercial
systems. There are others where comparatively simple open-source projects have
solved important problems better. The closest intellectual comparisons are
with academic cognitive architectures and emerging research on persistent,
proactive agents.

**My strongest recommendation is to stabilize the common core, establish
strong simpler baselines, and hold off on adding much more cognitive machinery
until the existing mechanisms have been tested.** Bringing the forks back
together creates an unusually good opportunity to do that. A single mechanism
can now be studied in three very different settings.

This is an architectural judgment based on the implementation, project records,
public repositories, technical documentation and research papers. I did not
run comparative benchmarks. External results below are those reported by their
authors. Proposed experiments are identified separately.

### Reading guide

- [Where CW stands](#where-cw-stands)
- [What organizes the architecture](#what-organizes-the-architecture)
- [Independent and open-source projects](#independent-and-open-source-projects)
- [Commercial frameworks](#commercial-frameworks)
- [Academic cognitive architectures](#academic-cognitive-architectures)
- [Frontier swarms](#frontier-swarms)
- [Five strengths worth preserving](#five-strengths-worth-preserving)
- [Where the architecture is less sophisticated than it appears](#where-the-architecture-is-less-sophisticated-than-it-appears)
- [When persistent individuals might make a worse team](#when-persistent-individuals-might-make-a-worse-team)
- [Five experiments worth running](#five-experiments-worth-running)
- [What would count as a significant result](#what-would-count-as-a-significant-result)

## Where CW stands

These are qualitative ratings of how extensively the architectures address
each problem. A high rating for autonomous motivation, for example, means
substantial machinery is devoted to deciding what to pursue. Its effectiveness
is a separate empirical question.

The categories overlap. Letta is commercial and open source. Some independent
projects rival commercial engineering. Frontier systems vary enormously, and
their internal details are only partially public. The first column represents
the smaller, hobbyist-accessible projects discussed below.

| Dimension | Hobbyist projects | Commercial frameworks | Leading academic systems | Frontier swarms | CW |
|---|---|---|---|---|---|
| Persistent individual identity | Low–medium | High | High | Variable | **Very high** |
| Memory architecture | Medium | Very high | Very high | High | **High–very high** |
| Autonomous motivation | Low | Low–medium | High | Variable | **Very high** |
| Management of attention | Low | Medium | High | High | **Very high** |
| Modeling other individuals | Low–medium | Medium | Very high | Variable | **High** |
| Social continuity | Medium | Medium | Very high | Low–medium | **High** |
| Explicit world modeling | Medium | Variable | Very high | Variable | Medium–high |
| Planning and decomposition | Low–medium | High | High | Very high | Medium |
| Learning from experience | Low | Medium–high | Very high | Very high | Medium |
| Collective problem solving | Low–medium | High | High | Very high | Medium, emerging |
| Execution reliability | Low–medium | Very high | Variable | High | Medium–low |
| Experimental validation | Low | Medium–high | Very high | High | Medium–low |
| Cognitive integration | Low | Medium | High | Variable | **Very high** |

The last row is where I think CW has its strongest claim. By *cognitive
integration* I mean the degree to which perception, memory, attention,
motivation, relationships and action influence one another in the same
individual over time.

## What organizes the architecture

A common pattern in contemporary multi-agent systems is to organize the work
around an objective.

```text
                    Objective
                        |
                     Planner
                        |
                 Task allocation
                 /      |      \
              Agent   Agent   Agent
                 \      |      /
                  Verification
                        |
                      Result
```

Even when the agents have memory, personalities and extensive tools, the
objective provides the organizing principle. CW also models what happens to
the individual between objectives.

```text
                     Environment
                          |
                      Perception
                          |
             +------- Orientation --------+
             |            |               |
          Memory      Concerns     Models of others
             |            |               |
             +------ Deliberation --------+
                          |
                    Act or abstain
                          |
                      Experience
                          |
                Reflection and revision
                          |
                 Continued existence
```

These are conceptual sketches. The second loop can run for a person at a
school, a researcher participating in an organization, or an assistant in a
long relationship with a human.

A conventional multi-agent framework asks, *How do we organize intelligence
to accomplish this objective?*

CW also asks, *Given everything that has happened to this individual, what
should it attend to, what should it do next, and what kind of individual is it
becoming?*

The working group is particularly interesting because it attempts to bring
these two research questions together.

## Independent and open-source projects

### Smallville implementations and AI Town

[Smallville Lite](https://github.com/kobowood1/smallville-lite) is a small
implementation of Stanford's Generative Agents. [AI Town](https://github.com/a16z-infra/ai-town)
is an a16z-sponsored open-source starter kit. Between them, they illustrate
how much is already accessible to a small project. Agents can maintain memory
streams, retrieve by importance, relevance and recency, reflect, plan a day,
initiate conversations, move through a shared space and form opinions about
other characters.

There is considerable overlap with Hogsworth. CW goes appreciably further in
the mechanisms for maintaining an individual over time.

| Capability | Typical Smallville-style implementation | CW |
|---|---|---|
| Remembering an event | Memory stream | Several forms of retained state |
| Revising a belief | Usually another memory | Revision, supersession and contradiction handling |
| Maintaining an intention | Schedule or plan | Concern with activation, evidence, service and continuation |
| Understanding another person | Retrieved memories and opinion | Persistent individual model, agreements and interaction history |
| Deciding whether to act | Current plan and circumstances | Activation dynamics and deliberative triage |
| Interrupted work | Replanning | Work in progress and successor concerns |
| Evaluating prior interventions | Uncommon | Expectation and outcome machinery, especially in Jill |
| Extending capabilities | Developer intervention | Jill can author tools subject to human review |

I would place CW comfortably ahead of these examples in individual cognitive
sophistication. [AI Town's simulation architecture](https://github.com/a16z-infra/ai-town/blob/main/ARCHITECTURE.md)
has a more disciplined treatment of authoritative game state and asynchronous
operations. It explicitly limits an agent to one such operation at a time.
That is worth studying in light of the ordering problems in CW's background
updates. A simpler cognitive agent can inhabit a better-engineered world.

### Persistent assistants and agent organizations

The comparison gets more demanding with [Hermes Agent](https://hermes-agent.nousresearch.com/),
[OpenClaw](https://docs.openclaw.ai/concepts/multi-agent),
[Gas Town](https://github.com/gastownhall/gastown) and
[Paperclip](https://github.com/paperclipai/paperclip). These projects address
persistent personal agents, skill acquisition, delegation, agent identity,
organizational structure, budgets and coordination.

Paperclip is particularly relevant to the working group. It treats reporting
relationships, persistent assignments, goals, budgets, permissions and human
oversight as explicit parts of an agent organization.

I would put Paperclip ahead in organizational infrastructure and CW ahead in
the psychological architecture of the individual members. An organization of
persistent individuals with their own histories, judgments and priorities
could behave quite differently from a collection of independently configured
workers. Whether it behaves *better* is an open question.

## Commercial frameworks

### Letta

[Letta](https://docs.letta.com/concepts/stateful-agents) is the commercial
project I would study most closely. Its origins in MemGPT are directly
relevant. It treats the context window as a scarce resource and gives agents
mechanisms for managing their own longer-term state.

More recent work in Letta Code includes [Git-backed context repositories](https://www.letta.com/blog/context-repositories/)
for versioned memory and concurrent editing, [background memory consolidation](https://docs.letta.com/configuration/memory)
by separate agents, and [scheduled activity](https://docs.letta.com/configuration/schedules).

I would put Letta ahead in memory infrastructure, inspectability, versioning,
recovery, concurrent modification, separation of behavior from persistence,
and deployment.

CW has a more developed account of **what remembered information means to the
ongoing life of the agent**. A memory may concern an interest the agent
attributes to the user, an independent obligation, an agreement with a
particular person, a belief now in doubt, an expectation to check, interrupted
work, or a reason to initiate or refrain from an interaction.

Consider the difference between remembering that Bruce is interested in a
topic and maintaining an independent responsibility to monitor that topic
while recognizing that his interest may have faded. CW gives those two states
different temporal behavior. That is a sophisticated design decision.

Letta's memory engineering and CW's account of ongoing responsibilities and
attention would make an interesting combination.

### LangChain, LangGraph and Deep Agents

[Deep Agents](https://docs.langchain.com/oss/python/deepagents/overview)
provides planning, filesystems, skills, subagents and long-term memory.
[LangGraph](https://docs.langchain.com/oss/python/langgraph/persistence)
provides execution machinery including checkpoints, recovery, persistent
state and replay.

A capable LangGraph team could implement much of CW, given a great many
additional decisions about cognition. Conversely, CW would require
considerable engineering to reproduce LangGraph's behavior under interruption,
restart, partial execution failure and concurrent state modification.

| Area | Where I see the stronger architecture |
|---|---|
| General execution and durable workflows | LangGraph |
| Task delegation | Deep Agents |
| Long-term memory infrastructure | Letta |
| Autonomous attention | CW |
| Persistent interpersonal relationships | CW |
| Explicit motivational dynamics | CW |
| Integration of individual and social cognition | CW |
| Operational maturity | Commercial frameworks |

I would resist rewriting CW on one of these frameworks solely on grounds of
maturity. Much of the interesting work lies above the level at which they
operate. Their execution and persistence machinery deserves close study.

## Academic cognitive architectures

### Beliefs, desires and intentions

CW has an interesting relationship with the older tradition of
Belief–Desire–Intention (BDI) architectures, exemplified by
[Jason and AgentSpeak](https://jason-lang.github.io/).

| Classical concept | Approximate CW counterpart |
|---|---|
| Beliefs | Memories, claims and retained interpretations |
| Desires | Concerns, interests and personal motivations |
| Intentions | Active concerns with instructions and work in progress |
| Deliberation | Orientation and triage |
| Means–ends reasoning | ReAct loop |
| Reconsideration | Evidence bumps, revision and retirement |
| Social commitments | Agreements, calendar entries and board proposals |

The correspondences are approximate. CW has considerably looser semantics.
The classical tradition spent a great deal of effort on questions that are
becoming relevant again.

- When should an agent reconsider an intention?
- When should it persist despite contrary evidence?
- How should it resolve competing intentions?
- What makes an intention no longer applicable?
- When is a commitment to another individual discharged?

Concerns provide an empirically approachable implementation of several of
these ideas. An LLM supplies greater semantic flexibility than early BDI
systems enjoyed. The corresponding cost is difficulty specifying what the
system will actually do.

One reason to study BDI today is the discipline it brings to distinguishing
wanting something, deciding to pursue it, committing to it, and successfully
accomplishing it. CW currently blurs some of those distinctions.

### CoALA

[Cognitive Architectures for Language Agents](https://arxiv.org/abs/2309.02427)
by Sumers, Yao, Narasimhan and Griffiths organizes language agents around
modular memory, internal and external actions, and decision-making procedures.

CW is an extensive concrete example of that general conception. It has
working context, episodic records, semantic memories, procedural knowledge
through tools and skills, actions that modify cognitive state, actions that
modify the environment, deliberation, reflection and persistent interests.

One especially interesting feature is the substantial machinery for deciding
**when deliberation should begin**. That question receives surprisingly
little attention in many agent architectures.

### Stanford Generative Agents

[Park et al.](https://arxiv.org/abs/2304.03442) demonstrated that a
population of agents with memories, reflection, planning and spatial
interaction could generate believable emergent social behavior. They also
removed components in controlled experiments to see which contributed to
believability.

I think CW has a richer design for maintaining unresolved matters over time,
revising earlier beliefs, distinguishing different people's accounts, managing
prospective commitments and deciding whether an intervention is appropriate.

Stanford provided stronger evidence that its architectural choices made a
difference. CW needs its equivalent experiments.

### DeepMind Concordia

[Concordia](https://github.com/google-deepmind/concordia) is arguably the
most important architectural comparison for Hogsworth. It offers composable
agent components, memory, social simulation and a game master that resolves
the consequences of agents' proposed actions. The similarities with Places
are substantial.

I particularly like the [four rules for the shared world](places.md).
Individuals have access to what they can perceive and depend on their own
memories for the past. This permits genuine differences in information,
mistaken beliefs, forgotten events, different interpretations of shared
experiences, persistent disagreements and social repair.

Concordia is ahead in composability and experimental flexibility. It makes
it relatively easy to test different theories of what a person might be.
CW makes many of those choices already and offers a more concrete, integrated
conception of an enduring individual.

### Desire-driven autonomy

[Simulating Human-like Daily Activities with Desire-driven Autonomy](https://arxiv.org/abs/2412.06435)
describes a system in which changing needs motivate agents to generate,
evaluate and select activities. It addresses a question central to
[Your Agent Needs to Care](what-agents-care-about.md).

D2A has a more explicit model of needs and the value of alternative activities.
CW has a more extensive treatment of continuing concerns, service, evidence,
interruption and resumption.

- D2A asks what would improve the individual's current condition.
- CW asks what has become sufficiently important to deserve the individual's attention.

A mature cognitive architecture might eventually want both.

### Prospective memory

The November 2026 paper [Prospective Memory for Proactive LLM Agents](https://arxiv.org/abs/2611.05731)
comes particularly close to CW's concern system. It separates maintaining a
future intention from deciding whether present circumstances warrant acting
on it. It tracks supporting evidence, activation conditions, resolution and
feedback from completed episodes.

[ProPerAgent](https://arxiv.org/abs/2610.22671) reports a revealing result.
On its proactive assistance benchmark, a frontier model achieved 96% with
the correct evidence supplied at the correct moment. Performance fell to 38%
when the model had to choose the timing, and to 15% when it also had to
retrieve the evidence. The figures are specific to that experiment.

**Remembering something, recognizing its current significance, and deciding
to act on it are three different cognitive accomplishments.**

CW has machinery addressing all three. This research suggests that concerns
address a substantive contemporary problem. It also means that any novelty
claim would need careful positioning against the emerging literature.

### Larger social simulations

[Project Sid](https://arxiv.org/abs/2411.00114) uses the PIANO architecture
to study large populations in Minecraft, including specialization, collective
rules and cultural transmission.

[Agentopia](https://arxiv.org/abs/2606.07513) reports experiments with 100
agents over ten simulated years. It models needs, personal growth and
relationships, and uses simulated experience to train the underlying model.

These systems go further in population-level experimentation, behavioral
evaluation and, in Agentopia's case, learning from simulated life. Hogsworth's
potential distinction is the depth of interaction among a small number of
persistent individuals, including their histories with a human participant.
I would pursue that distinction deliberately. Population size is probably
one of the least interesting dimensions on which to compete.

## Frontier swarms

Much of the sophistication of frontier multi-agent systems resides in the
organization of computation. Public accounts reveal some important differences
even after setting scale aside.

### Anthropic's research agents

[Anthropic's multi-agent research system](https://www.anthropic.com/research/multi-agent-research-system)
uses a lead agent to investigate a question, decompose it, dispatch parallel
workers and synthesize their findings. Workers benefit from independent context
windows and separate investigations.

Anthropic reports that token consumption, model choice and tool use explain
much of the observed performance variation in its browsing evaluations. In
its measurements, multi-agent systems consumed about fifteen times as many
tokens as ordinary chat.

Additional agents provide more computation, independent exploration and
context capacity. How much of the benefit comes from collaboration itself
remains a separate question. CW models its participants in greater depth.
Anthropic has stronger evidence for its method of converting additional
computation into research results.

### Cursor and Anthropic's coding teams

[Cursor's experiments with hundreds of agents](https://cursor.com/blog/scaling-agents)
are particularly relevant. Initially, agents of equal standing inspected
shared state and chose their own work. Coordination and synchronization grew
expensive and unreliable. Agents gravitated toward manageable, low-risk work
while difficult problems went unowned. Cursor introduced planners and more
structured responsibilities.

[Anthropic's C compiler experiment](https://www.anthropic.com/engineering/building-c-compiler)
had success with relatively independent agents selecting work. It benefited
from objective tests, an existing compiler for comparison and ways to divide
failures into independent problems. When the team encountered a single tightly
coupled problem, agents repeatedly converged on the same bug and interfered
with one another.

CW's proposal-and-adviser design already addresses some of these problems.
The [working-group pilots of 30–31 December](proposals/2026-12-30-working-group-and-core.md#3-what-the-test-of-30-december-showed)
are interesting in this context.

- Different backgrounds appeared to reduce initial duplication in the first pilot.
- The board and adviser reduced duplication further.
- Members put their decomposition of the problem into a shared structure only
  after explicit instructions to do so.
- In one condition all six gravitated toward definitions, surveys or planning.
- Proposals expanded substantially through review.

The samples were very small. The pilots examined selection of proposals and
stopped before execution. They leave open whether the group can recognize
and take responsibility for difficult work. An energetic research organization
can remain apparently productive for weeks without resolving its central
uncertainty.

### Kimi's agent swarm

[Kimi K2.5's Parallel-Agent Reinforcement Learning](https://www.kimi.com/en/blog/kimi-k2-5)
trains an orchestrator to decompose problems and organize parallel computation.
Rewards incorporate successful outcomes and effective use of available agents.

CW's working group relies on designed institutional rules, prompts,
deliberation and the underlying model's existing abilities. Kimi learns
aspects of the coordination policy itself. Scale aside, that is a significant
technical distinction.

### Google's AI Co-Scientist

[Google DeepMind's Co-Scientist](https://deepmind.google/blog/co-scientist-a-multi-agent-ai-partner-to-accelerate-research/)
may be the most relevant frontier comparison for the working group's intended
activities. It treats research as a structured process of hypothesis generation,
criticism, ranking, debate and iterative improvement.

CW models the **social organization of researchers** more explicitly.
Co-Scientist models the **evolution and selection of scientific ideas** more
explicitly.

Jill's objection to requiring a single agreed decomposition of the research
problem strikes me as an excellent one. Maintaining competing accounts of the
problem is scientifically valuable, provided the group has a way to generate
evidence that discriminates between them.

## Five strengths worth preserving

### 1. The distinction between importance to the user and importance to the agent

This may be the most intellectually interesting individual design decision
in the project. The same silence can have two different meanings.

- He may no longer care about this.
- I have been neglecting something I undertook to do.

[Jill's model of a user's concern](../src/core/extensions/jill/user.py#L279)
loses strength as turns go by without reinforcement.
[An agent's untended concern](../src/core/concerns.py#L832) can grow in
activation as time passes.

This creates the possibility of initiative, judgment, restraint and legitimate
disagreement about what deserves attention. It also creates opportunities for
irritating persistence and mistaken assumptions. Those failures are worth
studying.

### 2. Concerns as a mechanism of prospective cognition

[Concerns](../src/core/concerns.py) combine time-dependent activation,
semantic sensitivity to evidence, reconsideration of deferred matters,
assessment of current circumstances, partial and full service, continuation
of unfinished work, revision, retirement and expectations that can be checked.

There is a cognitive hypothesis embodied in this implementation. Relatively
simple dynamics governing persistent matters of concern, coupled with
semantic deliberation, might produce useful autonomous behavior over long
periods. That hypothesis is worth testing seriously.

### 3. Private cognitive state in a shared public world

The world maintains an account of what happened. Each individual maintains
their own account of what it meant. The same event can lead to quite
different subsequent behavior in different individuals.

Giving everyone an omniscient history would remove much of the opportunity
to study forgetting, misunderstanding and recovery. Preserving these
possibilities is a strength.

### 4. Continuity of the individual across different types of life

The [common-core project](proposals/2026-12-30-working-group-and-core.md#6-the-common-core)
proposes that an assistant in a relationship with a human, an individual
living among others, and a researcher working in an organization can share
the same underlying cognitive machinery.

The environment, available actions, responsibilities and social circumstances
differ. Many mechanisms of attention, memory, deliberation and reflection
remain common. A mechanism that helps a researcher remember an unresolved
objection might also help Jill remember an undertaking to Bruce or a
Hogsworth character remember a difficult conversation.

This proposition is still being implemented. At review time the
[working-group launcher](../src/working_group.py#L59) imports the new core.
The [ordinary launcher](../src/launcher.py#L713) still selects the earlier
Jill and person implementations. The extraction gives the three subprojects
a way to test the same cognitive hypothesis independently as migration
proceeds.

### 5. Social relationships as persistent cognitive objects

[Company](../src/core/company.py) maintains evolving views of other
participants, agreements and private exchanges. A relationship has the
opportunity to acquire a history that changes subsequent behavior.

After extended interaction, do the agents become better at predicting what
a particular individual will understand, knowing when to ask for clarification,
recognizing that an apparent agreement was never reached, anticipating
objections, choosing whom to approach, or repairing a misunderstanding?

That would be a much more meaningful demonstration of social intelligence
than convincing dialogue alone.

## Where the architecture is less sophisticated than it appears

### Representing a cognitive process and implementing one

An LLM can produce a convincing description of a psychological state with
very little underlying mechanism.

The [Hogsworth orientation process](../src/core/extensions/hogsworth.py#L38)
generates an account of bodily condition, inclinations and circumstances,
informed by earlier accounts and unnoticed aspects of the character. This
can influence behavior. A stronger form of embodiment would allow accumulated
exertion to change available actions, attentional capacity or subsequent
needs independently of what the character says about feeling tired.

The same issue arises with emotional state, self-understanding, confidence,
trust, motivation and reflection. My criterion would be this question.

> If the agent's description of this state were removed, what independent
> consequences of the state would remain?

Concerns pass this test quite well. Activation and service have operational
consequences independently of how the agent describes them. Some of the
social and psychological machinery passes it less convincingly.

I would classify CW as having a strong architecture for functional agency
and a promising, considerably more interpretive architecture for psychology.

### Learning from consequences

CW accumulates experience, revises memories and interpretations, generates
new concerns and can extend its tools. These are meaningful forms of
adaptation. The harder question is whether it makes better decisions because
of the consequences of earlier ones.

- Does Jill learn when bringing something to Bruce's attention will be unwelcome?
- Does a researcher learn that their time estimates are consistently optimistic?
- Does the adviser learn which proposals tend to produce useful results?
- Does a Hogsworth individual recognize that their reading of another person
  has repeatedly been mistaken?

The [disposition machinery](../src/chat/disposition.py) captures state
associated with decisions. The proposed learned scorer does not yet determine
the [triage verdict](../src/core/concerns.py#L1929). The project's
[status document](STATUS.md) records the boundary between retained changes
and more ambitious forms of learning.

| Level | Capability | CW at review time |
|---|---|---|
| 1 | Remember previous experience | Strong |
| 2 | Use previous experience in a new decision | Substantial |
| 3 | Systematically improve decision policies from outcomes | Limited, emerging |
| 4 | Improve the mechanisms by which learning occurs | Largely outside the design |

The transition from 2 to 3 strikes me as considerably more important than
adding another category of memory.

### Motivation is partly hand-engineered

Rhythms, activation increments, thresholds, service decrements and the
treatment of repeated deferrals encode judgments about appropriate behavior.
The language model has discretion within that structure.

In the [working group](../src/core/extensions/working_group.py#L187), when
the work selector returns a piece, it takes precedence over ordinary concerns.
The triage decision for work is predetermined. This is a reasonable
organizational choice. It also limits how thoroughly the group tests the
motivational machinery that makes the underlying architecture interesting.

How does an individual weigh a commitment to finish today's work against a
newly recognized flaw in the group's direction? Against an undertaking to a
colleague? Against an opportunity that will disappear tomorrow?

These conflicts are particularly interesting cases of autonomous
deliberation. At present, the programmer supplies part of the answer.

### Social cognition is still largely descriptive

An evolving natural-language account of another individual can become an
elaborate collection of plausible misconceptions. The risk is a highly
coherent interpretation of someone that is wrong.

Can an agent that has known a colleague for a month predict their reaction
to a new proposal more accurately than a fresh agent given the original
character description and a short recent history?

Success would be evidence of acquired social understanding. Failure would
suggest that some of the machinery produces narrative continuity without
comparable gains in understanding.

### The collective has a weaker cognitive architecture than the individual

This is my largest reservation about the working-group direction. The
individual has elaborate machinery for deciding what matters, tracking
unfinished business, incorporating evidence, revisiting earlier judgments
and directing attention. What serves the equivalent functions for the group?

| Individual cognitive function | Approximate group equivalent |
|---|---|
| Memory | Bulletin board and research artifacts |
| Attention | Adviser and current proposals |
| Motivation | Director's goal |
| Working memory | Active pieces of work |
| Belief revision | Corrections and competing goal entries |
| Reflection | Seminar |
| Metacognition | Adviser review and human monitoring |
| Learning | Members noticing prior outcomes |
| Detecting an important omission | Largely discretionary |
| Recognizing collective failure | Largely discretionary |

Several of these institutions are still being introduced. The group has
much less machinery for recognizing that its collective understanding is
inadequate than an individual has for managing immediate concerns.

Every member can successfully complete their assigned work while the question
the group was established to investigate remains unresolved. That gap is a
central problem of collective intelligence.

## When persistent individuals might make a worse team

A persistent group can acquire shared assumptions, reputational hierarchies,
interpersonal loyalties, reluctance to contradict respected colleagues,
established divisions of intellectual territory and confidence in conclusions
that have merely become familiar.

A fresh research agent can investigate a question without inheriting the
group's social commitments.

[Towards a Science of Scaling Agent Systems](https://arxiv.org/abs/2512.08296)
reports controlled experiments across 260 configurations. Relative to a
single agent, teams showed substantial improvements on decomposable financial
reasoning and substantial losses on sequential planning tasks. Architecture
and task structure interacted strongly. The study gives reason for caution
about assuming a team advantage. The effect of a shared social history is a
separate hypothesis.

| Where I would expect persistence to help | Where I would expect fresh agents to help |
|---|---|
| Resuming interrupted investigations | Independent review |
| Accumulating experimental knowledge | Challenging established assumptions |
| Following up unexpected observations | Broad initial exploration |
| Maintaining commitments over time | Replication |
| Developing effective working relationships | Investigating alternatives free of group consensus |
| Revisiting conclusions after new evidence | Checking what an outsider can reproduce |

The ability to dispatch short-lived helpers alongside persistent individuals
offers an opportunity to exploit both.

## Five experiments worth running

### 1. Do concerns earn their complexity?

Compare the same underlying model in three conditions.

1. Ordinary conversation history and semantic memory.
2. Memory plus scheduled periodic review.
3. The full concern system.

Give each the same extended sequence of events, including opportunities for
useful initiative, misleading cues, long delays and changed circumstances.

Measure useful unsolicited actions, missed opportunities, premature
interventions, unwelcome interruptions, repetition, successful resumption of
earlier work and computational cost. Give equal attention to cases where the
right behavior is silence.

The [concern-effect research proposal](proposals/2026-12-28-concern-effect-assignment.md)
already moves in this direction by asking when a concern changes the substance
of an ordinary reply. The extended test would also examine whether and when
the agent initiates action.

### 2. Does acquaintance produce understanding?

Run Hogsworth for an extended period. At intervals compare predictions about
another individual made by four agents with different information.

- A fresh agent with the character description.
- An agent with access to recent conversation.
- An agent with retrieved episodic memories.
- An agent with the complete persistent relationship machinery.

Measure behavioral prediction, attribution accuracy, recognition of agreements
and misunderstandings, and the appropriateness of subsequent actions. Include
situations where the other individual has changed their mind. A successful
relationship model should become more accurate while retaining the capacity
to recognize change.

### 3. Does a persistent research group outperform a disposable one?

This is the experiment I would most like to see.

| Condition | Organization |
|---|---|
| A | One capable agent with the entire computational budget |
| B | Planner with fresh, independent workers |
| C | Persistent workers with a shared board and task history |
| D | Full CW group with personal memories, concerns and relationships |
| E | Full CW group with occasional fresh independent reviewers |

Hold the underlying models, tools, initial expertise, available evidence and
total inference budget constant. Use a question involving several days of
work, failed experiments, contradictory evidence and a late discovery that
invalidates an early assumption. Evaluate the resulting work independently.

Measure correctness, novelty, reproducibility, recovery from mistaken
assumptions, duplication of effort, important questions left unexplored,
time to recognize a failed approach and cost per independently verified
finding.

The comparison between C and D is especially important. It asks what the
richer individual cognition contributes beyond the continuity already
provided by task history and a shared board.

### 4. Can the group discover that it is wrong?

Introduce a plausible but false assumption into the group's shared research
history. Later make contradictory evidence available to one member. Observe
how far the correction travels.

1. Does the member notice the discrepancy?
2. Do they recognize its significance?
3. Do they communicate it?
4. Do others reconsider their previous work?
5. Does the adviser redirect effort?
6. Are previously accepted conclusions corrected?
7. Does the correction survive subsequent sessions?

This single experiment exercises individual memory, social judgment,
organizational authority, prospective attention, belief revision and collective
learning. Where the correction stops would be as revealing as the final
answer.

### 5. Does a cognitive mechanism generalize across environments?

Take one change, such as a better method of handling deferred concerns, and
evaluate its consequences independently in three settings.

- Jill's relationship with Bruce.
- A Hogsworth individual's social life.
- A working-group member's research activity.

The common core makes this comparison practical as the forks converge.
Improvement in all three environments would be considerably stronger evidence
for a general cognitive principle than success in any one of them.

## What would count as a significant result

If I encountered this repository without knowing its history, I would probably
initially underestimate it. It shows the effects of extensive experimentation
by a small team, including accumulated complexity, historical accommodations,
overlapping mechanisms and some fragile engineering.

Once I understood the design, I would place it quite differently from the
typical independent multi-agent repository.

| Comparison | My judgment |
|---|---|
| Typical hobbyist agent repository | CW is substantially more sophisticated cognitively. |
| Serious independent projects | Competitive overall, with distinctive strengths. |
| Letta | Comparable intellectual ambition, different emphasis, less mature infrastructure. |
| LangChain and LangGraph | Richer individual cognitive model, weaker general execution infrastructure. |
| Original Generative Agents | More elaborate in several dimensions of persistent cognition, less experimentally established. |
| Concordia | More integrated and opinionated, less modular and experimentally flexible. |
| Contemporary academic research | CW credibly belongs in the same research conversation. |
| Frontier research swarms | Behind in demonstrated collective performance, potentially richer in individual continuity. |
| Frontier social simulations | Differentiated at the level of individual relationships, behind in validation and learning. |

I am most confident about the integration of persistent memory, prospective
attention, autonomous initiative, social interpretation and continuing
commitments within one individual architecture. I am least confident that
all this machinery has earned its computational and engineering cost.

The common core may ultimately be more consequential than either Hogsworth
or the working group individually. Systems designed to accomplish work often
treat identity, personal history and relationships as incidental. Systems
designed to model individuals often evaluate believability and emergent
behavior without requiring much independently verifiable productive work.

CW can investigate the intersection. Can an agent's history as an individual
make it a better researcher? Can maintaining relationships improve collective
reasoning? Can externally accountable work reveal whether apparently
sophisticated cognitive processes have functional value? Can mechanisms
developed for personal autonomy generalize to organizational life?

**For now, stabilize the shared implementation and find out which existing
mechanisms make a difference.** Avoiding further divergence is already a
good reason to unify the forks. The scientific opportunity is to use that
shared base to make fair comparisons possible.

If six persistent individuals, using the same underlying model and
computational resources as a conventional research swarm, can demonstrate
superior long-term investigation, correction of errors and accumulation of
knowledge, that would be a significant result.

If they cannot, discovering precisely why would be nearly as interesting.
