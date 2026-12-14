# Concerns: how the agent decides what to act on

*Re-derived from `src/chat/concerns.py`, `chat_loop.py`, `reflection.py`,
`claims.py`, `prompts.py` and `zenoh_io.py` on 2026-08-29; brought up to date
2026-11-29 (eight creation paths, not six; candidates, expectations and mint
are live; a non-seed concern needs an instruction; reminders and scheduled
items on the tick; the triage `reset` verdict and defer limit). Every number
and every path below was read out of the code, not recalled. For the
motivating essay see [what-agents-care-about.md](what-agents-care-about.md).*

## Two layers, one asymmetry

Two note collections per character:

- **`user_concerns`** — a model of the user. Each carries `strength` ∈ [0,1].
  **Strength decays**; conversation about the topic bumps it back up. Silence
  implies disinterest.
- **`agent_concerns`** — what the agent may act on. Each carries `activation`
  ∈ [0,1]. **Activation grows** with wall-clock time; a fire knocks it down.
  Silence implies untended work.

Strength decays, activation grows: user models are recall-driven, agent action
is pressure-driven. Both share the status vocabulary `active` / `satisfied` /
`abandoned`.

## User-concern dynamics

At user-turn entry (`_decay_user_concerns_per_turn`,
`_bump_user_concerns_on_input`):

- decay **0.05** per user turn; prune below **0.10**
- input with embedding similarity **≥ 0.5** bumps **+0.15**, at most **3**
  concerns per turn (uncapped bumping once sustained a 34-concern population
  decay could not win against)
- unbumped for **14 days** → `active` → `satisfied`
- top **5** by strength reach the prompt

Creation, update and closure ride the post-turn reflection call.

**Heat coupling.** A user concern bumped *across* strength **0.70** applies an
evidence bump to any active agent concern flagged `user_model_reviewer`, so the
review fires ahead of its rhythm while the heat is real.

## When an agent concern fires

All five must hold:

1. `activation` **≥ 0.70**
2. a non-null `instruction`
3. status `active`
4. the launcher ran with `--autonomy`
5. fire-time triage returns `fire`

**Growth** is proportional to elapsed wall-clock time, scaled so a concern at
`rhythm_hours: 24` climbs from the post-service floor to threshold in 24 hours.
Rhythms snap to **1, 2, 4, 8, 12, 24, 168**; the default is **168**. Changing
tick frequency does not change firing rhythm.

**Service** decrements on a completed fire: **−0.60** on `respond`, **−0.60**
on `yield` (the successor carries the remainder, so the parent must not re-fire
the same work), **−0.25** on `max_iters` — partial service leaves pressure in
place. A `one_shot` that exits `respond` is additionally marked `satisfied`:
the loop running to completion *is* the completion, and without this they
regrow and re-fire a finished instruction forever.

**Evidence bumps.** Non-autonomous input matching an active agent concern
(similarity **≥ 0.50**) raises activation **+0.15** and clears any cached
triage defer. Concerns flagged `polled` are skipped: their material arrives on
a clock, so talking about the topic is not evidence that new material exists.

**Fire-time triage.** At threshold, one LLM call asks whether acting *now* is
warranted, and returns `fire`, `defer` or `reset`. A `defer` verdict is cached
and suppresses re-triage for `rhythm/8` hours, clamped to **[1, 24]**; after
**6** consecutive defers (`_TRIAGE_MAX_CONSECUTIVE_DEFERS`) the concern fires
without triage and the count and the cached reason are cleared. `reset` means
nothing is needed this cycle: activation drops by the full-service amount, as
if serviced, without running ReAct. Triage cannot close or abandon a concern.
An LLM error or an unparseable verdict counts as `fire`.

**Per-tick dispatch cap: 2.** The rest stay due and surface next tick.

## What the autonomy flag does, exactly

`_handle_tick` runs, in order:

1. the **stale sweep** — housekeeping, always runs;
2. a due **reminder** from the action list (`src/chat/actions.py`) — always
   emailed to Bruce; the agent's own turn on it needs autonomy. If one fires,
   the tick ends here;
3. the **autonomy gate** — returns when `--autonomy` is off;
4. a due **scheduled item** of Bruce's (`src/chat/background.py`), ahead of
   the concerns, which get the next tick;
5. **growth**, then **firing**.

`_bump_agent_concerns_on_input` is **not** in `_handle_tick` and is not gated.
So with autonomy off, activation still rises on every user turn and nothing
ever fires — the number moves and has no effect. This is the normal condition
for a workflow run.

## Categories and lifetimes

Two categories, not three. `derived` was retired.

| category | default cadence | lifetime |
|---|---|---|
| `one_shot` | 1 h | 0.5 d |
| `durable` | 24 h | 120 d |

The stale sweep retires an `active` non-seed concern whose last activity
(fire, bump, creation) exceeds its lifetime, with a floor of `2 × rhythm/24`
days so a never-fired concern outlives its own rhythm.

## The eight ways a concern is created

| path | fires when | notes |
|---|---|---|
| `_seed_concerns_from_config` | launch | scenario `concerns:` block, `seed=True` |
| `reflection.py` stage 4 | post-turn | asks a model what to create; suppressed under `workflow_mode` |
| `_log_concern_candidates` (reflection stage 7) | a candidate recurs | see *Candidates* below; needs the instruction reflection wrote for it |
| `_run_mint` (the `mint` action) | the agent mints, in a user turn or a fire | her sentence, instruction and rhythm (snapped, 8–168 h); one per turn; recurrence and cap apply |
| `_spawn_concern_from_user_yield` | a **user** turn exits `yield`/`max_iters` | depth 0, no parent |
| `_create_successor_concern` | an **autonomous fire** exits `yield`/`max_iters` | depth +1, retires a one-shot parent as `superseded` |
| `_maybe_spawn_suspect_verification` (`claims.py`) | post-turn claim grading | **autonomy-gated**; `system_spawned` |
| `_spawn_concern_from_hop_exhaustion` (`zenoh_io.py`) | a peer exchange runs out of hops | needs peer tools |

All eight go through `_add_agent_concern`, which refuses a non-seed concern
without an instruction (2026-11-28; logged as `concern_refused_no_instruction`
in autonomy.jsonl): it could never fire and would hold a cap slot. A grep that
finds one of these and stops will describe the system wrongly. That has
happened twice.

## Flags, and what each one prevents

- **`seed`** — architectural baseline. Never retired, never swept, never
  deleted.
- **`system_spawned`** — machine-scheduled work. The `retire` action refuses it;
  closing a claim-verification concern would be the agent cancelling an audit
  of its own claims. Was silently dropped by `create_note`'s allowlist for its
  whole life until 2026-08-16, so the guard never fired.
- **`yield_continuation`** — *the* live continuation from a user-turn yield.
  Spawning a new one retires the previous **of the same `entity`**. Not set by
  `_create_successor_concern`, so an autonomous successor is never retired this
  way. Whether one counterpart may hold several live continuations is unsettled.
- **`polled`** — skipped by evidence bumps (see above).
- **`user_model_reviewer`**, **`wip_reviewer`**, **`self_extension`** — the
  seeds heat coupling, the stalled-work loop, and capability-gap recording
  target by flag rather than by name.
- **`domain`** — supported end to end (read from the seed, carried into
  `disposition.py`'s state vector) and **declared by no active seed** (the
  only one, `domain: factorio`, is commented out with the Factorio project).
  Plumbing waiting for a use, not a live tag.
- **`successor_of` / `successor_depth`** — the chain, capped at
  **`_CONCERN_SUCCESSOR_MAX_DEPTH = 2`**. At the cap no successor is created
  and a one-shot parent is retired `depth_cap`, so an autonomous chain stops
  after three links. Runner-driven work never reaches it: that path is always
  depth 0.

## Closure and deletion

**Satisfied** (`_satisfy_agent_concern`), with the reason recorded: `completed`,
`superseded`, `depth_cap`, `synth_complete`, `stale_sweep`.
**Abandoned** — a deliberate drop by the agent's `retire` action, by id, refused
for seeds and `system_spawned`; or from the resource browser.

`_delete_dead_agent_concerns` then tombstones each dead concern **verbatim to
`<memory>/concerns_graveyard.jsonl` before deleting it** — an unwritable
graveyard blocks the delete. What counts as dead:

- `abandoned` → deleted
- `satisfied` **one-shot** → deleted; its instruction is a snapshot of a
  finished intention and must not revive
- `satisfied` **durable** → **kept**, as the recurrence-revival pool
- `seed` → never

Two schedules. **At startup, grace 0**: whatever was already dead when the
process began is discarded, so the collection a person opens holds only
concerns that can still do something. **On tick, grace 7 days**: a concern that
dies *during* a session stays for that session.

**Recurrence.** A new candidate whose similarity to an existing concern exceeds
**0.8** refreshes it rather than duplicating — unless the caller passes
`skip_recurrence`, which every continuation path does: two requests about one
topic are two debts, and merging them forgives the older.

## What reaches the prompt

Top **5** fire-capable agent concerns (those with an instruction) by
activation, each rendered with its activation, `rank i/N`, and
`last evidence <date>` where one exists. When more exist the list closes with
`Showing 5 of N fire-capable. Not shown: <activations>.` A top-K list without
its denominator reads as "these are my concerns" when it means "these five of
N". Concerns without an instruction (seeds such as `track-user-wants`) follow
under `Standing, not ranked`: they never fire and shape what the agent attends
to. Personal concerns follow, each listed whole (see *Personal concerns*). The
block ends with `Non-seed n / cap 12`, a count that leaves personal concerns
out.

The instruction is shown at **120 characters when firing is on** — a fire
delivers it whole as the turn's input, so the line is only an awareness
summary — and **whole when firing is off**, where no fire will ever come and
this line is the only place it reaches the agent.

**No growth/bump split is reported**, because none is recorded: both writers do
`activation = min(1.0, a + x)` in place, and a saturated concern is not
decomposable by arithmetic either. Reporting one would need new per-concern
state.

## WIP, and the delivery log

Each concern carries a work-in-progress summary (**1500** chars, **rewritten**
by an LLM after each fire, not appended) so consecutive fires don't start cold.

`_record_surfaced` is separate and **append-only**: what this concern actually
said, to whom. WIP is a summariser and it ate exactly this — "I sent Bruce the
HarnessX paper" compressed to "Harness focus: HarnessX", which reads as scope
rather than as something already said, and the paper went out three more times.

**Both are written only on autonomous fires.** In a workflow run neither is
ever populated.

## Population cap (2026-09-07)

`_AGENT_CONCERN_POPULATION_CAP = 12` active non-seed agent concerns. A
reflection-created concern at the cap is refused and logged as
`concern_refused_cap` in autonomy.jsonl; the reflection prompt shows the
count and, at the cap, says to close one first. A yield's remainder and
`system_spawned` work pass the cap: they are debts, not choices.

## Personal concerns (2026-12-14)

A concern the agent mints with `personal: true` records something about the
user's life that she chose to return to later. Only she sets the mark; no
code infers it. The stored property is `personal_thread`.

- **Own cap.** `_PERSONAL_CONCERN_CAP = 2`. Personal concerns are not counted
  against the cap of 12, and a personal mint is created when the cap of 12 is
  full. A third is refused and logged as `concern_refused_cap` with
  `personal: true`.
- **In the prompt on every turn.** Each one is listed whole (id, text,
  instruction) under `Personal, m / cap 2`, whatever its activation. It also
  takes part in the ranking like any fire-capable concern.
- **Ending.** A fire does not close it. She retires it once she has raised
  the thread, in a fire or in conversation. One she does not retire is
  closed `_PERSONAL_CONCERN_LIFETIME_RHYTHMS = 3` rhythms after its
  creation, counted from creation only, which allows two fires.
- **No revival.** An ended personal concern is deleted like a satisfied
  one-shot, is not revived by recurrence, and cannot be reopened.

## Candidates, expectations and mint (2026-09-07; all live)

Sources of the agent's own concerns. Each writes rows under `<memory>/` and
acts only while its flag in concerns.py is True. All three are True:
`_CANDIDATES_LIVE` (since 2026-09-10), `_EXPECTATIONS_LIVE` (2026-09-22) and
`_MINT_LIVE` (2026-10-04).

- **Candidates.** Reflection stage 7 sees the turn's own `thought` lines
  (from the reasoning record, capped at 4,000 chars) and memories that came
  close three times in a week without being used (`near_misses.jsonl`,
  written by `_recall` on the turn path) and emits `candidates`: text, why,
  source, sign (aversive | appetitive | neutral), affectable. Rows go to
  `concern_candidates.jsonl`; a candidate seen three times in a week and
  affectable gets a `would_promote` row and becomes a durable agent concern,
  subject to the cap, if reflection marked it for promotion and wrote an
  instruction for it; otherwise the row records `skipped: no_instruction`. A
  theme is promoted once: a later recurrence merges into the concern it
  created, and revives it if it was satisfied.
- **Expectations.** The last line of an agent concern's WIP (after a fire)
  and of a user concern's context (from reflection) is `EXPECT: <one
  sentence>`. Fresh within `rhythm_hours` (agent) or a week (user). For the
  top 5 of each shown to reflection with a fresh line, stage 8 emits
  `expectation_checks`: held | violated | unclear, with a direction. Rows go
  to `expectation_checks.jsonl`, written only when the expectation, verdict
  or direction differs from that concern's last row (the check runs every
  turn the concern is shown). Live: a violated aversive check applies the
  existing +0.15 bump once per concern per turn; appetitive ones stay in
  the WIP note.
- **Fire-side checks (2026-09-08).** Stage 8 runs only in the reflection
  after a human turn, and the fire path returns before reflection. An agent
  concern's expectation predicts what its next fire finds, so the WIP
  rewrite after a fire is asked, when the previous WIP ended with an EXPECT
  line, to write `CHECK: <verdict>; <direction>; <evidence>` immediately
  before the new EXPECT line. The line is parsed, removed from the stored
  WIP, and logged to `expectation_checks.jsonl` with `kind: fire`. A
  missing or malformed line is dropped with a warning. The same
  violated-aversive bump applies, once per fire.
- **Repeat violations do not bump.** When a concern's previous logged check
  was also `violated`, no bump is applied (`_repeat_violation`): a second
  violation in a row means the expectation is wrong, not the world. This
  closes the ratchet Jill raised, where a wrong expectation on a fast rhythm
  bumped every fire and never dropped below threshold.
- **Mint.** The `mint` action, above. Every mint is recorded to
  `self_mints.jsonl`.

No new model calls: stages 7 and 8 ride the reflection call, the fire-side
check rides the WIP rewrite, and each addition is appended only when its
inputs exist, so a turn without them keeps a byte-identical prompt.

## Under `workflow_mode`

`src/chat/workflow.py` suppresses **discourse**, **orientation**,
**reflection**, **claim attribution** (so no verification concerns) and the
**substrate** and **embodiment** prompt blocks. It does **not** suppress
concern creation: a `yield` carries
its remainder into the next leg as a concern, and an audit runs on yields.
Reflection is suppressed because it authors continuations *without* being told
`exit_reason`, so it cannot tell a leg that yielded from one that stopped, and
its concern competed with the yield's own.

## Observability

- `/concerns` in the CLI — populations with strengths and activations
- `<memory>/autonomy.jsonl` — append-only: fires, deferrals, successor spawns,
  capability gaps, deletions
- `<memory>/concerns_graveyard.jsonl` — every deleted concern, verbatim
- the Resource Browser (:3001), and `src/world_viewer.py` for a world with no
  live agent behind it
- a workflow run's `concern_log.jsonl` — per leg, the full set before and
  after, with the delta
