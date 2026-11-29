# docs/ Status Index

Classification of every tracked doc against the live codebase. Full review
**2026-06-09** (superseded set deleted 2026-06-11); second full review
**2026-07-19** (four entrypoint docs rewritten, drifted docs given
status banners, second superseded set deleted — list below); third pass
**2026-08-08** (essay/draft cleanup, third superseded set deleted, index
reconciled against the tree); partial pass **2026-08-20** (exec-script
rows reconciled — three docs described it as broken or as running in a
directory that never existed); partial pass **2026-09-18** (claims-review
rows only: the top-down workflow doc brought up to date, the architecture
doc given a status banner, thirteen docs that were never indexed added —
indexed from their own opening lines, not re-verified against code);
fourth full review **2026-11-29** (every doc read whole and checked against
the tree at e9ad2bcd; rows reclassified, the DRIFTED and OBSOLETE categories
added, unindexed docs added, rows for two docs deleted 2026-08-22 removed).
The 2026-11-29 review changed only this index and `README.md`. The docs
themselves have not yet been corrected; each DRIFTED row names what is wrong.

Context: the OODA executive, incremental planner (Stage 0–3, envisioning,
vision eval), GoalScheduler, and task-execution machinery were deleted
2026-05-02 (commit 65ef489d). The live runtime is the ChatLoop ReAct path
(`src/chat/chat_loop.py`): ReAct tool loop, concerns + autonomy (with
fire-time triage and per-concern WIP as of 2026-06), infospace
Notes/Collections, Skill.md tools and SKILL.md sensors, resource browser /
affect / canvas displays.

Added since 2026-09. Apart from the review levels, the only docs describing
these are the proposals in `proposals/`:
- **Background work** (`src/chat/background.py`, `src/chat/subagents/`).
  The `dispatch` action runs `inspect`, `search-web` or a `research` worker
  on a thread while her turn continues. A research dispatch is a task: it
  has a private workspace (`subagents/workspace.py`), runs in legs of 12
  steps (at most 4 legs, 30 minutes, 60 steps), can wait on a question to
  her (answered with the `task` action), and ends with a program comparing
  each quotation in the report against what the worker's tools returned.
  The `research` action runs the same worker inside a turn, one leg. Held
  results arrive together on her next turn. Built 2026-11-27/28; the
  proposals and their merged diffs are in `proposals/`.
- **The action list and reminders** (`src/chat/actions.py`, the `actions`
  action; 2026-10-22) and **Bruce's schedule** (`background.py`).
- **Her own tools.** Jill writes tools into `src/tools_jill/` through
  exec-script. They are discovered after `src/tools/` at startup
  (`tool_dirs` in `scenarios/jill-chat.yaml`), so a new tool loads at the
  next restart, after Bruce has read the diff (`src/tools_jill/README.md`;
  0ec2918a, 2026-10-23).
- **Review of changes that affect Jill** — see
  [jill-review-levels.md](jill-review-levels.md).

Since 2026-08 the repository also carries the claims review practice:
`workflowsv2/` (runners over method documents: intake, materials sorting,
claims audit, review, materiality, report) and the client site
`src/client_ui/`. It imports the chat loop and is otherwise separate from
the Jill runtime. Start at [claims-review-workflow.md](claims-review-workflow.md),
but read its DRIFTED row first.

`exec-script` is a bubblewrap sandbox (live again 2026-08-20): no network,
no `$HOME`, empty environment, a per-call tmpfs `/tmp`, fail-closed if
bwrap is absent. Since 2026-10-23 each scenario sets an `exec_scope` naming
what the sandbox may read, write and mask (`src/chat/tools.py`
`resolve_exec_scope`). Jill's scope reads the repo, writes
`src/tools_jill/` and her `$SCRATCH`, and masks client engagements and the
measurement answer keys. It carries a `sandbox_venv` (gitignored, rebuilt
not cloned) provisioned to full parity with the host test suite, so a patch
can be applied to a copy of the tree and tested there. The sandbox's empty
network and PID namespaces make host observation from inside it silently
wrong (`ss` reports no listeners, `ps` no processes); that is documented in
the tool's Skill.md and in Sentinel's capabilities, and it is why the
security subagent's probes remain the only route to live host state.

## What this system is, as a coordinate

`Diving into Reliable Self-Evolving Agents: A Survey` (ICLR submission
53157) classifies a self-evolving agent by the deepest part of its
retained state that a change actually alters *and* persists into later
independent tasks. Retained state is X = (θ trainable parameters, σ
scaffold, U improver, C criterion), giving L0 output, L1 model, L2
scaffold, L3 improver, L4 criterion. Classification follows the changed
object, not the algorithm that changed it.

CW is **L2 with a human improver**. Three of the five levels are
deliberate non-goals rather than unbuilt features, and saying so is the
point of recording this here:

- **L0** — the ReAct turn. Trajectory and output change, nothing is
  retained. Most of what an observer watches Jill do is L0.
- **L1** — empty. Nothing here trains θ. `learned-disposition-design.md`
  would be the first, and is shadow-logging only.
- **L2** — where CW lives: concerns, memories, threads, WIP, the tool
  catalog, sensors, and the ReAct harness itself. All persist and change
  later behaviour. Note that Jill's memory writes are an L2 loop that
  runs unattended.
- **L3** — deliberately absent. Since 2026-10-23 Jill writes tools herself
  (`src/tools_jill/`), and a human reads each diff before the restart that
  loads it. The procedure that produces tools is not itself modified, and
  the survey is explicit that a new artifact alone is not an L3
  transition.
- **L4** — deliberately absent, and the absence is required. The criterion
  (trial measures and revert conditions written before a change ships, the
  ship gate, Bruce's judgement) sits outside the update boundary. The
  survey's central reliability claim is that an improvement claim is
  credible only when the evidence *and the decision rule* remain outside
  the control of the update they judge.

## Categories

- **LIVE** — accurately describes current code/behavior
- **DRIFTED** — describes machinery that exists, but parts are now wrong; the row says which
- **ASPIRATIONAL** — design for something not (or only partially) built
- **OBSOLETE** — describes removed or replaced machinery as current; not yet removed from the tree
- **SUPERSEDED** — described deleted or replaced machinery; these docs were removed (recover via git history)
- **REFERENCE** — essay / analysis / background / dated record, not a spec of current system behavior

## LIVE

| Doc | Covers |
|---|---|
| [commands.md](commands.md) | Chat-CLI slash commands; re-verified 2026-11-29. Not documented: `/resources [char]` and `@a,b` / `@all` addressing |
| [jill-review-levels.md](jill-review-levels.md) | How a change that affects Jill is reviewed: the three levels and the stored-state rule (adopted 2026-10-27). Gap: the snapshot rule names `scenarios/jill_chat/Jill/`; her infospace (`resources.json`, FAISS indexes) is in `scenarios/jill_chat/resources/Jill/` |
| [practice-remote-access.md](practice-remote-access.md) | Reaching the client site and practice pages away from the desk: `tuuyi-site` unit, tunnel, Access; verified 2026-11-29. Does not cover the seller role (`seller_emails`) |
| [sensor_spec_change_order_1.md](sensor_spec_change_order_1.md) | Sensor disposition field; banner 2026-07-19 accurate — field stamped, `trigger`/`alert` have no consumer |
| [sentinel-setup.md](sentinel-setup.md) | Sentinel desktop-security character: Tier 0 unprivileged probes, Tier 2 argument-exact sudoers fence, `adm`-group prerequisite, sandboxed `exec-script`; verified 2026-11-29. Note path is `CW/Sentinel/Security/…`, not `Security/…` |

## DRIFTED

| Doc | Covers / what is wrong (review of 2026-11-29) |
|---|---|
| [claims-review-workflow.md](claims-review-workflow.md) | The claims review top down. Wrong: still describes the review reading phase (removed 53638582, 2026-10-24); behaviour split shown as always on (now only with `operation_records: true`, 9c26e220); "four steps" in the chain (five with the optional composition scan); question and property sources absent; question sources live outside the target |
| [workflowsv2-architecture.md](workflowsv2-architecture.md) | The claims-review programs as built (re-derived 2026-09-19). Wrong: reading legs (removed); behaviour split default; job tables omit `questions.py`, `properties.py`, `supplement.py`, the composition scan and the Sign step; report section list incomplete, `evidence.md` not mentioned; `exec_scope: materials` not mentioned |
| [claim-source-selection.md](claim-source-selection.md) | Procedure for sorting a seller's materials into claim sources and evidence excludes. Wrong: says the fee follows the number of claims (now $499 seller-paid, larger targets quoted at intake, 13aca74f); question sources not covered |
| [model-settings.md](model-settings.md) | Provenance for `src/chat/model_params.py`. Wrong: no rows for `glm-5p3-flash` (the production claims-review route) or `gpt-6-sol`, yet says it lists the literal keys; "twelve configured models" (now 24); reasoning levels now cover three models; `run.py --temperature` refers to a file that no longer exists |
| [model-prescreen.md](model-prescreen.md) | Three gates before a model gets a temperature conversation; runner `measure/prescreen.py`. Wrong: "Adding a candidate" shows only the OpenRouter call, though the rule is Fireworks first; the direct-route form (`effort url key_env`) and default effort `low` are undocumented; local routes are not said to be exempt |
| [measurement-v3.md](measurement-v3.md) | Scoring traces rather than tasks (design note of 2026-08-22). Wrong: grader is `gpt-5.6-terra` at effort high (`measure/regrade.py`), not luna at low; HLE pin-30 anchor gone; `measure/` now mostly holds model-measurement work for the claims review, which the doc does not mention |
| [concerns-architecture.md](concerns-architecture.md) | Concern layers + dynamics (re-derived 2026-08-29). Wrong: says candidates and expectations are shadow — `_CANDIDATES_LIVE`, `_EXPECTATIONS_LIVE` and `_MINT_LIVE` are all True; lists six creation paths, there are eight (candidate promotion and `mint` missing); a concern without an instruction is now refused (13250cc6); prompt rendering text changed; tick also fires reminders and scheduled items; triage `reset` verdict and the six-defer limit missing |
| [configuration.md](configuration.md) | Scenario YAML / LLM / tool configuration. Wrong: "no per-scenario tool filter" (`chat.omitted_tools`, `tool_dirs` and launcher drops exist); key table lacks `exec_scope`, `tool_dirs`, the `chat:` block, `reasoning_levels`; `--voice` and `--head-aliveness` removed (now `--head`); `--reasoning`, `--outputs*`, `--world*`, `--factorio` undocumented; `--image-server` description wrong; no `jill-chat-*.yaml` variants exist |
| [getting-started.md](getting-started.md) | Install, venv, credentials. Wrong: search-web keys (live tool reads `OPENAI_API_KEY` / `CLAUDE_API_KEY`); Obsidian variables are `OBSIDIAN_URL` (default port 27123) and `OBSIDIAN_API_KEY`; send-email, post-bluesky and fac-* are shelved in `src/tools_out/`; `--voice` / `--head-aliveness` removed; `bwrap` missing from prerequisites; only `run.sh` reads `.env` |
| [ui-guide.md](ui-guide.md) | The live UI surfaces. Wrong: no `--outputs` window; sensor list omits world-presence, mail-watcher and job-reports and lists the shelved factorio-telemetry; canvas section predates the 2026-08-20 pager additions |
| [RESOURCE_BROWSER.md](RESOURCE_BROWSER.md) | Standalone web resource browser (`src/resource_browser.py`, port 3001). Wrong: "read-only" (it edits); zenoh keys are `cognitive/{character}/resources…`, not `cognitive/map/…`; `--map` only sets a label; `--character`, `--no-browser` undocumented; binds `0.0.0.0` |
| [REMOTE_VIEWER_DESIGN.md](REMOTE_VIEWER_DESIGN.md) | Remote viewing via `mirror.sh`. Wrong: cites `tools/smoke_test_remote_viewer.py`, which never existed; scp paths use `~/Projects/…`; the desktop launch is `mirror.sh`, not `run.sh` (now the macOS launcher) |
| [character_evaluator.md](character_evaluator.md) | Orientation pass (`src/character_evaluator.py`). Banner admits the integration section is stale; also wrong in the body: idle-orientation policy does not exist; trigger and input list differ from `src/chat/prompts.py` |
| [sensor_spec.md](sensor_spec.md) | Sensor system (`src/sensors/`, `sensor_runner.py`). Wrong beyond the banner: plan-type sensors cannot run (no `executor_factory` is passed; all sensors are `type: code`); sensor turns are no longer user-like (f9605adb); `arxiv-monitor` example does not exist |
| [shared-world.md](shared-world.md) | Shared walkable 3D world behind `--world` (`src/world/`). Wrong: the `--world` / `--factorio` mutual tool drop is moot since fac-* was shelved; launcher command works only from `src/` |
| [justification-taxonomy.md](justification-taxonomy.md) | Closed claim taxonomy + reduction to ordinal grades. Reads as live but `grade_claim` implements only model_prior × volatility, inference caps and negation × query-adequacy: `sourced` is unreachable; no source grade, age or testimony; no AND/OR reduction; `refuted` / `conflict` never produced |
| [audio-out-design.md](audio-out-design.md) | ChatterBot audio-out ("say"). Wrong: the chat loop no longer speaks replies (spoken-reply branch removed 2b4933da); `synthesize` is used only by `voice_harness`; cites files from the chatterbot repo |
| [factorio-bridge-architecture.md](factorio-bridge-architecture.md) | Factorio bridge (`factorio/`). Wrong: says embodiment is merged into jill-chat; fac-* tools shelved to `src/tools_out/` and the telemetry sensor commented out 2026-08-21 (615222f2) |

## ASPIRATIONAL

| Doc | Covers |
|---|---|
| [capability-gap-reuse-gating.md](capability-gap-reuse-gating.md) | Reuse-gating self-extension proposals via an `inspect` pass; Option A shipped but found insufficient live 2026-06-19. Since then: Gap 1 (seed instruction sync) fixed, the `derived` category retired, the inspect geofence widened to the repo root (176b4029); all line references stale |
| [cognitive_graph_spec.md](cognitive_graph_spec.md) | CognitiveGraph data structure — store built (`src/cognitive_graph.py`) but OODA-era integration removed; dormant (banner 2026-07-19, still accurate) |
| [fire-outcome-capture.md](fire-outcome-capture.md) | Signed per-ledger outcome capture for autonomous fires — Phase 1 implemented 2026-07 (8a2bacf7); Phase 2 gated on data. Not in the spec: the fire digest into the next user turn; Stage-6 rule is a separate `_REFLECT_STAGE6_RULE`; yield is also an exit |
| [jill-integration.md](jill-integration.md) | Jill↔ChatterBot head binding design. §7 checklist is wrong: marks `look-at-target` and the say path DONE (both deleted 2b4933da) and the shipped voice sensor and STT as TODO |
| [jill-self-extension.md](jill-self-extension.md) | Recursive tool construction; Phase 2a (propose-only) shipped 2026-06. Its Phase 1/2b plan (`tools_staging/`, `build_tool`) was not built; a simpler design replaced it 2026-10-23 (`src/tools_jill/`, diff read before restart). Doc still says Phase 1/2b is the plan |
| [learned-disposition-design.md](learned-disposition-design.md) | Tiny-LM state→value learning over fire decisions; state capture SHIPPED 2026-07-25 (`src/chat/disposition.py`, shadow-log only); scorer, imagination gate and triage coupling unbuilt. Cites `bench/disposition/g1.py` (deleted) |
| [multi-run-merge.md](multi-run-merge.md) | Merging several audit runs of one surface; not built. Its code references are dead (`overlap.py` deleted, `resolve_quotes` moved to `workflowsv2/citations.py`, verdict vocabulary changed) |
| [provenance-verifiability.md](provenance-verifiability.md) | Staged verifiability toward "justify your response"; Levels 1–2 live, epistemic grader v1 shipped 2026-08-04, Stage 5 background verification shipped 2026-08-06; Levels 3–4 unbuilt. Wrong: attribution now runs first in post-turn work (~11–20 s), not last; Stage 5 has a second trigger (synthesis-only claims); `bench/` reference |

## OBSOLETE (not yet removed)

| Doc | Why |
|---|---|
| [model-qualification.md](model-qualification.md) | The v1 qualification gates: reads `blocks_*` fields, `conformance.json`, `citations.json` and an ADMISSIBLE line that v2 no longer writes (3be600fe, 3a5f875f); runner paths under `workflows/`; pins `grok-4.6` as reviewer (now `glm-5p3-flash`); scored on the withdrawn dataroom fixture. Qualification since uses doc9 must-finds (`measure/fixtures/dataroom/RESULTS.md`) |
| [knowledge-base-system.md](knowledge-base-system.md) | Built on the OODA goal/task system, envisioning and similar-plans (deleted 65ef489d). What exists is the `obsidian` tool (writes fenced to `CW/<agent>/`) and the `obsidian-clipper` sensor |
| [cw-voice-sensor.md](cw-voice-sensor.md) | Implementation guide for a design that was replaced: ingestion via `ingest_voice_event` / `acoustic_sensor`, CW-driven head orient, `look-at-target`. The shipped sensor is `src/chat/voice_sensor.py` (source "Voice"; the bearing rides on the turn and Jill decides, fca96d3e) |

## SUPERSEDED — deleted 2026-06-11, 2026-07-19, 2026-08-08 and 2026-08-22

Banner-stamped docs describing deleted machinery are removed from the
tree (recover any via `git log --diff-filter=D -- docs/<name>`).

**2026-08-22 set** (deleted in 5a2d472b, rows removed from this index
2026-11-29): m1-collection-inputs.md, substack_awareness_evaluation.md.

**2026-08-08 set**: cognitive_graph_explorer.md (documented the Resource
Browser Graph tab, which queries the executive node deleted 2026-05-02
and renders nothing; its node vocabulary — triage nominations, spawned
tasks/goals, OODA assessments — was produced only by the deleted
pipeline), journey_note_trace_qualia_self_model.md (v1, explicitly
retracted by its own v2, which narrows the qualia claim to the
deflationary small-q reading and names the conflation as v1's mistake).
Also removed the same day, outside this index: three essay/draft files
and the justification substack drafts.

**2026-07-19 set** (all described the deleted OODA/planner/executor era,
verified against code before removal): METHOD_TOOLS.md,
METHOD_TOOLS_TWEETS.md, load-slice-spec.md,
conversation_goal_wrapper_spec.md, retrieval_envisionment_spec.md,
semantic_operators_spec.md, plan-review-eval-taskset.md,
tools-and-primitives.md, spec-seed-agent-concerns.md (live seeding is
`_seed_concerns_from_config`, a different model — see
concerns-architecture.md), text_input_state_machine.html,
musing_spec.md (deleted along with the orphaned `src/musing/`
experimental subsystem — unimported, planner integration target gone).

**2026-06-11 set** (27 docs):

OODA-executive / incremental-planner / task-pipeline era:
architecture.md, incremental_planner_article.md, TASK_EXECUTION_LOOP.md,
TASK_EXECUTION_SPEC.md, task_mechanism_spec.md, goals-and-scheduling.md,
phase_aware_execution_spec_v2.md, phase_aware_execution_spec_v3.md,
envisioning-spec.md, envisioning-and-quality-control.md,
mixed-initiative-plan-review.md, spec-agent-self-awareness.md,
STAGE0_RESOURCE_RETRIEVAL_DESIGN.md, TOOL_DEVELOPMENT_GUIDE.md,
TOOL_ARGUMENT_CONVENTION_ANALYSIS.md, MINECRAFT_UPDATES_2026-01.md

infospace_executor / map_node era:
AGENT_LOCATION_ANALYSIS.md, CONVERSATION_LOCKS_README.md,
FS_FILESYSTEM_MAPPING_REVIEW.md, IMPLEMENTATION_STATUS.md,
INFORMATION_TO_NOTE_MIGRATION.md, INFOSPACE_IMPLEMENTATION_SUMMARY.md,
INFOSPACE_INFO_REFACTOR.md, INFOSPACE_PRIMITIVES_UPDATE.md,
INFOSPACE_REVIEW_FIXES.md, NOTE_COLLECTION_EXTENSION_REVIEW.md,
SPACEMAP_ARCHITECTURE.md

## REFERENCE

| Doc | Covers |
|---|---|
| [proposals/](proposals/) | Proposals for changes to Jill, 2026-11-27/28: each `.diff` is the change as merged (all 16 verified identical to the commits by patch-id, 2026-11-29). The three plan `.md` files still say "nothing is built"; in fact long-tasks Steps 1–4 and research-instruction branches A and B landed. Not built: the long-tasks Step 1 model-call gate in `_ChatBackend`, and Step 5. complex-task-program.md is superseded by long-tasks-architecture.md |
| [acquirer/](acquirer/) | `one_pager.md`, `technical_report.md`: a SEALED test fixture with deliberate overstatements graded against a sealed list. Do not edit |
| [Workflow/](Workflow/) | Essays on the workflow design: `giving-an-agent-a-defined-job.md` and `methods-and-runners.md` (current as of 2026-11-29), `essay-01-teaser-x.md` (about the old 16-section method) |
| [workflow-concern-layers.md](workflow-concern-layers.md) | Which layer owns what: continuation (concerns) / acceptance (METHOD + runner) / isolation (scenario), written 2026-08-26. The argument stands; its `workflows/` paths, GAP MAP loop, `score.py` and linked essay are gone |
| [concerns-status-2026-09-12.md](concerns-status-2026-09-12.md) | Dated record: the agent's own concerns after the PROBE review of 2026-09-12. Its state lines are superseded (`_EXPECTATIONS_LIVE` and `_MINT_LIVE` are now True; the instruction requirement now covers every creation path) |
| [method-superseded-rules.md](method-superseded-rules.md) | METHOD's former §19: each rule the claims-review method once had and why it changed. Two entries have since been reversed: the frozen surface (`--surface`) and the priority tiers (TIERS.md) are both back |
| [held-claims-are-unreviewed.md](held-claims-are-unreviewed.md) | Finding of 2026-08-27 on the first real-target run; describes the v1 prose report, which no longer exists |
| [derived-findings-and-uncited-evidence.md](derived-findings-and-uncited-evidence.md) | Understanding recorded 2026-08-27; the `[derived]` / `[uncited]` shapes it describes no longer exist (`derived` is now an evidence form, METHOD §7) |
| [audit-sample-body-report.md](audit-sample-body-report.md) | A sample audit report recovered from a reasoning trace of 2026-08-22, incomplete; obsolete as a sample (recommendation band and Gap Map removed) |
| [audit-gap-map-mockup.html](audit-gap-map-mockup.html) | Mockup of the v1 Gap Map, removed from the method |
| [business-case-plan.md](business-case-plan.md) | The set of business-case documents to write and why (2026-08-23); pricing, paths and the §11 reading are dated |
| [business-case-01-opportunity-summary.md](business-case-01-opportunity-summary.md) | Opportunity summary (draft 2026-08-23); dated: $5K pricing (now $499 seller-paid), "audit" wording, signing (now the attested tier), Gap Map |
| [venture-proposal.md](venture-proposal.md) | Venture proposal of 2026-08-21, agent reliability as a product; synthesised from two `bench/venture` runs |
| [game-embodiment-assessment.md](game-embodiment-assessment.md) | Factorio-vs-Satisfactory assessment + v1 plan; v1 complete 2026-07-17; the Factorio project was shelved 2026-08-21 |
| [cohabitation-writeup.md](cohabitation-writeup.md) | DRAFT essay: five days living with the Factorio agent (fac-* tools now in `src/tools_out/`) |
| [cw-voice-sensor-plan.md](cw-voice-sensor-plan.md) | Historical build plan behind the voice sensor. Its §7/§10 "shipped" claims are wrong today: STT is local faster-whisper, not OpenAI; `--head` replaced `--voice`; no orient; replies are not spoken |
| [design_note_agreements_rag.md](design_note_agreements_rag.md) | Discourse/agreements design; write side (triage+CRUD, 30-day aging) live, read-side RAG push not built. The doc's own header still says "not implementation" |
| [design_note_threads.md](design_note_threads.md) | Threads design discussion. Built: turn↔thread via centroid cosine (`src/chat/threads.py`). Not built: `/thread` commands, rule↔thread and concern↔thread links |
| [financial-analysis-tools-plan.md](financial-analysis-tools-plan.md) | Historical plan behind `get-financial-statements` (shipped 2026-06-19). Header and body disagree on the PDF half; single-PDF reading is now the `doc-read` tool |
| [journey_note_trace_qualia_self_model_v2.md](journey_note_trace_qualia_self_model_v2.md) | Audit-record essay: trace/qualia self-model. v1 deleted 2026-08-08 — this revision retracts its framing, so read this one only |
| [justification-technical-note.md](justification-technical-note.md) | Technical note (2026-08) on auditable justification. Overstates what is built: see the justification-taxonomy row |
| [metadata-is-a-relation.md](metadata-is-a-relation.md) | Data-model essay (note: metadata is implemented as nested properties, not relations) |
| [substack-gut-feeling-draft.md](substack-gut-feeling-draft.md) | DRAFT essay: gut feelings as index-free memory — the origin idea behind learned-disposition-design.md |
| [substack_sensors_vs_tools.md](substack_sensors_vs_tools.md) | Tools-pull vs sensors-push essay (2026-03). Describes the OODA loop, plan-type sensors and trigger/alert dispositions, none of which run today |
| [trace_grounded_introspectionv3.md](trace_grounded_introspectionv3.md) | Trace-as-input introspection essay; reasoning_history injection verified live 2026-07-19 |
| [user_concern_model.md](user_concern_model.md) | Historical user-concern design; the shipped model differs (see banner + concerns-architecture.md) |
| [what-agents-care-about.md](what-agents-care-about.md) | Concerns-not-tasks essay (2026-04); the homeostasis constitution, derived concerns and tasks it describes are not the current seeds |
