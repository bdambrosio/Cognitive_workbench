# docs/ — where to look for what

A topical map of every tracked document here. It answers *where do I read
about X*.

It does **not** say whether a document is still true — that is
[STATUS.md](STATUS.md)'s job, which classifies all of these as LIVE,
DRIFTED, ASPIRATIONAL, OBSOLETE or REFERENCE against the current code and
names what is wrong in each drifted one. Check there before trusting a doc
as a description of what runs today. Every tracked file appears exactly
once below (the folders `proposals/`, `acquirer/` and `Workflow/` are
listed as folders). Gitignored drafts are not listed.

For the project itself — what it is, why, and a quick start — see the
[README](../README.md) at the repo root.

## Start here

| Doc | |
|---|---|
| [getting-started.md](getting-started.md) | Install, venv, credentials |
| [configuration.md](configuration.md) | Scenario YAML, LLM and tool configuration |
| [commands.md](commands.md) | Chat-CLI slash commands |
| [ui-guide.md](ui-guide.md) | The live surfaces: CLI, resource browser, affect, canvas, Telegram |

## Changes to Jill

| Doc | |
|---|---|
| [jill-review-levels.md](jill-review-levels.md) | How a change that affects Jill is reviewed: three levels and the stored-state rule |
| [proposals/](proposals/) | Proposals put to Jill, 2026-11-27 onward, and their diffs as merged |

## How the agent decides what to do

| Doc | |
|---|---|
| [what-agents-care-about.md](what-agents-care-about.md) | Concerns, not tasks — the motivational thesis |
| [concerns-architecture.md](concerns-architecture.md) | Concern layers and dynamics: strength/activation, triage, WIP, yield |
| [concerns-status-2026-09-12.md](concerns-status-2026-09-12.md) | The agent's own concerns after the review of 2026-09-12 (dated record) |
| [user_concern_model.md](user_concern_model.md) | The earlier user-concern design; shipped model differs |
| [fire-outcome-capture.md](fire-outcome-capture.md) | Per-ledger outcome capture for autonomous fires |
| [learned-disposition-design.md](learned-disposition-design.md) | Tiny-LM state→value learning over fire decisions |
| [character_evaluator.md](character_evaluator.md) | The orientation pass |
| [trace_grounded_introspectionv3.md](trace_grounded_introspectionv3.md) | Reasoning traces as turn input |

## Provenance and justification

| Doc | |
|---|---|
| [provenance-verifiability.md](provenance-verifiability.md) | Staged verifiability toward "justify your response" |
| [justification-taxonomy.md](justification-taxonomy.md) | Closed claim taxonomy and its reduction to ordinal grades |
| [justification-technical-note.md](justification-technical-note.md) | What a justification record has to be to count as one |

## Memory and data model

| Doc | |
|---|---|
| [design_note_threads.md](design_note_threads.md) | Conversation threads |
| [design_note_agreements_rag.md](design_note_agreements_rag.md) | Discourse and agreements; write side shipped, read side deferred |
| [knowledge-base-system.md](knowledge-base-system.md) | Obsidian-backed three-tier knowledge base (obsolete) |
| [cognitive_graph_spec.md](cognitive_graph_spec.md) | CognitiveGraph structure; store built, integration dormant |
| [metadata-is-a-relation.md](metadata-is-a-relation.md) | Data-model essay on metadata as relation |

## Sensors and tools

| Doc | |
|---|---|
| [sensor_spec.md](sensor_spec.md) | The sensor system: `src/sensors/`, runner, SKILL.md metadata |
| [sensor_spec_change_order_1.md](sensor_spec_change_order_1.md) | Sensor disposition field |
| [substack_sensors_vs_tools.md](substack_sensors_vs_tools.md) | Tools pull, sensors push — the distinction, as an essay |
| [financial-analysis-tools-plan.md](financial-analysis-tools-plan.md) | Plan behind the financial-statements tool |

## Self-extension

| Doc | |
|---|---|
| [jill-self-extension.md](jill-self-extension.md) | Recursive tool construction; propose-only phase shipped, the rest replaced by `src/tools_jill/` |
| [capability-gap-reuse-gating.md](capability-gap-reuse-gating.md) | Gating self-extension proposals on reuse |

## Embodiment

| Doc | |
|---|---|
| [shared-world.md](shared-world.md) | The shared walkable 3D world behind `--world` |
| [factorio-bridge-architecture.md](factorio-bridge-architecture.md) | The Factorio bridge — server, mod, tools, telemetry (shelved 2026-08-21) |
| [game-embodiment-assessment.md](game-embodiment-assessment.md) | Why Factorio, and the v1 plan and success criteria |
| [cohabitation-writeup.md](cohabitation-writeup.md) | Five days living with the Factorio agent |
| [jill-integration.md](jill-integration.md) | The ChatterBot head binding |
| [cw-voice-sensor.md](cw-voice-sensor.md) | The voice sensor: mic → STT → turn (obsolete guide) |
| [cw-voice-sensor-plan.md](cw-voice-sensor-plan.md) | The build plan behind it |
| [audio-out-design.md](audio-out-design.md) | Audio out — the "say" path (no longer used by the chat loop) |

## Other surfaces

| Doc | |
|---|---|
| [RESOURCE_BROWSER.md](RESOURCE_BROWSER.md) | The standalone web resource browser |
| [REMOTE_VIEWER_DESIGN.md](REMOTE_VIEWER_DESIGN.md) | Remote viewing via `mirror.sh` |

## Claims review practice

| Doc | |
|---|---|
| [claims-review-workflow.md](claims-review-workflow.md) | The claims review top down: engagement, stages, the chain and its vocabulary |
| [workflowsv2-architecture.md](workflowsv2-architecture.md) | The programs in `workflowsv2/`, `src/client_ui/` and `src/demo/` as built |
| [claim-source-selection.md](claim-source-selection.md) | Sorting a seller's materials into claim sources and evidence excludes |
| [practice-remote-access.md](practice-remote-access.md) | Reaching the client site and practice pages away from the desk |
| [workflow-concern-layers.md](workflow-concern-layers.md) | Which layer owns continuation, acceptance and isolation |
| [method-superseded-rules.md](method-superseded-rules.md) | Rules the method once had and why each changed |
| [multi-run-merge.md](multi-run-merge.md) | Merging several runs of one surface; not built |
| [held-claims-are-unreviewed.md](held-claims-are-unreviewed.md) | Finding of 2026-08-27: what the review did not look at |
| [derived-findings-and-uncited-evidence.md](derived-findings-and-uncited-evidence.md) | Derived findings and uncited evidence (2026-08-27) |
| [audit-sample-body-report.md](audit-sample-body-report.md) | A sample v1 report, incomplete |
| [audit-gap-map-mockup.html](audit-gap-map-mockup.html) | Mockup of the v1 Gap Map |
| [Workflow/](Workflow/) | Essays on methods, runners and giving an agent a defined job |
| [acquirer/](acquirer/) | Sealed test fixture — do not edit |

## Business

| Doc | |
|---|---|
| [business-case-plan.md](business-case-plan.md) | The business-case documents to write and why |
| [business-case-01-opportunity-summary.md](business-case-01-opportunity-summary.md) | Opportunity summary for the claims review (draft 2026-08-23) |
| [venture-proposal.md](venture-proposal.md) | Agent reliability as a product (2026-08-21) |

## Models and measurement

| Doc | |
|---|---|
| [model-settings.md](model-settings.md) | Where each model's temperature in `src/chat/model_params.py` came from |
| [model-prescreen.md](model-prescreen.md) | The three gates before a model is considered |
| [model-qualification.md](model-qualification.md) | The v1 qualification criteria (obsolete) |
| [measurement-v3.md](measurement-v3.md) | Score traces, not tasks |
| [../measure/README.md](../measure/README.md) | How to run it, the join traps, and what `bench/` was |

## Security

| Doc | |
|---|---|
| [sentinel-setup.md](sentinel-setup.md) | The Sentinel character: probe tiers and the sudoers fence |

## Essays

| Doc | |
|---|---|
| [journey_note_trace_qualia_self_model_v2.md](journey_note_trace_qualia_self_model_v2.md) | Trace and self-model; v2 retracts v1's framing |
| [substack-gut-feeling-draft.md](substack-gut-feeling-draft.md) | Gut feelings as index-free memory |
