# Configuration

*(Re-derived 2026-11-29 against `scenarios/jill-chat.yaml`,
`src/launcher.py`, `src/chat/chat_loop.py` and `src/chat/backend.py`.)*

A scenario is a YAML file under `scenarios/`. `scenarios/jill-chat.yaml`
is the reference scenario and is heavily commented — read it alongside
this page. The other files in `scenarios/` are benchmark, coordination
and workflow scenarios of the same shape.

## Top-level keys

```yaml
world_config:
  world_name: "jill_chat"      # names the persistent world directory
                               # (memories, notes, concerns live under it)

llm_config:                    # OPTIONAL shared local runtime only
  sgl_model_path: null         # set a HF model path to have the launcher
  reasoning_parser: null       #   bring up a shared SGLang runtime;
                               #   null skips SGL bring-up entirely

setting: |                     # scene-setting text included in prompts

characters:
  Jill:
    ...                        # per-character config, below
```

The **per-character** `llm_config` (not the top-level one) selects the
actual chat backend.

`python3 launcher.py jill-chat.yaml --model NAME` replaces every character's
`llm_config` with the one in `measure/models/NAME.yaml`, which must be a hosted
model. Without `--model`, the scenario file decides. Two things to know:

- Editing a file in `measure/models/` for a measurement also changes what a
  later launch with that name runs.
- Jill has agreed to run on `fw_glm53flash` as a temporary fallback. She is asked
  before she is started on any other hosted model. This is an agreement; the
  code does not enforce it.

## Per-character keys

| Key | Purpose |
|---|---|
| `mode: chat` | Selects the live ChatLoop ReAct runtime. Required — the old agent mode is no longer importable. |
| `llm_config` | Backend selection, below |
| `character` | Persona text (who the agent is) |
| `self_model` | Self-model text (how the agent understands its own machinery) |
| `capabilities` | Capability/grounding notes injected into the prompt (e.g. tool conventions) |
| `discourse.enabled` | Discourse-state tracking (on by default per project decision) |
| `orientation.enabled` | Per-turn orientation pass (`src/character_evaluator.py`) |
| `external_repo` | Initial binding for the `inspect_external` tool; the `/set-external-repo` CLI command overrides it (persisted Note wins on conflict) |
| `exec_scope` | What exec-script's sandbox may read, write and mask, below |
| `tool_dirs` | Extra tool directories, scanned after `src/tools/` at startup (Jill: `[src/tools_jill]`). A name already in `src/tools/` is not replaced |
| `chat` | Chat-loop settings, below |
| `concerns` | Seed concern list, below |
| `sensors` | Sensor list, below |

### `llm_config` (per character)

```yaml
llm_config:
  server: local          # local | anthropic | openrouter | openai
  model: ""              # model name (required for cloud servers)
  vllm_url: http://127.0.0.1:5000   # server:local — any OpenAI-compatible
                                    # chat endpoint (vLLM, SGLang,
                                    # llama-server, LM Studio)
  api_key: ANTHROPIC_API_KEY  # NAME of the env var holding the key.
                              # Required for server:anthropic; optional
                              # for openrouter/openai (legacy path reads
                              # OPENROUTER_API_KEY / OPENAI_API_KEY)
  is_reasoning_model: false   # override name-substring reasoning detection
  reasoning_levels: model     # local server only: take each call's
                              # reasoning effort from the served model's
                              # entry in src/chat/model_params.py
                              # REASONING_LEVELS. Cannot be combined with
                              # reasoning_effort.
  reasoning_effort: low       # low | medium | high — a fixed effort, for
                              # a config without reasoning_levels
  reduced_effort: low         # hosted model with a reasoning_effort only:
                              # none | low, sent by a call that asks for no
                              # thinking (default low)
  reduced_headroom: 0         # likewise: tokens added to such a
                              # call's limit, for a model that still thinks
  extra_body: {}              # extra fields sent with every request
```

Temperature and `top_p` are not set here. They resolve from the model
name in `src/chat/model_params.py`; see [model-settings.md](model-settings.md).

### `exec_scope`

```yaml
exec_scope:
  read: ["."]                  # bound read-only; relative to the repo root
  write: [src/tools_jill]      # bound writable; created if missing
  mask:                        # hidden inside the read/write binds
    - workflowsv2/claims_audit/engagements
```

A `read` path that does not exist stops the run. A `mask` path that does
not exist is dropped. The workflow scenarios use `exec_scope: materials`
instead: read the bound external repo and the inspect root, and mask that
repo's `.git` and the evidence excludes. Resolved by `resolve_exec_scope`
in `src/chat/tools.py`.

### `chat`

| Key | Default | Purpose |
|---|---|---|
| `omitted_tools` | `[]` | Tool names left out of this character's catalog (Jill omits `agent-activity`). The launcher adds to this list for `--head`, `--world` and `--factorio`, below |
| `head` | false | This character has the ChatterBot head; takes effect only with `--head` |
| `react_max_tokens` | 8192 | Ceiling on tokens per ReAct action |
| `history_limit` | code default | Number of history turns kept in the prompt |
| `history_timestamps` | false | Each history turn shows its local time |
| `substrate_setup` | false | The substrate line names the running sensors and when the record with the user begins |
| `hop_budget` | code default | Agent-to-agent legs allowed in one exchange |
| `person` | false | The character is a person who lives in a shared world, and not an assistant with a user. It runs `src/core/extensions/hogsworth.py` with the texts of `src/chat/person_prompts.md`; the launcher then needs `--world-name`. See [places.md](places.md) |
| `tools` | `[]` | Only with `person`: the tools from `src/tools/` it has. Each needs a description in `person_prompts.md` |
| `save_reasoning` | false | The model's reasoning goes to `model_reasoning.jsonl` in the character's memory folder and not to the run log |
| `benchmark_mode` | false | Run post-turn reflection inline, for harnesses that need deterministic ordering |

### `concerns` — seed concerns

Each entry seeds a durable `agent_concern` note (`seed=True`; seeds are
architectural baseline and are never closed). Fields:

```yaml
concerns:
  - text: "Periodically review what the user has been tracking ..."
    name: review-tracking      # stable identifier
    category: durable          # one_shot | durable
    rhythm_hours: 168          # firing rhythm; snapped to buckets
                               # (1, 2, 4, 8, 12, 24, 168); default 168
    instruction: |             # REQUIRED for the concern to fire:
      ...                      #   what an autonomous fire should do
    domain: research           # optional tag, stamped on fire records
                               #   for stratified analysis
    user_model_reviewer: true  # optional: heat-coupling target — hot
                               #   user_concerns pull this fire forward
    wip_reviewer: true         # optional: the WIP escalate-or-retire
                               #   reviewer role
    self_extension: true       # optional: the capability-gap concern
```

At startup an existing seed takes its instruction, flags and domain from
the YAML; its activation, WIP and status are kept. An instruction removed
from the YAML is not removed from the concern.
Concern dynamics (activation growth, firing, triage, WIP) are documented
in [concerns-architecture.md](concerns-architecture.md). Autonomous
firing also requires the launcher `--autonomy` flag — off by default.

### `sensors`

```yaml
sensors:
  - name: tick                 # directory name under src/sensors/
    schedule: "1m"
  - name: world-presence
    schedule: "30s"
```

The sensors in `src/sensors/` are afterwards, browser-visits,
factorio-telemetry (shelved), job-reports, mail-watcher, obsidian-clipper,
rss-watcher, surroundings, tick, weather and world-presence. A sensor report arrives on
`cognitive/{character}/sense_data` as a sensor turn, which is not treated
as a user turn. See [sensor_spec.md](sensor_spec.md) (note its status
row in STATUS.md) and `src/sensors/*/SKILL.md`.

## Tools

Every directory under `src/tools/` with a `Skill.md` + `tool.py` is
discovered into the catalog at launch, then every directory under each
`tool_dirs` entry. A character's catalog is that set minus its
`chat.omitted_tools`. Restart to pick up new tools. Shelved tools live in
`src/tools_out/` and are not discovered.

## Launcher flags

`python launcher.py <scenario.yaml> [flags]`, run from `src/` — full list
via `--help`:

| Flag | Purpose |
|---|---|
| `--model NAME` | run every character on a hosted model: a file in `measure/models/`, without `.yaml`. Default: the model the scenario file sets. Cannot be combined with `--reasoning` |
| `--cli` | interactive terminal chat |
| `--autonomy` | enable autonomous concern firing (off by default) |
| `--reasoning` | request `reasoning_effort=medium` on ReAct action selection and orientation/triage |
| `--resource-browser` | web UI on :3001 — memories, concerns, notes, traces |
| `--affect` / `--affect-size` / `--affect-pos` | processing-state widget window |
| `--canvas` / `--canvas-size` / `--canvas-pos` | rich-display widget window |
| `--outputs` / `--outputs-size` / `--outputs-pos` | one line per reply the first character sends, with the affect display in its corner |
| `--head` | the ChatterBot head is connected: for a character with `chat.head: true`, keeps head-move and camera-capture in the catalog and runs the voice sensor (mic → local STT → turns). Without it those two tools are dropped from every catalog. Replies are text; nothing is spoken |
| `--wake PHRASE` | wake phrase for the `--head` voice sensor (default Jill, or `CW_WAKE_WORD`) |
| `--world` / `--world-size` / `--world-pos` / `--world-player` / `--world-characters` | launch the shared walkable world ([shared-world.md](shared-world.md)); drops the fac-* tools. Exclusive with `--factorio` |
| `--factorio` | select the Factorio factory as the embodiment (drops the world-* tools). The fac-* tools are shelved, so this currently has no tools to select |
| `--telegram` | Telegram DM bridge (`TELEGRAM_BOT_TOKEN`, `TELEGRAM_ALLOWED_CHAT_IDS`) |
| `--ui` / `--ui-port` | legacy FastAPI web UI on :3000 (OODA-era display; of limited use in chat mode) |
| `--image-server` | prestart the local text-to-image backend so `generate-image` is warm |
| `--browser CMD` | browser command for widget windows |
| `--characters NAME...` / `--list-only` | select / list characters |
| `--debug` | verbose logging (same as `CWB_DEBUG=1`) |

To run two scenarios at the same time, give one of them a top-level `port_offset`
(`scenarios/draconia.yaml` uses 10). It then has its own message bus, and the
canvas and resource browser use their usual ports plus the offset. `--affect` and
`--outputs` are refused with it. The world server, the head and `--ui` are not
moved; `--ui` has `--ui-port`.

The top-level key `post_turn_workers` (default 2) is how many jobs may run at once
after turns, such as saving memories, for all characters of the scenario together.

## Logs

`logs/character_launcher.log` plus per-surface logs under `logs/`;
autonomous-fire events append to the character's `autonomy.jsonl`.
