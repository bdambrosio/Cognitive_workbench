# Jill: longer, more complex tasks while staying responsive at the CLI

Status 2026-11-27: Bruce accepted the draft; Jill read it whole and accepted
all five steps with amendments (her reply is in her conversation log under
"Claude <- Jill", 21:57 UTC). Her amendments are marked *(Jill)* below.
Nothing is built. Each step still goes to her with its diff.

*Status 2026-11-29 (added after the fact; the text below is the plan as
accepted).* Steps 1–4 landed: Step 1 dc1c15a6, Step 2 784382a2, Step 3
fe401439, Step 4 0c94f069 and 6cdf917a; the merged diffs are beside this
file. As built, it differs from this plan in four ways:
- The Step 1 model-call gate in `_ChatBackend` (workers wait during a
  person's call, at most two at once) was **not built**; `src/chat/backend.py`
  has no gate.
- The leg limit is a hard cap: at most 4 legs, and a dispatch asking for more
  is refused (`src/chat/background.py`), not "4 unless the dispatch gives
  another number".
- Step 3's `workspace: <folder>` became `folder`, and the task's `work/`
  became `scratch/<character>-worker-<label>/`.
- Jill's CPU-time limit was built as a systemd-run scope (16 GB memory, 256
  tasks, 5 minutes of wall clock).

Step 5 (fires that start tasks) is not built.

## Context

Today's research worker showed that work done off Jill's turn thread, by a
disposable worker that reads sources, is useful. The 24-task set in
`measure/jill_tasks/tasks.yaml` shows what is still out of reach: tasks that
need code (5), a plan that lasts across turns or rounds (6), and building
and looking at an artifact (3). Bruce's questions: how do we get code
execution, isn't `yield` supposed to give persistence, and what does the
architecture look like if she is to pursue long tasks and still answer
promptly.

Three explorations of the code (2026-11-27) give the facts below. Items
marked *inference* were read from code paths, not observed running.

### What `yield` is today

- It creates a one-shot concern whose instruction is the model's own `next`
  text. That string is the only state built to carry over. Working log,
  `$stepN` results and background results are not attached.
- A chain is capped at four ReAct runs (`_CONCERN_SUCCESSOR_MAX_DEPTH = 2`,
  `src/chat/concerns.py:182`), about 64 actions. At the cap the remainder is
  dropped.
- Every continuation runs **on the turn thread**. A person's message waits
  behind it, and Esc is refused during it.
- Each hop passes an LLM triage that can defer it by an hour. One
  continuation drew 40 triage resets in two days
  (`docs/concerns-status-2026-09-12.md`).
- A yield from a dispatch-result turn or a reminder turn spawns nothing
  (*inference*, `chat_loop.py:2514, 2534`).
- Subagents have no yield. `CodeSubagent` alone can be resumed, once, from a
  persisted log (`subagents/subagent.py`, `continuable`).

So yield does what it was built for, carrying an overflowing turn a little
further. It is not a long-task mechanism, and making it one (a deeper chain)
would make her *less* responsive, because the work stays on the turn thread.

### What keeps her from being responsive

- One thread drains a FIFO inbox (`chat_loop.py:3001-3053`). Nothing gives a
  person's message priority over a tick, a sensor report or a background
  wake.
- A tick can run two concern fires back to back, 16 steps each, with no Esc
  and no check of the inbox between them. No turn has a wall-clock limit.
- Every model call, hers and every worker's, goes to the one local server
  with no client-side limit. The code's own measurement: a 19-token prompt
  took 20.6 s mid-turn against 9.2 s for 9k tokens idle (`backend.py:60-66`).
- The CLI shows nothing about queued messages or running workers.

### What code execution exists

- `exec-script` runs in bubblewrap: no network, repo read-only, a persistent
  `scratch/<name>/`, 120 s limit, no memory or CPU limit, no GPU, text output
  only. No process outlives a call. It is not available to workers.
- The background tool path does not pass `exec_scope`
  (`tools.py:_invoke_tool_outside_turn`). If a worker were given
  `exec-script` as things stand it would see the whole repo with no masks.
- Nothing lets her see a page or image she produced. A tool can return an
  image to the model (`tools.py:355-369`); only `camera-capture` and
  `generate-image` do.

## The architecture

Three layers, each doing one thing. The change is to stop doing work in the
first two.

1. **Conversation: the turn thread.** Short turns. A person's message goes
   first. Jill starts, steers and reads tasks here; she does not carry them
   out here.
2. **Intent: concerns and the schedule.** They decide *when* something should
   advance. A fire becomes a short turn that starts or checks a task, not a
   16-step turn that does the work.
3. **Execution: task runners.** Worker loops on their own threads, each tied
   to a task directory on disk that holds everything needed to continue:
   after a step cap, after a restart, or after she redirects it.

Plus one arbiter: a gate on model calls so that background work yields the
server to a person's turn.

`yield` stays as it is, for a turn that overflows. The worker's equivalent
of yield is a new *leg*: the runner saves the worker's state and starts it
again, without waking Jill, until the task is done, blocked or out of
budget.

### A private workspace for each worker (Bruce, 2026-11-27)

Each worker gets its own freshly made Notes/Collections store, which is
deleted when the worker's task ends. This replaces the `notes.md` file of
the first draft.

Why it fits, from the code:
- The store already exists (`InfospaceResourceManager`,
  `src/infospace_resource_manager.py`): notes, collections, semantic search
  over a collection, and saving to disk.
- It is already scoped by name. `agent_name=<worker name>` puts it in
  `scenarios/<world>/resources/<worker name>/`, apart from Jill's, with no
  change to the constructor.
- The embedding model is one shared instance (`_init_embedder`), so a new
  store costs no model load.
- Most tools were written to put their output in a Note. In chat mode that
  is thrown away by a stand-in (`CapturingResourceManager`,
  `src/utils/chat_tool_stub.py`). A worker would keep it.
- The recorded trap that a Note cannot be removed from a live index
  (memory note `infospace no delete`) does not apply: nothing is deleted
  from a workspace; the whole workspace is.

What it gives a long-running worker:
- **Nothing is lost to truncation.** Today a tool result over 12,000
  characters is cut in the worker's log. With a workspace the whole result
  is a Note; the log shows its start, its id and its size.
- **Results can be passed by name.** A tool argument may name a Note and
  receives its text. Today a worker has to paste text into `assess` or
  `text-find` by hand.
- **Search over what it has gathered**, by meaning, across every Note.
- **Its own notes**: a plan Note and a findings Collection that it updates.
- **A small context at each new leg**: the brief, the worker's own notes and
  an index of its Notes, in place of the whole log.
- **Bruce can watch**: the resource browser can open a worker's store.

Three primitives are added for the worker: `read` (a Note, or part of one),
`search` (the workspace) and `write` (one of its own named Notes).

Lifetime. "Vanishes when the worker terminates" has to mean when its *task*
ends, not when a leg ends, or a multi-leg task would lose its state between
legs. The store saves to disk at each leg, so a restart mid-task can resume
it. When the task ends, two things are kept and the workspace is deleted:
- the report, with each quotation already marked found or not found by a
  check run against the workspace's Notes before deletion;
- the per-leg traces.
The quote check has to run before deletion because the traces will hold Note
ids in place of full text.

Beside the workspace, each task keeps a small directory
`scenarios/<world>/<agent>/tasks/<label>/` holding `brief.md`,
`status.json`, `legs/NN.txt` and `work/` (the sandbox's writable directory).

Two preconditions *(Jill)*, checked by reading the code on 2026-11-27:
- **Embedding from several threads.** The store's own path is safe:
  `_generate_embedding` holds a process-wide `_embedder_lock` around the
  encode call (`infospace_resource_manager.py:1789`). Three calls in her
  turn code use the model directly without that lock (`chat/threads.py:223`,
  `chat/disposition.py:201` and `:382`). That exposure exists today between
  her turn thread, the post-turn pool and the other characters. Step 2 puts
  those three calls under the same lock.
- **A worker's vectors are its own.** Each store object holds its own FAISS
  indexes in memory and its own index files under its own directory. No index
  is shared between stores, so dropping the object and deleting the directory
  removes a worker's vectors and touches no one else's.

### Containers or bubblewrap

Recommendation: stay on bubblewrap for now, and extend it. It already gives
the isolation that matters (no network, read-only repo, masks), and the
analysis and build tasks in the set fit inside it:

- pass a per-task scope (read: a named input folder; write: the task's
  `work/`), and pass it on the background path, which is a fix needed in any
  case;
- a per-call time limit the caller can raise to a stated ceiling, and a
  memory limit;
- for looking at an artifact: the script starts the page or app inside the
  sandbox, drives it with a headless browser, writes a screenshot to
  `work/`, and exits, all in one call. A small `view-image` tool returns
  that file to the model through the existing image slot. No process has to
  outlive a call.

Move to containers when a task needs what bubblewrap cannot give: a process
that persists across calls, network access to install packages, or the GPU
(task R2). Then prefer rootless podman over Docker: the `bruce` account is
in the docker group, which is root (`docs/sentinel-setup.md:176-192`).

The trade, named: without sandbox network access, a package the sandbox
lacks is installed by Bruce into `sandbox_venv` when she asks.

## Steps, in order

Process: this document, once Bruce accepts it as the final draft, goes to
Jill as a whole for negotiation and approval before anything is built. After
that each step is a separate change, proposed to her with its diff under
`docs/jill-review-levels.md`, with its measure written first.

**Step 1. A person goes first.** (level 2)
- Inbox: a message from `HUMAN_SOURCES` is taken before ticks, sensor reports
  and background wakes (`chat_loop.py` run loop).
- An autonomous turn checks between steps whether a person's message is
  waiting and, if so, ends itself the way an interrupted turn ends
  (`react.py:_interrupted_exit`), leaving its concern unserviced so it fires
  again later.
- Model-call gate in `_ChatBackend`: calls from dispatch workers wait while a
  person's turn has a call in flight, and at most two run at once.
- CLI `/status` lists running workers and tasks.
- Workers are never stopped by this step. Only their model calls wait.
- A background wake (dispatch results) is taken after a person's message.
  Results can therefore wait behind Bruce even after every worker has
  finished. That is intended; a background wake is not to be moved ahead of a
  person for promptness *(Jill)*.
- A fire that was cut short must be visible to its re-fire *(Jill)*. An
  interrupted turn already writes its trace, and her own fires are shown to
  later fires as recent reasoning; the diff for this step has to show that
  the re-fire's prompt contains the cut fire's working log.
- Measure: time to first reply for task D2 while three workers run and while
  a concern fire is in progress, before and after.

**Step 2. Workspace, legs and the quote check.** (level 3, stored state)
- A research worker gets a private workspace as described above: every tool
  result stored as a Note, arguments resolved from Note ids, and the `read`,
  `search` and `write` primitives. This applies to single-leg workers too.
- `dispatch` with `run: "research"` takes optional `legs` (default 1). With
  more than one, the runner restarts the worker from its own notes and Note
  index until it responds, asks, or runs out of legs. Reuse `Subagent`'s
  continuation code (`_persist_continuation`, `load_continuation`).
- Before the workspace is deleted, the harness marks each QUOTE in the
  report found or not found in the workspace's Notes.
- The worker can end a leg with a question for Jill; the task waits and she
  is woken once. She answers with a new action, `task`, which also lists,
  reads status, stops and resumes.
- `MAX_JOB_SECONDS` applies to a leg. A task also has its own limits
  *(Jill)*: at most 4 legs unless the dispatch gives another number, 30
  minutes of wall-clock time and 60 model calls in total. At any limit the
  task ends the normal way: the worker reports what it has, the quote check
  runs, the workspace is deleted.
- Her answer to a worker's question is written into the workspace as a Note
  and named at the top of the next leg's prompt *(Jill)*. A question not
  answered within 2 hours is closed: the next leg starts with a line saying
  no answer came and the worker proceeds on its own judgment *(Jill)*.
- `task stop` ends a task the same way as a limit does, so what the worker
  found reaches her in a report *(Jill)*.
- At startup, an unfinished task is reported to her; she resumes or stops it.
- Measure: tasks F1, S1 and R3; a restart mid-task loses nothing; the share
  of quotations marked found; no workspace directory left after a task ends.

**Step 3. Code in a worker.** (level 3)
- A dispatch may name `workspace: <folder>`. That worker gets `exec-script`
  with read access to the folder and write access to the task's `work/`
  only (`resolve_exec_scope`, `src/chat/tools.py:19-67`).
- `exec_scope` is passed on the background path; time and memory limits as
  above.
- Measure: tasks S5 and S6; totals reconcile to the source files and the
  arithmetic is in script output.
- The sandbox call gets a memory limit and a CPU-time limit *(Jill)*.
- Decision for Bruce: whether such a worker also keeps the web tools. Jill's
  view is yes: the script cannot reach the network, and a web request can
  only be made through a tool, which is logged.

**Step 4. Seeing what was built.** (level 3)
- Headless browser inside the sandbox and the `view-image` tool.
- `view-image` returns only a file inside the caller's own work directory
  *(Jill)*.
- Measure: task B1, starting from one command and played by a person.

**Step 5. Fires start tasks.** (level 2)
- Guidance in the concern-fire text: work she expects to need more than 6
  model calls is started as a task; the fire reports and ends. Below that she
  does it in the fire *(Jill: the number is hers, and she asked for a
  number in place of "a few steps")*. A concern can name its task.
- Measure: task R1 over a week; fire turns shorter than before.

Not planned: a deeper yield chain, peer fan-out, more than three workers, a
hosted model for workers.

## Files

- `src/chat/chat_loop.py`: inbox order, startup report of unfinished tasks
- `src/chat/react.py`: check for a waiting person in autonomous turns; `task`
  action
- `src/chat/backend.py`: model-call gate
- `src/chat/background.py`: legs, task directory, worker workspace, `workspace` folder for code
- `src/chat/subagents/subagent.py`, `research.py`: leg continuation; Notes in place of cut observations; `read`, `search`, `write`
- `src/infospace_resource_manager.py`: reused as is (one store per worker name)
- `src/chat/tools.py`: scope on the background path; catalog text
- `src/tools/exec-script/tool.py`, `Skill.md`: limits; correct the stale
  Skill.md (Python 3.13, package list)
- `src/cli.py`, `src/chat/zenoh_io.py`: `/status` additions
- new: `src/tools/view-image/`

## Verification

- Each step's measure above, run on the named tasks from
  `measure/jill_tasks/tasks.yaml` in the live CLI, with tokens and wall time
  recorded.
- Step 1 is checked by timing replies at the CLI, not by tests alone.
- Tests only where a caller can observe the contract: a person's message is
  taken before a queued tick; a worker with `workspace` cannot read outside
  it; a task resumes from its saved workspace after a simulated restart; a
  finished task leaves no workspace directory. Each shown to
  fail without its change.
- A fresh-context review of each diff before it goes to Jill.

## Open choices

1. Order: settled as written. Bruce approved the plan and Jill accepted
   Step 1 first.
2. Between legs: settled. The worker continues on its own and may ask
   (Jill agreed), within the task limits above.
3. Bubblewrap first: Bruce approved; Jill accepted Steps 3 and 4 on that
   basis.
4. Still Bruce's: the task limits Jill proposed (4 legs, 30 minutes, 60
   model calls, 2 hours for an unanswered question) and her threshold of 6
   model calls in Step 5.
