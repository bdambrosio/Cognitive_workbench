# Research projects: a runner for work that takes days

Design, 2026-12-26. Requested by Bruce. First version; run by hand, not by Jill.

## Purpose

Find out what stops Jill's harness from doing a project that lasts days, such as
"look for new programming abstractions in model-written code". A research worker
today stops at 60 steps or 30 minutes, cannot download data, and leaves nothing
for the next worker to continue from. This runner removes those three limits and
changes nothing else: it uses the same local model Jill uses.

## Parts

Code: `workflowsv2/research/`. It imports shared code and edits none of it.

- `method/METHOD.md`: how to do research. The same for every project.
- `projects/<name>/PROJECT.md`: the question, the data, the limits. Written by a person.
- `runner.py`: runs the project as a series of sessions.

One project directory (not tracked by git) holds:

| path | what it is | who can change it |
|---|---|---|
| `PROJECT.md` | the assignment | a person |
| `PLAN.md` | what is done and what comes next | the model, by replacing it |
| `NOTEBOOK.md` | results, negative results, problems | the model, by adding entries only |
| `runs/` | every script with its output, every page read, every model answer | the runner |
| `downloads/` | files fetched from the internet | the download tool |
| `workspace/` | the model's own files, including `REPORT.md` | the model |
| `state.json`, `sessions/` | status, usage, a log of each session | the runner |

## How it runs

It is its own process, not part of Jill's. A session has at most 40 steps or 45
minutes. Each session starts from the files above, not from the last conversation.
It does a piece of work, records it, and leaves a handoff. If the machine stops, the
unfinished session is lost but its runs and notebook entries are kept, and the next
session is told what they were. A systemd user service starts at login and continues
every active project.

## Tools

`search-web`, `semantic-scholar`, `fetch-text` (existing); and:

- `download`: one public http(s) file into `downloads/`. At most 1 GB a file and 5 GB
  a project. Addresses on the home network are refused, including after a redirect.
- `run`: a script in the existing sandbox: no network, sees only this project.
- `ask-model`: one prompt applied to each of several files, each in a fresh call that
  sees nothing else. For blind reading of many solutions.
- `plan`, `record`, `ask-person`, `finish`.

## What the runner enforces

- **Figures.** A notebook entry names the runs it rests on. A program looks for each
  number in those runs' output. An entry with a number that is not there is refused,
  unless the entry lists that number as unchecked, which the notebook then shows. The
  final report is checked the same way against the notebook. This catches invented and
  miscopied numbers. It does not catch a real number given the wrong meaning.
- **Review.** (Added after the first pilot, approved by Bruce.) A handed-in report goes to
  a separate session, under `method/REVIEW.md`, that sees the assignment, the report and
  the evidence, and tries to show the report is wrong. A serious problem sends the project
  back to work with the review. After a second such review the report is delivered with
  its open problems listed. (Until 2026-12-27 it stopped after a third.)
- **Stopping.** It stops when the report is accepted, a question is waiting for Bruce,
  a limit in `PROJECT.md` is reached (sessions, hours, tokens, web searches), or three
  sessions in a row record no result. A negative result counts as a result.

## First project, and how to judge it

The abstraction pilot, on about 10 problems from the Nebius and DeepSeek datasets, on
the local model. Limits: 12 sessions, 8 hours of running, 40 web searches. No hosted
model, so the only charge is for web searches.

Bruce reads the notebook and report and asks:
1. Did it do the pilot, or only write about it?
2. Did later sessions build on earlier ones, or repeat them?
3. Are the figures right? (I check a sample against the runs.)
4. Where did it stop making progress: data, continuity, or the model's judgement?

The same project on DeepSeek 1214 afterwards would separate the model from the harness.

## Left out on purpose

(Jill starting and steering projects was left out at first; she has the
`research-project` tool for it, src/tools_projects/.) Package installation by the
model; parallel sessions; a web page.
