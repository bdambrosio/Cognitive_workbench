---
name: exec-script
description: Run a bash/shell script, or write code and execute it — sandboxed, with a persistent scratch directory, scientific Python, and a headless browser (Playwright, from Python) to screenshot a page you built. Read-only elsewhere, no network.
args:
  script: required string — the bash script text to execute
---

# exec-script

Run an arbitrary bash script via `bash -c` inside a bubblewrap sandbox, with
the repo root as the working directory. Returns stdout + stderr as a single
text observation.

Two things it is for: **inspecting** (read the source, check what commit the
working tree is on) and **computing** — writing a program, running it, fixing
it, and either handing back its output or the program itself.

## Where you can write

`$SCRATCH` is a directory that is yours and **persists between calls**. Write
a program there, run it in the next call, edit it in the one after. It is the
only durable writable path.

```json
{"thought": "compute the root numerically", "tool": "exec-script", "script": "cat > $SCRATCH/solve.py <<'EOF'\nfrom scipy import optimize\nimport numpy as np\nprint(optimize.brentq(lambda x: np.cos(x) - x, 0, 1))\nEOF\npython3 $SCRATCH/solve.py"}
```

`/tmp` is also writable but is wiped when the script exits — use it for
intermediates you don't need again, and `$SCRATCH` for anything you'll come
back to. To hand back code you wrote, `cat` it: the whole observation reaches
the loop.

## What the sandbox gives you

The script is not reviewed or approved — it is contained.

- **The repo, read-only.** cwd is the project root, so `git log`, `grep`,
  `find`, `wc` over the source all work. Writes anywhere in the tree fail
  with "Read-only file system" — that is expected, use `$SCRATCH`.
- **Python 3.13 with numpy, scipy, pandas, sympy, matplotlib, pillow,
  pytest, torch (CPU only), sentence_transformers, fastapi, uvicorn and
  requests.** Plain `python3` is already that interpreter. Also `gcc`,
  `jq`, `bc`. No `node`.
- **A headless browser** (Chromium, driven from Python with `playwright`),
  for looking at a page you wrote. See "Seeing a page you built" below.
- **No network.** `pip install` will not work, and neither will fetching —
  use `fetch-text` / `tavily` / `search-web` for anything off-machine.

## When a scenario narrows the sandbox

A scenario (or a workflow runner) may set `exec_scope`: the paths bound
read-only, the paths bound writable, and paths masked inside them. Then
only those paths exist, each at its usual absolute path; cwd is the first
read path instead of the repo root, and a masked directory is empty. The
claims-review runs use this to show an auditor or reviewer only the
materials under review.

## What you cannot observe from in here

The sandbox has its own empty network and process namespaces. Commands that
ask about the machine do not fail — they return confident, well-formed,
**wrong** answers:

- `ss -tulpn` / `netstat` show **no listeners**, on a host with dozens. Do
  not conclude from this that a server is down.
- `ps aux` sees only the script itself, not the host's processes.
- `ip addr` shows only `lo` — no real interfaces, no LAN address.
- `journalctl` finds no journal; `sudo` cannot run at all.

So this tool can tell you what the *code* says and what a *computation*
yields, but nothing about what is currently running on this machine. For
that, ask, or use a tool built to read the live host.
- **No `$HOME` and an empty environment** — no API keys, no dotfiles, no ssh.
- 120-second timeout.

If bubblewrap is unavailable the tool refuses to run rather than falling back
to an unsandboxed shell.

## Notes

- Use focused single-purpose scripts; avoid pipelines that mix actions you
  don't both need to see results from.
- Prefer `fetch-text` / `obsidian` / `check-email` for tasks they cover —
  `exec-script` is the catch-all for what they don't.
- It cannot change the repo, only `$SCRATCH`. If a task needs a source file
  edited or a service touched, this is the wrong tool.
- A plot or screenshot saved to `$SCRATCH` comes back only as text here. To
  see it, call `view-image` with its path.

## Seeing a page you built

Open the page from a `file://` path, press keys if it takes them, and save a
screenshot to `$SCRATCH`; then look at it with `view-image`. All in one
script; nothing keeps running after it ends.

```json
{"thought": "check the game draws and moves", "tool": "exec-script", "script": "python3 - <<'EOF'\nimport os\nfrom playwright.sync_api import sync_playwright\nwith sync_playwright() as p:\n    page = p.chromium.launch().new_page(viewport={'width': 800, 'height': 600})\n    page.goto('file://' + os.environ['SCRATCH'] + '/game/index.html')\n    page.screenshot(path=os.environ['SCRATCH'] + '/before.png')\n    page.keyboard.down('ArrowLeft'); page.wait_for_timeout(500); page.keyboard.up('ArrowLeft')\n    page.screenshot(path=os.environ['SCRATCH'] + '/after.png')\nEOF"}
```

Then `{"tool": "view-image", "path": "before.png"}` and the same for
`after.png`. `page.on('console', lambda m: print(m.text))` before `goto`
prints the page's console messages, including its errors.
