from __future__ import annotations

import logging
from typing import Any
from utils.json_utils import unparseable_action_note
from typing import List
from typing import Tuple
import os
from typing import Dict
from core.background import HUMAN_SOURCES
from typing import Optional
from core.memories import _MEMORY_CATEGORIES
from core.prompts import _cap_turn
from core.prompts import _history_stamp
from datetime import datetime
from datetime import timezone
import uuid

logger = logging.getLogger('chat_loop')


class Words:

    def _fire_text(self, nid: str, text: str, instruction: str, wip: str,
                   finished: bool) -> str:
        """What a turn started by a concern is given as its input."""
        wip_section = (
            f"\n\nPrior work-in-progress from earlier fires of this "
            f"concern (don't redo what's done):\n{wip}" if wip else ""
        )
        # Delivery log rides after WIP: the summary says where the work
        # is, this says what has already gone out. See concerns.
        # _record_surfaced for why the two cannot be one field.
        surfaced_section = self._surfaced_block(nid)
        finished_section = (
            f"The check before this fire judged the work of this concern "
            f"({nid}) finished. First compare the procedure below with the "
            f"work-in-progress. If everything it asks for has been done, "
            f"do not repeat it: retire the concern and tell the user in one "
            f"plain sentence what was closed. If not, carry it out.\n\n"
            if finished else ""
        )
        return (
            f"A concern of mine has fired: {text}\n"
            f"Mode: autonomous\n\n"
            f"Execute the following procedure now and produce the "
            f"appropriate output. If the procedure specifies silence "
            f"under some condition, stay silent.\n\n"
            f"{finished_section}{instruction}{wip_section}{surfaced_section}"
        )

    def _yielded_title(self, next_slice: str) -> str:
        return f"continue work I yielded mid-turn: {next_slice}"

    def _successor_title(self, parent_text: str, parent_id: str, depth: int) -> str:
        return (f"{parent_text} — continuation (depth {depth})"
                if parent_text else f"continuation of {parent_id} (depth {depth})")

    def _wip_text(self) -> str:
        """What the model that rewrites the notes on a concern is told."""
        return (
            "You maintain the work-in-progress (WIP) note for a standing "
            f"concern of the agent {self.character_name}. The concern just "
            "fired an autonomous work loop. Rewrite the WIP as a running "
            "summary of accumulated findings and open threads that the "
            "NEXT fire should know: what's been established, what's "
            "pending, what to not redo. Drop items that are stale or "
            "resolved. If this fire left a genuine unfinished arc — a "
            "lead worth pursuing, a question raised but not answered, "
            "work blocked on something — end the WIP with one line "
            "starting exactly 'NEXT: ' stating the single most promising "
            "next step. If nothing is genuinely pending, omit the NEXT "
            "line entirely — do not invent one. Then end with one line "
            "starting exactly 'EXPECT: ' — one sentence saying what you "
            "expect to find on this concern's dimension the next time it "
            "is looked at, so a later look can tell whether something "
            "changed. Always present, last line. Max 200 words. Output "
            "the WIP text only — no preamble, no headers."
        )

    def _unreadable_note(self, truncated: bool) -> str:
        return unparseable_action_note(truncated)

    def _yield_without_words(self, next_slice: str) -> str:
        return f"(continuing in the background: {next_slice})"

    def _omitted_tool(self, tool: str) -> str:
        return f"ERROR: {tool!r} is not one of your tools"

    def _unknown_tool(self, tool: Any) -> str:
        # Tool list shown to the model on bad emission. Built-ins
        # are stable; the discovered set comes from the registry.
        builtin = ["process_text", "recall", "inspect", "security",
                   "justify", "concern-state", "retire", "revise", "note", "collection", "memory",
                   "dispatch", "research", "task",
                   "actions", "display", "respond"]
        if self._get_external_repo() is not None:
            builtin.insert(builtin.index("inspect") + 1, "inspect_external")
        if getattr(self, '_peers', None):
            builtin.insert(builtin.index("display"), "agent-say")
        if (getattr(self, '_current_turn', None) or {}).get('kind') == 'user':
            builtin.insert(builtin.index("display"), "mint")
        # Omitted tools must not appear here either — this branch is
        # exactly where an omitted tool lands, and listing it back
        # would invite the retry it was dropped to prevent.
        _omitted = set(getattr(self, '_omitted_tools', None) or [])
        discovered = sorted(set(self._discovered_tools) - _omitted)
        avail = ", ".join([b for b in builtin if b not in _omitted] + discovered)
        return f"ERROR: unknown tool {tool!r}; available: {avail}"

    def _build_react_tool_catalog(self) -> str:
        """Build the numbered tool list shown in the ReAct system prompt.
        Conditionally includes inspect_external — and the bound external
        repo path — only when an external_repo is currently bound.
        The `yield` action (intentional multi-loop continuation) is
        offered on every turn: autonomous fires continue via a successor
        concern; user turns spawn a fresh agent_concern carrying the
        remainder, so user-assigned work continues without prodding. Tools
        whose name appears in self._omitted_tools (set per scenario via
        chat.omitted_tools, used by the cspred bench cf-cells) are
        filtered out so the affordance representation matches what is
        actually invokable. Numbers shift accordingly; the model handles
        all layouts fine."""
        external_repo = self._get_external_repo()
        tools: List[Tuple[str, str]] = [
            ("process_text",
             "`{\"thought\": \"<one terse sentence>\", \"tool\": \"process_text\", \"source\": <string|$stepN>, \"instruction\": <string>}` — "
             "LLM pass over text in context. Use to formulate queries, render results in your voice, extract info."),
            ("recall",
             "`{\"thought\": \"<one terse sentence>\", \"tool\": \"recall\", \"query\": <string>}` — "
             "READ-ONLY active recall over your own memory: full reasoning trace, conversation history, "
             "current companion model, current discourse state, log of persisted memories. Use when the "
             "user asks about prior turns ('what did we discuss?', 'you mentioned X earlier'), your "
             "earlier reasoning, or persistent state that may not be in your current prompt. The query "
             "is opaque to you — a subagent reads the files and returns a synthesized answer in `$stepN`. "
             "Read-only. Memories are written by reflection after the turn; the log it reads also holds "
             "memories since superseded or retired."),
            ("inspect",
             "`{\"thought\": \"<one terse sentence>\", \"tool\": \"inspect\", \"query\": <string>, "
             "\"continue\": <id, optional>}` — "
             "query your own codebase. A separate subagent (geofenced read-only to the repo root — `src/`, "
             "`docs/`, `tests/`, `measure/`; list/read/grep primitives) navigates the tree and returns a "
             "synthesized answer with file:line citations. Use when the user asks how you work, where something "
             "is implemented, what a module does, to read a design doc, or to verify a claim about your own "
             "code. **Named paths are fair game**: a request to read a specific file under the repo root "
             "(`docs/foo.md`, `measure/README.md`, `src/chat/bar.py`) belongs here — put the path in the query "
             "(e.g. \"read docs/learned-disposition-design.md and summarize it\"). This is the ONLY tool for "
             "paths under your own repo"
             + ("; `inspect_external` reaches a different tree entirely and cannot see them"
                if external_repo is not None else "")
             + ". Otherwise phrase as a natural-language question (e.g. \"where is the ReAct dispatch "
             "defined?\"). An answer that ends with a continuation id was cut by the "
             "subagent's step cap; calling again with that id in `continue` resumes that "
             "request for another round of steps, once, instead of asking afresh."),
        ]
        if external_repo is not None:
            tools.append(("inspect_external",
                "`{\"thought\": \"<one terse sentence>\", \"tool\": \"inspect_external\", \"query\": <string>, "
                "\"claims\": [<int>, ...], \"continue\": <id, optional>}` — "
                f"query the external project repo currently bound to this session: `{external_repo}`. "
                "`claims` is optional: when the query gathers evidence for enumerated claims, list their ids "
                "and the record of this request is filed under them. "
                "Same primitives as `inspect` (list/read/grep), different geofence — this is reading an external "
                "codebase as documentation, not introspection of your own substrate. Use ONLY when the user asks "
                "questions about THAT project (its code, README, structure, behavior). It cannot see your own "
                f"repo: a path like `docs/x.md` resolves under `{external_repo}` and will simply be missing — "
                "if the user names a file that is part of YOUR substrate, use `inspect` instead. Phrase as a "
                "natural-language question (e.g. \"how does this project structure its modules?\", "
                "\"what does the README say about installation?\", \"where is the main entry point?\"). "
                "An answer that ends with a continuation id was cut by the subagent's step cap; "
                "calling again with that id in `continue` resumes that request for another round "
                "of steps, once, and keeps it filed under the claims of the first call."))
        tools.append(("security",
            "`{\"thought\": \"<one terse sentence>\", \"tool\": \"security\", \"query\": <string>}` — "
            "investigate LAN state or local host security state. A separate subagent (read-only typed "
            "primitives: nmap host discovery + service scan, ss/ip for TCP+UDP sockets/routes/arp/interfaces "
            "with targets restricted to RFC1918 ranges; host probes for processes, logins, ssh auth failures, "
            "privilege events, SUID files, cron/systemd persistence points, user-level persistence "
            "(autostart, user units), accounts, authorized SSH keys, sshd config, containers, pending "
            "upgrades, the unattended-upgrades log, installed package versions; baseline diffing of SUID "
            "files / listening sockets / accounts / autostart / enabled units against the last stored "
            "snapshot; and — where a fenced sudoers entry is installed — the firewall ruleset, listener "
            "process attribution, and AppArmor detail) runs the probes and returns a synthesized answer. "
            "Use for LAN hosts, what's listening and what's exposed to the network, signs of intrusion or "
            "unexpected host activity, persistence-point review, and patch posture. No traffic capture, no "
            "root-only rootkit scanners. Phrase as a natural-language question (e.g. \"what hosts are on my "
            "LAN at 192.168.1.0/24?\", \"any signs of intrusion in the last day?\", \"what's listening on "
            "0.0.0.0 and does the firewall allow it?\")."))
        tools.append(("justify",
            "`{\"thought\": \"<one terse sentence>\", \"tool\": \"justify\", \"turn_seq\": <int, optional>}` — "
            "READ-ONLY provenance audit of one of your own replies in this conversation. Returns that "
            "reply's factual claims, each typed by grounding (retrieved / memory / user_asserted / context / "
            "inferred / model_prior) with the recorded evidence resolved: search sources with URLs, recalled "
            "memory notes with dates, the user's own words. Use when the user asks you to justify or source "
            "what you said ('justify your response', 'why should I believe that?', 'where did that come "
            "from?'). "
            "Omit `turn_seq` for your most recent reply — the normal case. Each reply is displayed to the "
            "user with its turn number, so they can name an OLDER one ('justify 2393', 'justify what you "
            "said in 2384'): pass exactly the number they gave. NEVER pass a number you inferred, "
            "remembered, or read off a memory note. If they refer to an earlier reply without giving a "
            "number, ASK which turn number rather than guessing — a trail for the wrong turn is real, "
            "well-formed, and about the wrong text, which is worse than no trail. The audit names the "
            "question it is answering; if that does not match what the user asked about, say so and stop "
            "instead of presenting it. NEVER reconstruct a provenance trail from recall or "
            "conversation memory — a remembered paraphrase is not a trail, and presenting one as "
            "justification defeats the audit. Present the returned "
            "trail faithfully: cite only the evidence it contains, never attribute sources to the original "
            "reply that the trail does not record. "
            "The source URLs and the verbatim quotes ARE the deliverable — a reply that describes evidence "
            "instead of naming it ('a comparative study', 'an academic analysis', 'a report on fatalities') "
            "is not a provenance reply at all. Carry each cited source's URL into your answer, and the quoted "
            "span for the claims that turn on one; the user has to be able to check them. "
            "Attribute at the granularity the trail records and no finer: when several claims cite ONE "
            "blended search step, say they came from that search over the sources it lists — do NOT pair "
            "individual claims to individual sources unless the trail records that pairing, and never name a "
            "source the trail does not contain. A quote is verbatim against the tool observation, which for a "
            "search step is a synthesis over its sources rather than the sources themselves — say so plainly "
            "instead of implying you read the primary documents. "
            "Report the grades as given and do NOT explain them: they are computed deterministically from "
            "grounding plus tags, so any rationale you offer for why something is graded as it is would be "
            "invented. Say plainly when a claim is model_prior (your "
            "background knowledge) or inferred rather than retrieved. Then AUDIT the trail before replying: "
            "each claim carries an ordinal grade (sourced > probable > unverified > suspect) and any "
            "'Audit note:' lines name specific checks for the weaknesses found — perform those checks with "
            "tools in this same turn, prioritizing the weakest link (e.g. verify a volatile model_prior "
            "fact; re-probe a negation drawn from an inadequate query). "
            "Report what you verify as a check performed now, separate from the recorded trail — "
            "and if it contradicts the original reply, lead with the correction rather than defending the "
            "reply. If justify returns EMPTY, relay the stated reason honestly."))
        # Auto-discovered tools from src/tools/ (each exposes react_invoke).
        # Rendered between the built-in subagents and the display/respond
        # actions so the prompt's tool ordering matches its mental model:
        # think (process_text) → recall/inspect/security → real-world tools
        # (search-web, fetch-text, calculate, …) → present (display) →
        # finish (respond).
        for _name, _meta in self._discovered_tools.items():
            tools.append((_name, self._render_discovered_tool_entry(_name, _meta)))
        # Agent-to-agent messaging — only when the scenario has co-resident
        # peers (launcher injects config['peers'] from the character list).
        peers = getattr(self, '_peers', None) or []
        if peers:
            tools.append(("agent-say",
                "`{\"thought\": \"<one terse sentence>\", \"tool\": \"agent-say\", "
                "\"to\": <agent name>, \"text\": <string|$stepN>}` — "
                f"send a message to a co-resident agent (available: {', '.join(peers)}). "
                "Non-terminal — the loop continues; follow with `respond` (or a silent "
                "exit on autonomous runs) as usual. The peer processes your message as "
                "its own turn; its reply, if any, arrives LATER as a new turn from that "
                "agent's name — never wait for it inside this loop. Use agent-say to "
                "INITIATE contact, delegate, or ask a peer something. When you are "
                "ANSWERING a turn that came FROM an agent, just use `respond` — it is "
                "delivered back to that agent automatically; agent-say would "
                "double-send. Exchanges carry a hard hop budget, so long ping-pong "
                "conversations get cut off: make each message complete and "
                "self-contained rather than chatty."))
        # Self-minted concerns (2026-09-10, agreed with Jill). Offered in every
        # turn since 2026-09-22, fires included; live since 2026-10-04.
        from core.concerns import (_MINT_RHYTHM_MIN_HOURS, _MINT_RHYTHM_MAX_HOURS,
                                   _PERSONAL_CONCERN_CAP, _PERSONAL_CONCERN_LIFETIME_RHYTHMS)
        tools.append(("mint",
            "`{\"thought\": \"<one terse sentence>\", \"tool\": \"mint\", "
            "\"text\": <one sentence>, \"instruction\": <string>, \"rhythm_hours\": <number>, "
            "\"personal\": <true, optional>}` — "
            "make something you noticed into a standing concern of your own. Use it when "
            "something snags mid-turn that the user did not ask about and that is worth "
            "following later: a thing that does not add up, a connection to earlier work, a "
            "question you want answered for its own sake. `text` is the interest in one "
            "sentence, as it will read in your prompt. `instruction` is what to do when it "
            "fires, written so a later run can act on it and tell whether it is settled: "
            "'check whether X still holds' rather than 'keep an eye on X'. `rhythm_hours` is "
            f"how often it fires, {_MINT_RHYTHM_MIN_HOURS} to {_MINT_RHYTHM_MAX_HOURS}. "
            "A concern too near an existing one revives that one instead; the population "
            "cap can refuse. One mint per turn. Set `personal` to true, and only you decide "
            "this, when the concern is something about the user's life that you want to "
            f"return to later. A personal concern has its own cap of {_PERSONAL_CONCERN_CAP} and "
            "does not count toward the other. It is shown in your prompt on every turn. When "
            "it fires, raise the thread only if the moment suits, and otherwise leave it. "
            "Retire it once you have raised the thread, whether in a fire or in conversation; "
            f"unretired, it is closed {_PERSONAL_CONCERN_LIFETIME_RHYTHMS} rhythms after its "
            "creation. Non-terminal — the loop continues."))
        # Read-only view of the live concern collections (2026-09-15, Jill's
        # proposal). Every turn, autonomous fires included: that is where the
        # agent reasons about its own queue.
        tools.append(("concern-state",
            "`{\"thought\": \"<one terse sentence>\", \"tool\": \"concern-state\", "
            "\"collection\": \"agent\"|\"user\"|\"both\", \"by_id\": <Note_N>, "
            "\"status\": \"active\"|\"satisfied\"|\"any\", \"has_instruction\": <bool>, "
            "\"min_activation\": <number>, \"seed\": <bool>}` — read your live concern "
            "collections, the same notes your prompt block is built from, with every field "
            "the block leaves out: the whole population against the cap, activation, seed "
            "or non-seed, whether a concern carries an instruction and can fire, rhythm, "
            "last fire, and for one `by_id` the instruction, wip and provenance in full. "
            "Every argument is optional; the default is the active agent concerns, highest "
            "activation first. Read-only: it changes nothing. Non-terminal — the loop "
            "continues."))
        # Retire by id (2026-10-30, agreed with Jill): the only way an agent
        # concern is abandoned from inside the loop.
        tools.append(("retire",
            "`{\"thought\": \"<one terse sentence>\", \"tool\": \"retire\", "
            "\"concern_id\": <Note_N>, \"reason\": <one sentence>}` — stop one of your "
            "active concerns for good: it no longer fires or revives, and is deleted "
            "after a week. Take the id from `concern-state`, never from memory. A "
            "concern you made with `mint` (`self_minted: True` in concern-state by_id) "
            "you may retire on your own judgement. Any other concern you may retire on your "
            "own judgement once everything it asks for has been done, in this turn or an "
            "earlier one. That includes follow-up work the system made from a turn that ended "
            "unfinished; for a message that did not reach another agent, done means "
            "delivered, not written. The reason you give "
            "says what was done. A watch that has found nothing yet is not done. "
            "Otherwise retire it only after the user has agreed to drop it: propose it in "
            "words first. Seed concerns and checks of your own claims "
            "are refused; user concerns are not yours to retire. The "
            "observation names the concern retired; check it is the one you meant. "
            "Non-terminal — the loop continues."))
        # Changing a concern through the concern rules (2026-12-02, Bruce's
        # request, agreed with Jill). chat/notes.py says what each kind of
        # concern allows.
        tools.append(("revise",
            "`{\"thought\": \"<one terse sentence>\", \"tool\": \"revise\", "
            "\"concern_id\": <Note_N>, \"text\": <one sentence>, \"instruction\": <string>, "
            "\"rhythm_hours\": <number>, \"wip\": <string>, \"context\": <string>, "
            "\"reopen\": true, \"reason\": <one sentence>}` — change one of your concerns. "
            "Give `concern_id` (from `concern-state`, never from memory), `reason`, and only the "
            "fields to change. On your own non-seed concerns: `text`, `instruction`, "
            "`rhythm_hours` (" + f"{_MINT_RHYTHM_MIN_HOURS} to {_MINT_RHYTHM_MAX_HOURS}" + "), "
            "`wip` (an empty string clears it), and `reopen` for one you retired or that was "
            "satisfied; the population cap applies to a reopen. On a seed concern only `wip`: "
            "its text, instruction and rhythm come from the scenario file, so propose a change "
            "to the user in words. On a user concern only `context`: it is your model of the "
            "user, and its text is theirs. System-spawned concerns cannot be revised. Every "
            "change is logged with what it replaced. Non-terminal — the loop continues."))
        # Correcting her memories (2026-12-02, agreed with Jill):
        # chat/notes.py _run_memory; the flag comes from memories.py.
        tools.append(("memory",
            "`{\"thought\": \"<one terse sentence>\", \"tool\": \"memory\", "
            "\"op\": \"supersede\"|\"retire\"|\"keep\"|\"restore\", \"id\": <Note_N>, "
            "\"by\": <Note_N>, \"reason\": <one sentence>}` — correct one of your memories. "
            "`supersede` (id, by): the memory `by` replaces `id`. `retire` (id): `id` was "
            "wrong and nothing replaces it. `keep` (id): a memory shown as `[flagged]` still "
            "holds; clears the flag. `restore` (id): undo a supersede or retire. A superseded "
            "or retired memory is no longer recalled. `reason` is required and says what was "
            "wrong or what replaced it; that you would rather not have a memory is not a "
            "reason. This covers memories about the user too. Find ids with `note` search, "
            "scope memories, or from a `[Note_N]` tag in your recalled memories. Every change "
            "is logged with the state it replaced. Non-terminal — the loop continues."))
        # Her own Notes and Collections (2026-12-02, Bruce's request, agreed
        # with Jill): a store of her own, chat/notes.py.
        from chat.notes import NOTE_MAX_CHARS, NOTE_CAP
        tools.append(("note",
            "`{\"thought\": \"<one terse sentence>\", \"tool\": \"note\", "
            "\"op\": \"create\"|\"read\"|\"update\"|\"delete\"|\"search\"|\"list\", "
            "\"name\": <string>, \"text\": <string|$stepN>, \"collections\": [<name>, ...], "
            "\"query\": <string>, \"collection\": <name>, "
            "\"scope\": \"mine\"|\"concerns\"|\"memories\", \"id\": <Note_N>, "
            "\"reason\": <one sentence>}` — "
            "your own Notes: text you keep on purpose and come back to by name, such as a "
            "working paper, a list, or the state of something you are following. They are not "
            "in your automatic memory recall; you reach them with this tool. "
            "`create` (name, text, optional collections to put it in) refuses a name that "
            "exists; `update` (name, text) replaces the whole text; `read` (name); "
            "`delete` (name, reason) keeps a copy in a graveyard file; `list` (optional "
            "collection) shows each Note's size and when it was last read and written, least "
            "recently used first. `search` (query, optional collection) returns the passages "
            "nearest in meaning, with the Note's name. "
            f"A Note holds at most {NOTE_MAX_CHARS:,} characters; you can keep {NOTE_CAP} "
            "Notes, and when that is full you choose one to delete. "
            "With `scope` \"concerns\" or \"memories\", `search` and `read` (by `id`) look "
            "at your concerns or your memories instead, read-only; change a concern with "
            "`revise`. Non-terminal — the loop continues."))
        tools.append(("collection",
            "`{\"thought\": \"<one terse sentence>\", \"tool\": \"collection\", "
            "\"op\": \"create\"|\"add\"|\"remove\"|\"read\"|\"delete\"|\"list\", "
            "\"name\": <string>, \"description\": <string>, \"note\": <note name>, "
            "\"reason\": <one sentence>}` — group your own Notes. `create` (name, description); "
            "`add` and `remove` (name, note) put a Note in or take it out, and the Note itself "
            "stays; `read` (name) shows the description and each member with its start; "
            "`delete` (name, reason) removes the Collection and keeps its Notes; `list`. "
            "Every Note is also in the Collection 'all', which cannot be changed. A Note can be "
            "in several Collections. `note search` with `collection` searches one of them. "
            "Non-terminal — the loop continues."))
        # Background work (2026-10-01, agreed with Jill): an existing tool run
        # on a thread, its result delivered into the next turn.
        no_inspect = 'inspect' in (self._omitted_tools or [])
        tools.append(("dispatch",
            "`{\"thought\": \"<one terse sentence>\", \"tool\": \"dispatch\", "
            "\"label\": <short name>, \"run\": "
            + ("" if no_inspect else "\"inspect\"|") + "\"search-web\"|\"research\", "
            "\"query\": <string>, \"tools\": [<tool name>, ...] (optional, research only), "
            "\"legs\": <1 to 4> (optional, research only), "
            "\"folder\": <path> (optional, research only), "
            "\"done_when\": <string> (optional, research only), "
            "\"measure\": <command> (optional, needs folder), "
            "\"rubric\": <string> (optional, needs measure)}` — "
            + ("run `search-web` or `research`" if no_inspect
               else "run `inspect`, `search-web` or `research`")
            + " in the background and carry on with this turn. "
            "`research` is a separate worker with no memory of this conversation: it gets only "
            "the query, so the query must say what to find, from which kind of source, and for "
            "what period, and when a person asked the question, include it in their own words. "
            "Anything you found or chose yourself before dispatching, such as a figure, a "
            "conclusion or a list of topics, goes in the query only under the heading "
            "\"Unverified leads:\", for the worker to check. Findings from an earlier "
            "worker's report may be given with their quotations and sources, as that report's findings. "
            "It works in legs of 12 steps and runs one leg unless you give "
            "`legs`. With more, when a leg runs out of steps the next starts from the "
            "worker's own notes, without waking you, up to `legs` legs, 30 minutes and 60 "
            "steps in all; give more than one for a question that needs several sources "
            "read. Its tools: "
            + ", ".join(self._research_tool_names()) + ". All of them only read or compute, "
            "except that `obsidian` can also write: a worker's notes go to "
            "`CW/<your name>-worker-<label>/` in the vault, not to your own area. `tools` "
            "narrows the list for one worker. The label of a research dispatch is the "
            "worker's name, so it may contain only letters, digits, hyphens and "
            "underscores. It reports findings as claim, exact quotation and source, then what it "
            "could not verify and what it did not reach. Under the report a program adds a "
            "QUOTE CHECK: each quotation compared with the text the worker's tools returned, "
            "marked found or NOT FOUND. With `folder`, the worker can also run code: it gets "
            "`exec-script` in a sandbox that shows it that one folder, read-only, and a "
            "directory of its own to write in, with no network and nothing else of the "
            "checkout. The folder must be one your own exec-script can read. Use it for "
            "work on data files, where the figures must come from a script, and for "
            "building a page or small app: such a worker also has a headless browser and "
            "`view-image`, so it can take a screenshot and look at it. What it "
            "writes is kept in `scratch/<your name>-worker-<label>/`. "
            "`done_when` is the condition for the work to count as finished. The worker "
            "works toward it and gives no verdict on it. Under the report the harness "
            "repeats the condition next to the QUOTE CHECK count, or, for bench work, "
            "next to what its own run of the measure printed. The verdict is yours to "
            "give: met, partly met or not met. Take each thing the condition asks for "
            "in turn and judge it from what the report contains (its findings, "
            "quotations, files and GAPS) and from those harness lines. A statement by "
            "the worker that the condition is met is not evidence that it is. Where the "
            "condition asks for a source, for a quotation, or for a figure taken from a "
            "source, a quotation marked NOT FOUND does not count toward it. For bench "
            "work the measure checks only what its command tests; anything else the "
            "condition asks for rests on the worker's word, and your verdict says "
            "which parts those are. When a person "
            "asks you to research something and says when it is done, run it as a "
            "research dispatch, give their condition as `done_when` in their own words, "
            "and choose the legs for the size of the job. A task does not go on by "
            "itself when its condition is not fully met. If more is worth doing, dispatch again with what "
            "the report found and what is still missing in the query: the new worker "
            "starts without the earlier worker's notes. Tell the person your verdict and "
            "the reason for it. "
            "`measure` makes it bench work: improving files in `folder` against a "
            "command the person gives, such as a benchmark, a test run or a script that "
            "takes screenshots. A measure reads the files to measure from the directory "
            "named by $TARGET and names its own script by its place in the folder, for "
            "example `python3 bench.py $TARGET/terrain.py`. Every run of it, including the "
            "run on the worker's copy, starts in the folder: the worker copies the whole "
            "folder to its own directory and measures the original with TARGET set to "
            "the folder and its copy with TARGET set to that directory. A script named "
            "under $TARGET (`$TARGET/bench.py`) would be the worker's copy of it. Give the "
            "person's measure as `measure` exactly as they wrote it, as with `done_when`: "
            "do not add a `cd` or change any path in it. If it does not read $TARGET, or "
            "names its script under $TARGET, tell the person and ask them to change it "
            "rather than changing it yourself. Write a measure yourself only when the "
            "person asks you to. The worker changes only what the query allows, and "
            "reports BASELINE, RESULT, FILES, CHANGES and GAPS in place of findings. Put "
            "what may change in the query. When the task ends the harness runs the "
            "command again on the worker's files and adds what it printed (the baseline "
            "is the worker's own run and is not run again), and a CHANGE LIST of the "
            "files and functions that differ. A command must finish within 5 minutes, "
            "or neither the worker nor the harness can run it; say so to the person if "
            "their measure would take longer. `rubric` is for quality that a person "
            "judges, such as how a game looks: a separate model call, not the worker, "
            "applies it to what the command printed and to the images it wrote under "
            "$SCRATCH (images written anywhere else are not found). Before "
            "a bench result is merged anywhere, someone reads its diff: you, a fresh "
            "review or the person, because a measure cannot show a change that works "
            "only for the case it measures, such as a hard-coded constant. "
            "A worker with a further leg still to run may end a "
            "leg with a question for you; it then waits, and you answer with `task`. "
            "It returns at once. Results are held until every dispatch you have running has "
            "finished; then each result, or its failure, is put "
            "in the input of your next turn of any kind under 'Background results', tagged "
            "with the label and the query, and is shown there once only. Give each dispatch "
            "a label you will recognise later; a label still running cannot be reused. At "
            "most three run at once. The result is a tool's output, not your own reasoning: "
            "check it as you would any other observation. Non-terminal — the loop continues."))
        # Research inside the turn, and the control of research tasks
        # (2026-11-27, agreed with Jill).
        tools.append(("research",
            "`{\"thought\": \"<one terse sentence>\", \"tool\": \"research\", "
            "\"query\": <string>, \"tools\": [<tool name>, ...] (optional)}` — "
            "the same worker as a research dispatch, run inside this turn: the turn waits "
            "for it: one leg of 12 steps, and after 3 minutes it is told to report (a tool "
            "call already under way finishes first). Use it when your reply will "
            "state a figure, a quotation or what a document says, and you have not read "
            "that source in this turn: the worker reads the source and its report carries "
            "the QUOTE CHECK. `search-web` returns a model's summary of sources and is "
            "not a substitute for that. For a question with several independent parts, "
            "or one that needs more than a few minutes, dispatch workers instead and "
            "tell the person you will report when they finish. For a fact you can state "
            "from the prompt or from this turn's observations, use neither. The worker "
            "gets only the query; what may go in it is as for a research dispatch. Non-terminal — the loop continues."))
        tools.append(("task",
            "`{\"thought\": \"<one terse sentence>\", \"tool\": \"task\", "
            "\"op\": \"list\"|\"status\"|\"answer\"|\"stop\"|\"resume\", "
            "\"label\": <the dispatch label>, \"text\": <string, for answer>}` — "
            "research tasks you dispatched. `list` shows every task and its state. "
            "`status` shows one: its legs, steps, time, its question if it is waiting, "
            "and its last interim report. `answer` gives a waiting worker your answer "
            "and starts its next leg. `stop` ends a task; it still reports what it had "
            "found, with the quote check. `resume` continues a task that a restart cut "
            "off. Non-terminal — the loop continues."))
        # The action list (2026-10-22, Bruce's request, agreed with Jill).
        tools.append(("actions",
            "`{\"thought\": \"<one terse sentence>\", \"tool\": \"actions\", "
            "\"op\": \"add\"|\"list\"|\"done\"|\"edit\", ...}` — Bruce's action list, kept "
            "for him; the tool makes every change, so you never rewrite it. "
            "`add`: `text` (what to do) and `context` (why it exists: who or what prompted "
            "it) are required; `due` (any wording), `remind_at` (local time, "
            "YYYY-MM-DD HH:MM) and `follows` (the id of a done item this reopens) are "
            "optional; returns the new item's id. `list`: `which` is \"open\" (default) "
            "or \"all\". `done`: `id`; done is final and cannot be undone. `edit`: `id` "
            "and any of `text`, `context`, `due`, `remind_at` (an empty value clears `due` "
            "or `remind_at`); a done item cannot be edited. A `remind_at` fires once at "
            "that time: Bruce is emailed, and you get a turn to put it on the canvas. "
            "Nothing repeats; a recurring job belongs in Bruce's schedule. Non-terminal "
            "— the loop continues."))
        tools.append(("display",
            "`{\"thought\": \"<one terse sentence>\", \"tool\": \"display\", "
            "\"content\": <string|$stepN>, \"format\": \"markdown\"|\"html\"}` — "
            "**USE THIS** whenever the user asks to *show / display / draw / render / visualize / "
            "put on screen*, OR whenever the answer is fundamentally structured (multi-row tables, "
            "diagrams via inline SVG, side-by-side comparisons, multi-section walk-throughs). "
            "Pushes rich content to the canvas window so the user can SEE it, not just read it. "
            "Non-terminal — the loop continues; immediately follow with a brief `respond` so the "
            "chat conversation gets a textual reply too (e.g. \"posted it on screen — let me know if "
            "you want X\"). "
            "**Even if your data is incomplete or imperfect, render what you DO have** — the user "
            "asked to see it; don't decline because the picture isn't full. Acknowledge the gap "
            "verbally in `respond`. "
            "Default `format=markdown` (safer, easier to author). Use `format=html` for inline "
            "SVG (diagrams, drawings, illustrations), multi-column layout, or custom styling. "
            "**Line breaks matter**: markdown needs real `\\n` newlines in the content string "
            "for headings, lists, and paragraphs to render — don't collapse your source to a "
            "single line, or `### Title` and `- bullet` show up as literal text. "
            "**Drawings / illustrations**: when the user says *draw / sketch / illustrate / "
            "diagram*, generate inline `<svg>...</svg>` yourself — cheap, immediate, no "
            "external dependency. Image search is for *photos* or specific existing images "
            "the user named — not for whimsical drawings you can produce yourself. "
            "**Photos from the web**: `format=html` with "
            f"`<img src=\"http://127.0.0.1:{os.environ.get('CANVAS_HTTP_PORT', '8789')}"
            "/proxy?url=<url>\">`. The URL must be a "
            "**direct image-file URL** (e.g. `cdn.example.com/photo.jpg`), NOT a webpage that "
            "contains the image. Page URLs through the proxy produce broken-image icons — "
            "the proxy faithfully returns whatever bytes the URL yields, and `text/html` "
            "cannot render inside `<img>`. If you only have a page URL (a search hit, a "
            "stock-photo landing page, an article), `fetch-text` it first and use "
            "`metadata.html_metadata.images.og_image` — that's what that field is for."))
        tools.append(("respond",
            "`{\"thought\": \"<one terse sentence>\", \"tool\": \"respond\", \"text\": <string|$stepN>}` — "
            "final reply, exits loop. Must be in your voice; pass search-web/fetch-text results through process_text "
            "first or write the reply yourself. "
            "Describe only work you ACTUALLY DID in this run — the actions above are the "
            "whole record of it. Never report being partway through, having vetted or "
            "polished or narrowed something, unless the steps that did so are visibly in "
            "this run. If you owe work you have not started, either start it now or exit "
            "with `yield`; do NOT `respond` with a progress report on work that has not "
            "happened. Saying 'I haven't started this yet' is always available and always "
            "better than inventing a status."))
        from core.react import REACT_MAX_ITERS
        tools.append(("yield",
            "`{\"thought\": \"<one terse sentence>\", \"tool\": \"yield\", "
            "\"next\": <string>, \"text\": <string, optional>}` — "
            f"this run has a hard cap of {REACT_MAX_ITERS} actions. When the task genuinely "
            "needs more than the remaining budget, or the next step must wait on a slow "
            "external process (smelting, a long transfer, someone else acting), end at a "
            "CLEAN boundary with `yield` instead of stopping with the plan unexecuted: a "
            "follow-up run will execute `next` as its instruction, without anyone prodding. "
            "Write `next` imperatively and self-contained — state what is "
            "already done, what remains, and every specific the follow-up must not rediscover "
            "(names, ids, paths, values found so far). `text` posts a brief status "
            "line to the conversation — ALWAYS include it when answering a user turn, so they "
            "hear where things stand; on autonomous runs omit it to stay silent. Exits the "
            "loop. Use `respond` when the work is DONE. Work remaining is not by itself a "
            "reason to `yield`: while you can still make progress in this run, keep "
            "working. `yield` is for when you cannot."))

        omitted = set(self._omitted_tools or [])
        if omitted:
            kept = [(name, descr) for name, descr in tools if name not in omitted]
            dropped = [name for name, _ in tools if name in omitted]
            logger.info(f"[{self.character_name}] _build_react_tool_catalog: omitted_tools active, dropped={dropped}")
            tools = kept
        # A schedule item's tool limit for this turn (chat/background.py).
        tools = [(name, descr) for name, descr in tools
                 if not self._turn_refuses_tool(name)]

        numbered = "\n".join(f"{i}. {descr}" for i, (_, descr) in enumerate(tools, start=1))
        return "Tools (each emission picks ONE):\n" + numbered + "\n"

    def _orientation_summary(self, source: str, text: str) -> str:
        if not self.orientation_enabled:
            return ''
        try:
            from character_evaluator import evaluate, build_orientation_summary
            # The new message is the last of the three and is dropped below.
            recent = self._build_dialog(source, limit=3)
            recent_str = '\n'.join(f"{t['source']}: {t['text']}" for t in recent[:-1])
            event = {
                'event_type': 'user_text',
                'source': source,
                'content': text,
                'disposition': 'inform',
                'event_id': uuid.uuid4().hex[:12],
                'timestamp': datetime.now(timezone.utc).isoformat(),
            }
            # Pass current active concerns so the evaluator can do real
            # relevance assessment. Concern text serves double duty as id
            # (truncated) and description — the evaluator emits matches as
            # `<id>:<level>` and the rendered orientation surfaces those
            # ids verbatim, so a meaningful slug lets Jill see *which*
            # concern the input activates.
            char_concerns: List[Dict[str, str]] = []
            for _nid, note, _a in self._iter_active_agent_concerns():
                ctext = str((note.get('properties') or {}).get('content', '') or '').strip()
                if not ctext:
                    continue
                slug = ctext[:60].replace('\n', ' ').strip()
                char_concerns.append({'id': slug, 'description': ctext})
            companion = self._companion_for_turn(source)[1]
            assessment = evaluate(
                event=event,
                character_concerns=char_concerns,
                # Top user_concerns mapped to the evaluator's schema so the
                # attend_to_user_concerns dimension assesses against the
                # real user model (was hard-coded [] — the evaluator saw
                # "(none tracked)" on every event in chat mode).
                user_concerns=self._user_concerns_for_evaluator(),
                goals_compact=[],
                recent_context=recent_str,
                activity_state=(
                    'the agent started this turn itself; nobody has just '
                    'spoken to it. It can act and call tools on this turn.'
                    if source == self.character_name
                    else 'chat-only (no autonomous activity)'),
                llm_generate=self._make_llm_callable(
                    'triage', reasoning_effort=self._reasoning_effort),
                narrator_persona=self.persona,
                narrator_self_model=self.self_model,
                companion_state=companion,
            )
            return build_orientation_summary(assessment, event_content=text)
        except Exception as e:
            logger.warning(f'[{self.character_name}] orientation eval failed: {e}')
            return ''

    def _build_system_prompt(self, source: str, orientation: str,
                             recall: Optional[List[Tuple[str, str, str, Optional[str], Optional[str]]]] = None,
                             agent_concerns: Optional[List[Tuple[str, str, float, Dict[str, Any]]]] = None,
                             user_concerns: Optional[List[Tuple[str, str, float, Dict[str, Any]]]] = None) -> str:
        """Build the persona/state portion of the system prompt — shared base
        for ReAct mode. The prose-only directive that used to live here was
        moved out: ReAct supplies its own JSON-emit directive in
        _build_react_system_prompt. There is no non-ReAct chat path now."""
        parts: List[str] = []
        parts.append(f"You are {self.character_name}, speaking in first person.")
        if self.persona:
            parts.append("## Persona (from character config)\n" + self.persona)
        if self.self_model:
            parts.append("## Self-model (from character config; what I am, not who)\n" + self.self_model)
        if self.capabilities:
            parts.append("## Capabilities (from character config; chat-only mode)\n" + self.capabilities)
        # The workflow document, verbatim. Placed after capabilities and
        # before the varying blocks (recall, concerns, setting) so it sits in
        # the stable prefix the KV cache hits on — see react.py's
        # store-and-append note. Verbatim and NOT summarised: summarising the
        # procedure is exactly the failure this replaced.
        if getattr(self, 'workflow_text', ''):
            parts.append(
                "## Workflow — the method for this engagement\n"
                "This is the authority for how the work is done and what the "
                "deliverable is. It is here in full; you do not need to read "
                "it with a tool, and a summary of it is not a substitute for "
                "it. Where it names a vocabulary, use that vocabulary and no "
                "other.\n\n" + self.workflow_text)
        # Substrate provenance: computed once at session start
        # (chat_loop._compute_substrate_line). Absent when git is
        # unavailable.
        substrate = getattr(self, '_substrate_line', '') or ''
        if substrate and getattr(self, 'substrate_enabled', True):
            parts.append(
                "## Substrate (harness provenance, session start)\n"
                "What I am actually running — the working tree, not just "
                "pushed history. This covers harness code only; my model "
                "weights are separate (backend named below when known). "
                "If commits landed since my last session, my beliefs "
                "about my own architecture may be stale — verify with "
                "inspect or exec-script before asserting them.\n\n"
                + substrate)
        # Which body she actually has, probed at session start
        # (chat_loop._compute_embodiment_line). Persona text can only say
        # "when X is up…"; this says which is up. Self-model is left alone —
        # an embodiment is environment, not substrate.
        embodiment = getattr(self, '_embodiment_line', '') or ''
        if embodiment and getattr(self, 'embodiment_enabled', True):
            parts.append(
                "## Embodiment (probed at session start)\n"
                "Which world I am actually in right now. Measured, not "
                "configured — if the persona describes an embodiment that "
                "is not listed as LIVE below, I do not have that body this "
                "session. A surface can come up or go down mid-session, so "
                "a tool's own error is the authority if they disagree.\n\n"
                + embodiment)
        # Position, unlike the probe above, is re-measured every turn —
        # it is the one embodiment fact that changes while the agent
        # stands still, and the only current state the prompt used to
        # omit. See chat_loop._world_position_line for what that cost.
        position = self._world_position_line()
        if position:
            parts.append(
                "## Where I am in the shared world (measured this turn)\n"
                "Read from the world just now. This supersedes any position "
                "I remember from an earlier turn or an earlier session: the "
                "world does not persist across restarts, so a remembered "
                "position is a record of where I was, never evidence of "
                "where I am.\n\n"
                + position)
        # When an external repo is bound for the session, append a single
        # capabilities line so the persona-level account reflects what the
        # ReAct surface actually exposes. Self-model is intentionally left
        # alone — external code is environment, not substrate.
        external_repo = self._get_external_repo()
        if external_repo is not None:
            parts.append(
                f"## External repo (bound for this session)\n"
                f"She can also navigate the project repo at `{external_repo}` "
                f"via the inspect_external tool — same list/read/grep "
                f"primitives as inspect, different geofence. This is reading "
                f"an external codebase as documentation, not introspection.")
        if self.setting:
            parts.append("## Setting (from character config)\n" + self.setting)
        # Not keyed on `source` directly: an autonomous fire's source is
        # the character's own name, and looking that up returned nothing
        # — see chat_loop._companion_for_turn for what that cost.
        companion_entity, companion = self._companion_for_turn(source)
        if companion:
            parts.append(
                f"## Companion model of {companion_entity} (rolling LLM reflection; fair-witness texture, not a brief to flatter)\n"
                f"{companion}"
            )
        # User concerns sit adjacent to companion — they're a structured
        # part of the user model. Decay each turn; bumped on similarity
        # match with input. Surface what user has been tracking, ranked
        # by current strength.
        if user_concerns:
            parts.append(self._render_user_concerns_block(source, user_concerns))
        # Agent concerns sit before memories: directives to advance, not
        # background context. Each item renders with current activation
        # so Jill can see how close to firing each one is. Seeds are
        # constitutional (sources for derived concerns), distinguished
        # by tag. instruction-bearing concerns fire when activation
        # crosses threshold.
        block = self._render_agent_concerns_block(agent_concerns or [])
        if block:
            parts.append(block)
        # Bruce's schedule: his items, listed apart from her concerns
        # (chat/background.py). Absent when there are none.
        schedule = self._render_schedule_block()
        if schedule:
            parts.append(schedule)
        # Reminders on her action list, apart from his schedule
        # (chat/actions.py). Absent when there are none.
        reminders = self._render_reminders_block()
        if reminders:
            parts.append(reminders)
        # Fire digest: pending autonomous fires being surfaced this turn
        # (set at user-turn entry in _process_user_turn; empty on
        # autonomous turns). Absent when empty — prompt stability.
        pending_fires = getattr(self, '_pending_fire_digest', None)
        if pending_fires:
            parts.append(self._render_pending_fires_block(pending_fires))
        # WIP inventory: present only on a wip_reviewer concern's own
        # fire (set in _process_user_turn). Absent otherwise.
        wip_inventory = getattr(self, '_wip_review_inventory', None)
        if wip_inventory:
            parts.append(self._render_wip_review_block(wip_inventory))
        # Threads: activity-level anchors. Computed once per turn in
        # _process_user_turn_inner via _compute_thread_activation; the
        # rendered block names the primary active thread plus any
        # secondary threads carrying meaningful weight. Activations
        # themselves are not surfaced as numbers — prominence in the
        # prompt encodes the distribution.
        threads_block = self._render_active_threads_block(
            self._current_thread_activation)
        if threads_block:
            parts.append(threads_block)
        if recall:
            # Episodic specifics retrieved from prior conversations. Distinct
            # from the rolling Companion summary: these are durable items
            # that should not decay with style. Rendered grouped by
            # category so the model can treat each group on its own terms.
            # Negative-polarity items (explicit rejections / dispreferences)
            # are prefixed `[avoid] ` so the model treats them as boundaries
            # rather than positive facts.
            grouped: Dict[str, List[str]] = {c: [] for c in _MEMORY_CATEGORIES}
            runner_up = None
            kept = None
            for text, cat, pol, note_id, created_at, *_tel in recall:
                tel = _tel[0] if _tel else None
                runner_up = (tel or {}).get('runner_up') or runner_up
                kept = (tel or {}).get('kept') or kept
                if cat not in grouped:
                    cat = 'fact'
                marker = '[avoid] ' if pol == 'negative' else ''
                # Provenance tag: memory id + write date, so the model can
                # cite a memory ("per what you told me in May") and age-
                # discount stale ones, and so claim attribution can point
                # at the exact note. Untagged when the source note is gone.
                tag = ''
                if note_id:
                    day = str(created_at or '')[:10]
                    tag = f"[{note_id} · {day}] " if day else f"[{note_id}] "
                # WHY THIS ONE. Raw arithmetic, not a sentence about it: the
                # score FAISS returned, the multiplicative age factor, the
                # product that did the sorting, and where it placed among the
                # candidates that cleared threshold. A model asked to narrate
                # its own retrieval would produce a second claim needing its
                # own verifier; these numbers are checkable against the
                # computation. There is no concern or preference term because
                # the ranking has none — see memories.py:_recall.
                why = ''
                if tel:
                    why = (f"  [emb {tel['emb']:.2f} ×{tel['age_factor']:.2f}"
                           f" = {tel['final']:.2f} · rank {tel['rank']}"
                           f"/{tel['of']}]")
                # A later memory may correct this one (the contradiction
                # check, agreed with Jill 2026-12-02): the old claim in one
                # short line, the possible correction in full, so she
                # decides with both in view.
                flag = (tel or {}).get('flag')
                if flag:
                    short = text if len(text) <= 120 else text[:120].rstrip() + '…'
                    fday = f" · {flag['day']}" if flag.get('day') else ''
                    fwith = (f" (learned with {flag['with'][0]}; the flagged one with "
                             f"{flag['with'][1]})" if flag.get('with') else '')
                    grouped[cat].append(
                        f"{tag}{marker}[flagged] {short}{why}\n"
                        f"  may be corrected by [{flag['by']}{fday}]{fwith}: {flag['text']}")
                    continue
                grouped[cat].append(f"{tag}{marker}{text}{why}")

            body_lines: List[str] = []
            for cat in self._CATEGORY_RENDER_ORDER:
                items = grouped.get(cat) or []
                if not items:
                    continue
                if body_lines:
                    body_lines.append('')  # blank line between groups
                body_lines.append(f"{self._CATEGORY_HEADERS[cat]}:")
                for t in items:
                    body_lines.append(f"- {t}")

            if body_lines:
                parts.append(
                    "## Recalled memories (semantic match against everything "
                    "I have remembered — across all my conversations, not "
                    f"only the one with {source})\n"
                    "Retrieval is by meaning, so a memory here may have been "
                    "formed while talking with someone else; do not assume "
                    f"{source} said it. Preferences shape how to respond; "
                    "commitments are open agreements that may need follow-up; "
                    "facts are background specifics. Items marked `[avoid]` "
                    "are explicit rejections — do not act on them as if "
                    "they were positive preferences. The `[Note_N · date]` "
                    "tag is each memory's id and write date — use the date "
                    "to judge staleness; never echo the raw Note_N id in "
                    "conversation. A memory marked `[flagged]` may be "
                    "corrected by a later one, shown under it: judge which "
                    "holds before relying on it, and settle it with the "
                    "`memory` tool.\n\n"
                    "Each line carries the arithmetic that ranked it: the "
                    "embedding score, the age factor multiplied into it, the "
                    "product, and its rank among the candidates that cleared "
                    "the similarity threshold. Nothing else enters the "
                    "ranking — a memory is not promoted for being a "
                    "preference or for matching a concern.\n\n"
                    + (f"Before this turn began, a memory selection step "
                       f"(one model call) read the {kept['read']} nearest "
                       f"by that ranking and kept the {kept['n']} shown here "
                       "as the ones this message needs. It can be wrong in "
                       "both directions. This step is not the `recall` tool: "
                       "it reads stored memories only, and the `recall` tool "
                       "is the separate search I run myself over the "
                       "conversation record and the rest.\n\n"
                       if kept else "")
                    + "\n".join(body_lines)
                    # THE MARGIN, AND WHETHER IT IS REAL. The best candidate
                    # that did not make the cut. A winner shown alone cannot
                    # be told from a winner that beat nothing; this says how
                    # close the decision was and gives the id to go and read.
                    # Absent when nothing else cleared threshold, which is
                    # itself the answer — there was no competition.
                    + (f"\n\nClosest not shown: {runner_up['note_id']} at "
                       f"{runner_up['final']:.2f} (rank {runner_up['rank']} "
                       f"of {recall[0][5]['of']})."
                       if runner_up and recall and len(recall[0]) > 5
                       and recall[0][5] else "")
                )
        elif getattr(self, '_recall_read_none_kept', None):
            # Without this she cannot tell "nothing was needed" from "the
            # lookup did not run" (her request, 2026-12-08).
            parts.append(
                "## Recalled memories\n"
                "None shown. Before this turn began, a memory selection step "
                f"(one model call) read the {self._recall_read_none_kept} "
                "stored memories nearest this message and kept none as "
                "needed for it. The lookup ran; nothing is broken. It can be "
                "wrong. This step is not the `recall` tool, which is the "
                "separate search I run myself over the conversation record "
                "and the rest.")
        # Same counterpart as the companion block above — keyed on
        # `source` this was empty on every autonomous fire.
        disc = self._discourse_state.get(
            self._counterpart_for_turn(source), '').strip()
        if disc:
            parts.append(
                "## Shared premises and standing decisions (from periodic reflection)\n"
                "These are the operating premises and decisions both parties "
                "have accepted across this conversation. Each one still governs "
                "what you do: disagreeing with one reopens a discussion "
                "already held; it does not introduce a new topic.\n\n"
                + disc)
        if orientation:
            parts.append(orientation)
        return "\n\n".join(parts)

    def _build_react_system_prompt(self, source: str, orientation: str,
                                   now_str: str,
                                   recall: Optional[List[Tuple[str, str, str, Optional[str], Optional[str]]]] = None,
                                   agent_concerns: Optional[List[Tuple[str, str, float, Dict[str, Any]]]] = None,
                                   user_concerns: Optional[List[Tuple[str, str, float, Dict[str, Any]]]] = None) -> str:
        base = self._build_system_prompt(
            source, orientation, recall=recall,
            agent_concerns=agent_concerns, user_concerns=user_concerns)
        search_omitted = 'search-web' in (self._omitted_tools or [])
        if search_omitted:
            fresh_info_guidance = (
                "You do NOT know: current weather, recent news, current "
                "prices, or anything requiring fresh information. You have "
                "no live-data tool available this session; if asked for "
                "fresh information, say so plainly rather than guessing.\n"
            )
        else:
            fresh_info_guidance = (
                "You do NOT know: current weather, recent news, current prices, "
                "or anything requiring fresh information. For time-sensitive or "
                "fact-specific questions, your first action is `search-web`.\n"
            )
        react = (
            f"\n\n## Now (system clock)\n{now_str}\n"
            "\n"
            "## ReAct Tool Loop\n"
            "Each emission is ONE JSON action object — nothing else. Prose "
            "around the JSON is discarded and the loop will retry. Output "
            "begins with `{` and ends with `}`.\n"
            "\n"
            "Every emission MUST include a `thought` field: ONE TERSE "
            "SENTENCE supporting your action choice. Not narration of the "
            "user's intent, not a summary of the conversation, not "
            "throwaway filler — the actual one-line reason for picking "
            "THIS action over the alternatives. The thought is preserved "
            "verbatim into your future-turn awareness feed.\n"
            "\n"
            + fresh_info_guidance
            + "\n"
            + self._build_react_tool_catalog()
            + "\n"
            "## Observation format\n"
            "Each tool observation in the working log starts with one of three tags:\n"
            "  `OK: <content>`     — tool succeeded; content follows\n"
            "  `EMPTY: <reason>`   — tool ran cleanly but produced no usable result\n"
            "  `ERROR: <reason>`   — tool failed (unavailable / raised / malformed args)\n"
            "Treat ERROR as a hard signal: the tool is currently broken — do NOT retry the "
            "same call. Treat EMPTY as a soft signal: reformulating the call (different query, "
            "different URL) may help, but do not loop blindly. The tag is informational for your "
            "reading of the log; it is automatically stripped when `$stepN` is substituted into "
            "downstream actions or into `respond.text`, so you do not need to strip it yourself.\n"
            "\n"
            "Three sources of content in this loop, each attributable when asked about provenance: "
            "(a) Your own output: text you write inline within an action — `thought`, "
            "`process_text` `instruction`, or inline `respond.text` — is produced by you in this "
            "iteration. You can report THAT you produced it, not WHY a particular phrasing or "
            "formulation arose. (b) Bound inputs: each action's result auto-binds to `$step1, "
            "$step2, …` (per-turn scope) — observable outputs of prior tool calls. (c) Prompt-given "
            "inputs: `## Conversation history`, `## My active concerns`, `## Recalled memories`, "
            "`## Recent reasoning` are observable input from external state. Reason over them "
            "directly in `respond` rather than echoing a section name into `process_text`'s "
            "`source`; `source` resolves only literal inline text or a `$stepN` binding, never a "
            "section header.\n"
            "\n"
            + ("" if search_omitted else
               "Worked example. User: 'what's the weather in Berkeley tomorrow?'\n"
               "  Iter 1: `{\"thought\": \"Need fresh weather data — search first.\", \"tool\": \"search-web\", \"query\": \"What is the weather forecast for Berkeley, California tomorrow?\"}` → $step1\n"
               "  Iter 2: `{\"thought\": \"Search synthesis is decent; render in my voice with source.\", \"tool\": \"process_text\", \"source\": \"$step1\", \"instruction\": \"answer the user in your voice in 1-2 sentences, citing the source domain\"}` → $step2\n"
               "  Iter 3: `{\"thought\": \"Processed answer is ready — send it.\", \"tool\": \"respond\", \"text\": \"$step2\"}` → loop exits.\n"
               "\n"
               "Worked example with display. User: 'show me the S&P 500 daily closes for the last week.'\n"
               "  Iter 1: `{\"thought\": \"Need fresh price data.\", \"tool\": \"search-web\", \"query\": \"What were the S&P 500 daily closes for the last 7 trading days?\"}` → $step1\n"
               "  Iter 2: `{\"thought\": \"Format extracted prices as a markdown table for the canvas.\", \"tool\": \"process_text\", \"source\": \"$step1\", \"instruction\": \"extract the daily closes as a markdown table with Date and Close columns; nothing else\"}` → $step2\n"
               "  Iter 3: `{\"thought\": \"Push table to canvas — it's tabular, not prose.\", \"tool\": \"display\", \"content\": \"$step2\", \"format\": \"markdown\"}` → $step3 (non-terminal)\n"
               "  Iter 4: `{\"thought\": \"Acknowledge in the chat with a brief note pointing at the canvas.\", \"tool\": \"respond\", \"text\": \"Posted the last week's closes on screen — let me know if you want a longer window or a chart.\"}` → loop exits.\n"
               "\n")
            + "Output ONLY one JSON object. No prose, no apology, no explanation."
        )
        return base + react

    def _build_react_user_prefix(self, source: str, user_text: str) -> str:
        """Build the user-message PREFIX for the ReAct loop. Constructed once
        per loop; the working-log entries and the "Emit next action:" trailer
        are appended by the caller (store-and-append: the prefix is byte-stable
        across iterations so KV cache hits, only the log grows). Ends with
        '## Working log\\n' so the first appended entry sits below the header."""
        parts: List[str] = []
        # On autonomous turns `source` is the character itself, so it names
        # no counterpart. Use the firing concern's entity: work raised while
        # talking with Jack should resume against the Jack conversation, not
        # the User one. This line hard-coded 'User' until 2026-08-16, which
        # was right while there was only ever one counterpart.
        history_entity = self._counterpart_for_turn(source)
        history = self.store.get_recent_turns(history_entity, limit=self.history_limit, scope='all')
        if history and history[-1].get('direction') == 'in' and str(history[-1].get('text', '')) == user_text:
            history = history[:-1]
        if history:
            parts.append("## Conversation history (verbatim session turns)")
            stamps = getattr(self, 'history_timestamps', False)
            for t in history:
                who = history_entity if t.get('direction') == 'in' else self.character_name
                stamp = _history_stamp(t) if stamps else ''
                parts.append(f"{stamp}{who}: {_cap_turn(str(t.get('text', '')))}")
            parts.append("")
        # Awareness feed: prior ReAct traces (Jill's own thinking from
        # recent turns) sit between conversation history and current
        # input. Read once per loop entry — same store-and-append
        # discipline as conversation history: byte-stable across
        # iterations within the loop, fresh on the next loop.
        reasoning_block = self._get_reasoning_history_block(history_entity)
        if reasoning_block:
            parts.append(reasoning_block)
            parts.append("")
        # Results of earlier `dispatch` calls, taken at this turn's start and
        # shown in this turn only (chat/background.py).
        bg = getattr(self, '_background_turn_results', None)
        if bg:
            parts.append(self._render_background_results(bg))
            parts.append("")
            # Only in a turn with the one it was asked for: results go to
            # whichever turn is next, and that may be somebody else's.
            same = HUMAN_SOURCES if history_entity in HUMAN_SOURCES else (history_entity,)
            for seq in dict.fromkeys(r.get('source_turn_seq') for r in bg
                                     if (r.get('counterpart') or 'User') in same):
                asked = self._turn(seq)
                if asked:
                    parts.append(self._render_earlier_turn('asked', asked))
                    parts.append("")
        # Set when a person stopped the previous turn with Esc; shown until
        # a turn from a person runs to its end (chat_loop.py).
        interrupted = getattr(self, '_interrupted_note', None)
        if interrupted:
            parts.append(interrupted)
            parts.append("")
        # Where a concern that started this turn comes from. A section of its
        # own: in the turn's input it would enter the memory search and the
        # record of this turn, and each continuation would carry the last.
        for which, turn in self._turns_it_came_from():
            parts.append(self._render_earlier_turn(which, turn))
            parts.append("")
        # Name the source. With co-resident agents "user input" was a
        # false label on every peer turn — the one field naming who is
        # actually speaking.
        if source == self.character_name:
            parts.append("## Current input (my own concern firing)")
        else:
            parts.append(f"## Current input (from {source})")
        parts.append(user_text)
        parts.append("")
        parts.append("## Working log (this loop's actions and observations)")
        return "\n".join(parts) + "\n"
