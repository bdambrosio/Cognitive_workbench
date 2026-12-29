"""Post-turn reflection (frame check → memories / user_concerns /
agent_concerns extraction) — ReflectionMixin for ChatLoop, moved verbatim
from chat_loop.py in the 2026-06 mixin refactor."""

from __future__ import annotations

import json
import logging
import os
import sys
from typing import Any, Dict, List, Optional, Tuple

# Make sibling src/ modules importable when launched from src/ as cwd.
_THIS_DIR = os.path.dirname(os.path.abspath(__file__))
_SRC_DIR = os.path.dirname(_THIS_DIR)
if _SRC_DIR not in sys.path:
    sys.path.insert(0, _SRC_DIR)

from utils.json_utils import repair_json_string  # noqa: E402

from chat.memories import _MEMORY_CATEGORIES  # noqa: E402
from chat.react import REACT_MAX_ITERS  # noqa: E402

logger = logging.getLogger('chat_loop')

# Concern-instruction authoring rubric. Each fired concern dispatches
# one ReAct loop capped at REACT_MAX_ITERS — an instruction that can't
# be completed in that budget hits the max-iters fallback (which spawns
# a successor concern). The fallback exists as a safety net, not a
# crutch: authoring should default to narrow, single-step instructions.
# This canonical wording is referenced from the reflection prompt so
# the rubric and the budget stay in sync.
_CONCERN_INSTRUCTION_NARROWNESS_RULE = (
    f"Each `instruction` must be narrow enough to complete in roughly "
    f"{REACT_MAX_ITERS} ReAct iterations (one tool call per iter, plus a "
    f"final respond). Write single concrete actions (\"look up X and "
    f"summarize the result\"), not omnibus directives (\"investigate the "
    f"entire topic of Y\"). If the natural work is broader, pick the "
    f"most-immediate slice — successor concerns can carry the rest."
)

# Frame values the reflection LLM may return. Only `none` permits writes.
# Anything else (or unparseable / missing) suppresses the turn's memories
# entirely — the asymmetric cost of a poisoned memory is worse than
# missing one we'll re-encounter.
_REFLECT_FRAME_OK = 'none'

# For a character in a shared world (chat.lived_sensors). The check for role
# play took its life there for a game and kept nothing of it.
_LIVED_FRAME = (
    "STAGE 1 — Frame. {character} is a person with a life, and what is said "
    "of that life, its people and its places is real. Give `none`, unless the "
    "whole of the latest exchange only supposes something: then give "
    "`hypothetical` and return all lists empty.\n"
    "What you write in `memories` and `agent_concerns` comes back to "
    "{character} as {character}'s own. So write it in the first person, as "
    "{character} would remember it: `I told Bruce that ...`, never "
    "`{character} told ...`. The one called User is Bruce: write Bruce. The "
    "examples below are about somebody else and are worded differently; keep "
    "to this. That a question was asked is not worth a memory; what I said, "
    "learned or agreed may be.\n\n")

# Memory text longer than this is cut at a word boundary and the cut is
# logged. The prompt states the same limit, so a cut means the model
# ignored it.
_MEMORY_TEXT_LIMIT = 300

# STAGE 6 — fire outcomes (docs/fire-outcome-capture.md). Kept OUT of
# _REFLECT_SYS and appended to the formatted system message only when
# the pending-fire registry is non-empty: on the (common) empty-registry
# turn the reflection prompt must stay byte-identical to pre-capture
# behavior (KV-cache stability; existing benchmarks unaffected). Suffix
# position keeps the shared prefix cacheable when it does appear. No
# format placeholders — appended after .format(), so literal braces in
# the JSON example are safe.
_REFLECT_STAGE6_RULE = (
    "This turn has a sixth stage — six in total, not five.\n"
    "STAGE 6 — fire outcomes. For each act listed under \"## Recent "
    "autonomous acts awaiting outcome\", judge ONLY from evidence "
    "visible in this exchange whether the user's words or behavior show "
    "the act helped, was neutral, hindered, or is being ignored. Absence "
    "of mention is NOT evidence — omit the entry and it stays pending. "
    "Do not infer approval from politeness. valence is for the concern's "
    "domain; user_impact is for how the act landed with the user; they "
    "may disagree.\n"
    "Emit judged acts in `fire_outcomes` (usually this list is empty):\n"
    "  [{\"fire_id\": \"<id exactly as listed>\", "
    "\"outcome\": \"helped|neutral|hindered|ignored\", "
    "\"valence\": <-1.0..1.0>, \"user_impact\": <-1.0..1.0>, "
    "\"evidence\": \"<quote or paraphrase of the user evidence, <=200 chars>\"}, ...]"
)

# STAGE 7 — candidates (2026-09-07). Kept OUT of the base prompt like stage
# 6: appended only when the turn has thoughts or recurring near-misses to
# show, so a turn without them keeps a byte-identical prompt. Candidates are
# written to a shadow log (concerns.py) and create nothing.
_REFLECT_STAGE7_RULE = (
    "This turn also has STAGE 7 — candidates. Under \"## What {character} "
    "thought while reasoning this turn\" are {character}'s own thoughts from "
    "the action loop, and under \"## Memories that came close this week and "
    "were not used\" are memories that keep ranking just below the recall "
    "cutoff. From these ONLY, emit as `candidates` the things {character} "
    "noticed that the reply did not use and that press — a connection made "
    "and set aside, a wrongness on a dimension {character} cares about, a "
    "memory that keeps almost surfacing. A candidate is a record of "
    "noticing; one that recurs over a week and carries an instruction "
    "becomes a concern. Never a candidate for something {entity} asked for "
    "— that is stage 4. Usually this list is empty.\n"
    "  [{{\"text\": \"<=120 chars\", \"why\": \"<what was noticed and where, "
    "<=200 chars>\", \"source\": \"trace|near_miss|both\", "
    "\"sign\": \"aversive|appetitive|neutral\", \"affectable\": true|false, "
    "\"promote\": true|false, \"instruction\": \"<=300 chars, or empty>\"}}, ...]\n"
    "`sign`: aversive when the noticing points at something wrong on a "
    "dimension {character} cares about, appetitive when at something worth "
    "pursuing. `affectable`: whether {character} could do something about it.\n"
    "If this observation warrants a standing concern, set `promote: true` "
    "and provide:\n"
    "- `text`: the concern in one sentence, phrased so a future run can "
    "tell whether it still applies.\n"
    "- `instruction`: what a future run should do when this concern fires — "
    "a check to perform, a question to answer, or a thing to look for. "
    "Write it as a task, not a topic: \"check whether X still recurs after "
    "N fires; if so, investigate Y mechanism\" rather than \"monitor X.\" If "
    "you cannot write a concrete action, the observation is not "
    "concern-worthy; set `promote: false` and leave `instruction` empty — "
    "the candidate is still recorded."
)

# STAGE 8 — expectation checks (2026-09-07). Appended only when at least one
# shown concern carries a fresh `EXPECT:` line. Checks are written to a
# shadow log and bump nothing until _EXPECTATIONS_LIVE.
_REFLECT_STAGE8_RULE = (
    "This turn also has STAGE 8 — expectation checks. Some concerns listed "
    "above carry a line `EXPECT: ...`: what {character} expected to find on "
    "that concern's dimension. For each such concern, and only those, say "
    "whether THIS exchange bore on the expectation: `held` if the exchange "
    "showed it holding, `violated` if it showed otherwise, `unclear` if the "
    "exchange did not touch it. `direction` is aversive when a violation is "
    "something wrong on that dimension, appetitive when it is something "
    "better than expected. Evidence must be from this exchange.\n"
    "Emit `expectation_checks` (one entry per EXPECT line shown; `unclear` "
    "is the usual verdict):\n"
    "  [{{\"concern\": \"<its text exactly as listed>\", "
    "\"verdict\": \"held|violated|unclear\", "
    "\"direction\": \"aversive|appetitive|neutral\", "
    "\"evidence\": \"<=200 chars\"}}, ...]"
)


# Who-said-it check (2026-12-23). A second call, made on the human's turns when
# the memory step returned memories. Qwen credited the human with things only
# the character had said in 23% to 33% of memories from past turns; a rule in
# the memory prompt did not change that, and this separate question lowered it
# (docs/proposals/2026-12-23-memory-credit-check.md).
_MEMORY_CREDIT_CHECK = (
    "You check memories that were written after a chat between {character} "
    "and {entity}. For each numbered memory, first copy into `basis` the "
    "words {entity} wrote in the exchange that bear on it, or \"nothing\" if "
    "{entity} wrote none. Then give a `verdict`:\n"
    "- `keep`: what the memory says of {entity} is something {entity} said or "
    "accepted, or the memory says nothing of {entity}.\n"
    "- `rewrite`: the memory credits {entity} with a view, argument, "
    "preference, feeling, reason, decision or rejection that {entity} did not say or accept "
    "(often one that only {character} gave), and it is still worth keeping "
    "once corrected. Put the corrected memory in `text`, at most "
    f"{_MEMORY_TEXT_LIMIT} characters. Give its `category`: `preference` or "
    "`commitment` only if the corrected memory is one, otherwise `fact`. Give "
    "its `polarity`: `negative` only if the corrected memory says that "
    "something was rejected or is not wanted, otherwise `positive`.\n"
    "- `drop`: the same fault, and nothing worth keeping remains.\n"
    "A question from {entity} is not a view. Judge only whether {entity} said "
    "or accepted it, not whether it is true.\n"
    "Output ONLY JSON: {{\"checks\": [{{\"n\": 1, \"basis\": \"...\", "
    "\"verdict\": \"keep|rewrite|drop\", \"text\": \"...\", "
    "\"category\": \"fact|preference|commitment\", "
    "\"polarity\": \"positive|negative\"}}, ...]}}"
)

# One row per memory the check changed. Kept beside the memory folder, not in
# it: the recall worker searches that folder, and would find the wrong wording.
_CREDIT_CHECKS_FILE = 'credit_checks.jsonl'

# Two lines of STAGE 2 depend on who is speaking. On the human's own turns a
# stated feeling or reason is kept with the fact it is about: the companion
# model covers only the present moment, and about two in three were lost
# (docs/proposals/2026-12-25-keep-the-meaning.md). Not on other agents' or
# sensor turns, where the who-said-it check above does not run.
_MOOD_SKIP = "- Pleasantries, mood, conversational tone (companion handles these).\n"
_MOOD_SKIP_HUMAN = (
    "- Pleasantries, conversational tone, and a passing mood that is not "
    "about a lasting fact.\n")
_WHAT_STAYS = """===== WHO YOU ARE =====
{who}

===== WHAT HAS JUST PASSED =====
{passed}

===== WHAT YOU THOUGHT AFTERWARDS =====
{thoughts}

You are {character}. What is written above has happened, and is over.

Write what will stay with you of it, as separate memories: what happened, anything said that you will not forget, what it was to you, and how things now stand between you and whoever was there. A small thing leaves one memory, or none; a long evening may leave ten, and never more. Do not keep the same thing twice.

Each memory must make sense by itself months from now: name the people, and say what the occasion was, by the name those who were there would give it, where it was, and on what day, with the date as it is written above. What was done and said must be as it is written above: get right who did it and who said it. What others meant you can only guess, and you may be wrong or unfair. Nobody else will read this.

Answer with JSON and nothing else:
{{"memories": ["<one or two sentences in the first person, at most {limit} characters>"]}}
"""
_MEANING_RULE_HUMAN = (
    "- What something means to {entity}: how {entity} feels about it, or why "
    "it matters to {entity}, when {entity} said so. Put it in the same memory "
    "as the fact it is about. If that fact is already under \"## Existing "
    "memories\" without the feeling or reason, store the fact again with it: "
    "that is a refinement, not a repeat. A lasting feeling with no separate "
    "fact is a memory of its own. Use {entity}'s own words where they are "
    "short. If space runs out, keep the fact and the feeling in plain words "
    "and leave out the quotation. Record only what {entity} said, never a "
    "feeling you infer. Choose the category as for any other memory.\n")


class ReflectionMixin:
    """Mixin for ChatLoop — moved verbatim from chat_loop.py."""

    def _cut_logged(self, text: str, limit: int, what: str) -> str:
        """Cut text longer than `limit` at the last word boundary, and log
        the cut with what was lost."""
        if len(text) <= limit:
            return text
        cut = text[:limit + 1].rsplit(' ', 1)[0].rstrip(' ,;:') or text[:limit]
        logger.warning(f"[{self.character_name}] reflection {what} cut from "
                       f"{len(text)} to {len(cut)} chars; lost: {text[len(cut):]!r}")
        return cut

    # Reflection prompt: extract durable episodic specifics from the latest
    # exchange. Six stages (1-5 inline; 6 appended only when the pending-fire
    # registry is non-empty). The two that shape everything downstream:
    #   (a) Frame check. If the exchange is a hypothetical / role-play /
    #       counterfactual frame, suppress all writes. (An exchange that
    #       teaches the character how to act is a real one, since 2026-12-03:
    #       what it was told is what STAGE 2 should keep.) The
    #       cost of poisoning memory with frame-bound content is asymmetric
    #       — a bad memory taints every future recall hit on that topic;
    #       a missed real fact just gets re-asserted next time.
    #   (b) For real exchanges, extract memories AND tag each with a
    #       category: fact (default) / preference / commitment.
    # Companion absorbs personality/style/mood; memories are for names,
    # places, commitments, stable preferences. A fact in the companion model
    # still needs a memory: the companion is rewritten every turn.
    _REFLECT_SYS = (
        "You watch chats between {character} and {entity}. Your job has "
        "five stages, labelled STAGE 1 through STAGE 5 below. Work through "
        "every one of them before emitting the JSON — a stage with nothing "
        "to report still needs its key present and empty. (Some turns add "
        "a STAGE 6 at the end; when it is there, it is part of the job "
        "too.)\n\n"
        "STAGE 1 — Frame check. Classify the latest exchange as one of:\n"
        "- `hypothetical`: 'imagine that…', 'suppose…', 'what if…'\n"
        "- `roleplay`: user asked {character} to take on a persona, character, or voice\n"
        "- `counterfactual`: discussion of an alternate world / past / scenario\n"
        "- `none`: a real exchange where statements about {entity}, the world, or "
        "agreements between you carry their literal weight. An exchange in which "
        "{entity} tells {character} how to act, or {character} says how "
        "{character} will act, is a real exchange: classify it `none`.\n"
        "If the frame is anything other than `none`, return all lists "
        "empty (memories, user_concerns, user_concerns_closed, "
        "agent_concerns). When in doubt, prefer "
        "the more conservative classification.\n\n"
        "STAGE 2 — Memories. If frame is `none`, extract stable specifics "
        "that should survive into FUTURE conversations.\n"
        "CAPTURE as memories:\n"
        "- Personal facts the user shared (names, places, relationships) → category=`fact`\n"
        "{meaning_rule}"
        "- Long-running project/work context → category=`fact`\n"
        "- Stable preferences expressed plainly (modifiers, not actions) → category=`preference`\n"
        "- Specific commitments or follow-ups agreed → category=`commitment`\n"
        "- How {character} will act from now on: something {character} agreed to, "
        "was told, or decided after a correction. Write it as the situation and the "
        "action, so it can be recognised when the situation recurs: \"When a reply "
        "to {entity} runs long, {character} does not apologise for its length.\" "
        "→ category=`commitment`\n"
        "- Things {entity} explicitly REJECTED, ruled out, or said they "
        "do NOT want → same categories as above, but set "
        "`polarity`=`negative`. Phrase the text negatively (e.g. "
        "\"User rejected ChromaDB as the vector store\" / \"Does NOT "
        "want emoji in replies\"). Default polarity is `positive`; only "
        "set `negative` for explicit dispreference.\n"
        "Each memory's `text` is one self-contained statement of at most "
        f"{_MEMORY_TEXT_LIMIT} characters.\n"
        "SKIP from memories:\n"
        "{mood_skip}"
        "- Anything semantically equivalent to an item shown in "
        "\"## Existing memories\" below — do not re-emit a memory we "
        "already hold. Emit only what is genuinely new or refines a prior "
        "fact in a way the existing wording does not capture.\n"
        "- One-off questions with no stable signal.\n"
        "- Anything a live channel in my prompt already reports for me: "
        "where a body is standing, which world or model is running this "
        "session, who is present right now. These are re-measured every "
        "turn and shown to me fresh, so a remembered copy cannot be more "
        "current than what I can already see — it can only be a stale "
        "twin I state with confidence. This is about the SOURCE, not "
        "about volatility: a changeable fact with no live source (what "
        "tier of a game they have reached, what hardware they just "
        "bought) is exactly what memory is for. Write it, and write it "
        "so a later revision reads as the same fact updated.\n\n"
        "STAGE 3 — User concerns. Topics {entity} is currently preoccupied "
        "with, has surfaced repeatedly, or has explicitly asked {character} "
        "to attend to. DISTINCT from memories: a memory is a stable fact "
        "({entity}'s brother is named Joe); a user_concern is an active "
        "preoccupation ({entity} is investigating concerns redesign).\n"
        "User concerns DO NOT fire autonomously. Their job is to inform "
        "{character}'s responses by surfacing in the prompt when relevant. "
        "Strength decays each turn unless reinforced by the user touching "
        "the topic again — so capture liberally; the runtime prunes what's "
        "not engaged.\n"
        "CAPTURE as user_concerns:\n"
        "- Active investigations / current preoccupations evidenced this turn\n"
        "- Topics user keeps returning to across exchanges\n"
        "- Things user explicitly said they're tracking or thinking about\n"
        "SKIP from user_concerns:\n"
        "- Stable identity facts (those go to memories)\n"
        "- One-off questions with no preoccupation signal\n"
        "- Items already covered by an existing user_concern in the prompt\n"
        "Schema per user_concern: `text` (≤120 chars — a stable short "
        "handle) plus `context` (2–3 sentences) — the part that makes the "
        "concern usable later, when the headline alone has gone stale. "
        "Cover: (1) what {entity} cares about, concretely; (2) the "
        "evidence from THIS exchange (what they said or did); (3) what "
        "{entity} appears to want from {character} about it — to be "
        "witnessed, to have it tracked, to get hands-on help, to have it "
        "researched, to discuss it. State that stance in plain language "
        "grounded in the evidence; don't guess beyond it. End `context` "
        "with one line starting exactly 'EXPECT: ', inside the same JSON "
        "string — one sentence saying "
        "what {character} expects {entity}'s state on this concern to be "
        "the next time it comes up, so a later exchange can be read against "
        "it. Strength is set to 1.0 by the runtime — don't include strength "
        "in your output.\n"
        "UPDATE user_concerns: if this exchange materially DEVELOPS a "
        "concern listed under \"## Existing user_concerns\" — new "
        "evidence, a shift in what {entity} wants, real progress — emit "
        "{{\"text\": <its text copied exactly as listed>, \"context\": "
        "<rewritten context>}} in `user_concerns_updated`. Rewrite the "
        "context as the CURRENT state of the concern, not a changelog. "
        "Update only on material change; usually this list is empty.\n"
        "CLOSE user_concerns: if this exchange shows that a concern listed "
        "under \"## Existing user_concerns\" is RESOLVED or NO LONGER LIVE "
        "— {entity} explicitly disclaimed it ('I'm past that', 'no longer "
        "worried about X'), described it as finished, or settled the "
        "question it tracked — put its text in `user_concerns_closed`, "
        "copied exactly as listed. Close ONLY on clear evidence in this "
        "exchange; mere silence about a topic is NOT closure (the runtime "
        "ages untouched concerns on its own). Usually this list is empty.\n\n"
        "STAGE 4 — Agent concerns. {character}'s OWN action queue: things "
        "{character} should be ready to advance. Authored from user "
        "requests with explicit deferred action, OR from seed concerns + "
        "observed context where {character} would benefit from periodic "
        "attention. DISTINCT from user_concerns: agent_concerns drive "
        "{character}'s autonomous action; user_concerns shape responses.\n"
        "Agent concerns FIRE autonomously when their activation grows past "
        "threshold AND they carry an instruction. Activation grows on a "
        "per-concern rhythm (rhythm_hours); each fire decrements activation.\n"
        "CAPTURE as agent_concerns:\n"
        "- User explicitly asked {character} to do/track something ongoing\n"
        "- User stated a deferred action ('remind me about X tomorrow')\n"
        "- {character} noticed a pattern that genuinely warrants recurring "
        "attention (use sparingly — most observations belong in memories or "
        "user_concerns, not as agent_concerns)\n"
        "SKIP from agent_concerns:\n"
        "- Modifiers like 'be brief' / 'don't use emoji' (memories→preferences)\n"
        "- Items already covered by an existing agent_concern in the prompt\n"
        "- Speculative inferences without textual support\n"
        "- Requests the user-driven turn already fulfilled this exchange — "
        "skip them entirely rather than logging an unfireable record. "
        "FULFILLED means the work was actually DONE this exchange, not "
        "that {character} said she would do it or reported being partway "
        "through. A commitment she made but has not executed is work in "
        "progress and MUST be captured (see rhythm_hours case (a)) — that "
        "concern is the only thing that will make the work happen.\n"
        "Schema per agent_concern:\n"
        "- `text` (≤120 chars): short summary of what the concern is about.\n"
        "- `instruction` (string): the procedure {character} executes "
        "when this concern fires. A concern without one is not recorded: "
        "if there is nothing {character} would do when it fires, it "
        "belongs in memories or user_concerns, not here. Usually a one-line imperative, but when the user "
        "DICTATES a multi-step procedure (URL templates, ranges, output "
        "rules, edge cases), capture the FULL spec verbatim — multi-paragraph "
        "instructions are encouraged in that case. The autonomous fire path "
        "passes this string straight to the ReAct loop, so anything you write "
        "here is what {character} will see when she executes. Examples:\n"
        "    \"Search for today's S&P 500 close and summarize the move.\"\n"
        "    \"Pull recent papers on multi-agent coordination from arxiv.\"\n"
        "    \"Query http://192.168.68.56:8086/query?db=pv&q=SELECT last(\\\"value\\\"),"
        " time FROM \\\"voltage\\\" WHERE time > now() - 15m GROUP BY *. Healthy "
        "range 51.5–57.5V. Flag if stale (>10m) or out of range. Silent on "
        "healthy for auto-checks; manual checks always report raw values.\"\n"
        "- `rhythm_hours` (int|null): target fire interval in hours. MUST be "
        "one of {{1, 2, 4, 8, 12, 24, 168}} or null. First ask WHICH KIND "
        "of concern this is:\n"
        "  (a) WORK IN PROGRESS — {character} committed to producing "
        "something this exchange and has NOT finished it (a search she "
        "owes, a draft, her half of a split with another agent). There is "
        "no external event to wait for; the only thing gating it is that "
        "she hasn't done it yet. ALWAYS rhythm_hours 1 — the tightest "
        "rung. Never 4+: a person waiting on a deliverable is not an "
        "event that recurs on a cadence.\n"
        "      NOTE: if the work can simply be continued right now, the "
        "ReAct loop's `yield` action is the better vehicle and reflection "
        "need not author a concern at all. Author one here when the "
        "commitment surfaced in an exchange that has already ended.\n"
        "  (b) RECURRING ATTENTION — something in the world happens on a "
        "cadence and {character} should check it. Pick from the underlying "
        "signal, not how often you'd nag the user:\n"
        "    hourly events (breaking news, intraday): 1 or 2\n"
        "    several-times-a-day work / project: 4 or 8\n"
        "    daily event (S&P close, daily roundup): 12 or 24\n"
        "    weekly check-in (project, hobby): 168\n"
        "    null = the default, 168 (weekly).\n"
        "    If case (b) and you genuinely cannot tell the cadence, guess "
        "168 (weekly) — the conservative choice for a recurring check. "
        "This fallback is for case (b) ONLY: case (a) is never a guess, "
        "it is always 1.\n"
        "- `category` (\"one_shot\"|\"durable\"): `one_shot` = a finite task — "
        "do it once at the right moment, then it is complete and gone "
        "('send me that link tomorrow'). rhythm_hours = when it should "
        "fire. `durable` = a standing concern that recurs on its rhythm "
        "(monitoring, tracking, recurring check-ins). Default `durable` "
        "when unsure.\n"
        "{narrowness_rule}\n"
        "Agent_concerns are never closed here: {character} retires them "
        "herself, by id, with her `retire` action.\n\n"
        "STAGE 5 — Capability gap. If, during THIS exchange, {character} "
        "needed a tool or capability she does not have in order to fully "
        "help {entity} — she had to decline, do the thing manually or "
        "awkwardly, or simply could not act — describe that gap in ONE "
        "plain sentence: what she needed to do and couldn't. This is about "
        "{character}'s OWN tooling, NOT {entity}'s preoccupations. Most "
        "turns have no gap — return null. Do not invent a gap to seem "
        "useful; only report one the exchange actually evidenced.\n\n"
        "Output ONLY this JSON shape — nothing else, no prose:\n"
        "  {{\"frame\": \"<hypothetical|roleplay|counterfactual|none>\",\n"
        "   \"memories\": [{{\"text\": \"...\", \"category\": \"fact|preference|commitment\", \"polarity\": \"positive|negative\"}}, ...],\n"
        "   \"user_concerns\": [{{\"text\": \"...\", \"context\": \"<2-3 sentences>\\nEXPECT: <one sentence>\"}}, ...],\n"
        "   \"user_concerns_updated\": [{{\"text\": \"<exact text of an existing user_concern>\", \"context\": \"<rewritten>\\nEXPECT: <one sentence>\"}}, ...],\n"
        "   \"user_concerns_closed\": [\"<exact text of an existing user_concern>\", ...],\n"
        "   \"agent_concerns\": [{{\n"
        "     \"text\": \"...\",\n"
        "     \"instruction\": \"<imperative>\",\n"
        "     \"rhythm_hours\": <int|null>,\n"
        "     \"category\": \"one_shot|durable\"\n"
        "   }}, ...],\n"
        "   \"capability_gap\": \"<one sentence>\"|null}}\n\n"
        "WORKED EXAMPLE 1. {entity}: \"Please keep an eye on S&P 500 "
        "closes — I want to hear about them every day.\"\n"
        "Output:\n"
        "{{\"frame\": \"none\", \"memories\": [],\n"
        "  \"user_concerns\": [{{\"text\": \"S&P 500 daily performance\",\n"
        "    \"context\": \"{entity} wants to follow the S&P 500's daily closes. Asked directly this exchange ('keep an eye on... every day'). Wants {character} to track it and report daily — not just be aware of it.\\nEXPECT: {entity} still wants the daily report.\"}}],\n"
        "  \"user_concerns_updated\": [],\n"
        "  \"user_concerns_closed\": [],\n"
        "  \"agent_concerns\": [{{\n"
        "    \"text\": \"Track S&P 500 closing price daily.\",\n"
        "    \"instruction\": \"Search for today's S&P 500 close and summarize the day's move.\",\n"
        "    \"rhythm_hours\": 24,\n"
        "    \"category\": \"durable\"\n"
        "  }}]}}\n\n"
        "WORKED EXAMPLE 1b (one-time task). {entity}: \"Tomorrow morning, "
        "remind me to call the dentist.\"\n"
        "Output (finite task, not a standing concern → category one_shot; "
        "fires once at its rhythm, then completes):\n"
        "{{\"frame\": \"none\", \"memories\": [],\n"
        "  \"user_concerns\": [], \"user_concerns_updated\": [], \"user_concerns_closed\": [],\n"
        "  \"agent_concerns\": [{{\n"
        "    \"text\": \"Remind {entity} to call the dentist tomorrow morning.\",\n"
        "    \"instruction\": \"Remind {entity} to call the dentist.\",\n"
        "    \"rhythm_hours\": 12,\n"
        "    \"category\": \"one_shot\"\n"
        "  }}]}}\n\n"
        "WORKED EXAMPLE 1c (work in progress). {entity} asked {character} "
        "and another agent to split a research task; {character} agreed to "
        "take two of the categories and said she'd report back, but the "
        "exchange ended with her having run no searches.\n"
        "Output (a deliverable she owes and has NOT done → tightest rhythm, "
        "one_shot; NOT a daily/weekly cadence — nobody is waiting on an "
        "event, they are waiting on her):\n"
        "{{\"frame\": \"none\", \"memories\": [],\n"
        "  \"user_concerns\": [], \"user_concerns_updated\": [], \"user_concerns_closed\": [],\n"
        "  \"agent_concerns\": [{{\n"
        "    \"text\": \"Finish my half of the research split and report back.\",\n"
        "    \"instruction\": \"Run the searches for the categories I took, "
        "apply the agreed filters, and send the ranked results.\",\n"
        "    \"rhythm_hours\": 1,\n"
        "    \"category\": \"one_shot\"\n"
        "  }}]}}\n\n"
        "WORKED EXAMPLE 2. {entity}: \"I'm thinking about how concerns and "
        "tasks differ.\" (Just thinking aloud — no action requested.)\n"
        "Output (user_concern only; no agent_concern since no action):\n"
        "{{\"frame\": \"none\", \"memories\": [],\n"
        "  \"user_concerns\": [{{\"text\": \"concerns vs tasks distinction\",\n"
        "    \"context\": \"{entity} is thinking through how concerns differ from tasks — an open conceptual question, not a request. Surfaced unprompted this exchange. Appears to want a thinking partner to discuss it with when it comes up, not solutions.\\nEXPECT: {entity} is still working out where the line falls.\"}}],\n"
        "  \"user_concerns_updated\": [],\n"
        "  \"user_concerns_closed\": [],\n"
        "  \"agent_concerns\": []}}\n\n"
        "WORKED EXAMPLE 3. Existing user_concerns include \"- coping with "
        "feelings of being lost\". {entity}: \"That lost feeling I told you "
        "about has really lifted since I started the new project.\"\n"
        "Output:\n"
        "{{\"frame\": \"none\", \"memories\": [],\n"
        "  \"user_concerns\": [],\n"
        "  \"user_concerns_updated\": [],\n"
        "  \"user_concerns_closed\": [\"coping with feelings of being lost\"],\n"
        "  \"agent_concerns\": []}}\n\n"
        "WORKED EXAMPLE 4. Existing user_concerns include \"- concerns vs "
        "tasks distinction\". {entity}: \"I think I've cracked the concerns "
        "thing — they're persistent evaluative pressure, tasks are just "
        "what falls out when one crosses a threshold. Now I want to figure "
        "out the triage step in between.\"\n"
        "Output (material development → rewrite the context):\n"
        "{{\"frame\": \"none\", \"memories\": [],\n"
        "  \"user_concerns\": [],\n"
        "  \"user_concerns_updated\": [{{\"text\": \"concerns vs tasks distinction\",\n"
        "    \"context\": \"{entity} has settled the core distinction (concerns = persistent evaluative pressure; tasks = what emerges past threshold) and moved on to designing the triage step between them. Wants a thinking partner on triage design specifically.\\nEXPECT: {entity} has a first version of the triage step to discuss.\"}}],\n"
        "  \"user_concerns_closed\": [],\n"
        "  \"agent_concerns\": []}}\n\n"
        "WORKED EXAMPLE 5 (capability gap). {entity}: \"Can you convert 3pm "
        "Tokyo time to my timezone?\" {character} has no timezone tool and "
        "works it out by hand. A real exchange with no durable items, but a "
        "tooling gap surfaced:\n"
        "{{\"frame\": \"none\", \"memories\": [],\n"
        "  \"user_concerns\": [],\n"
        "  \"user_concerns_updated\": [],\n"
        "  \"user_concerns_closed\": [],\n"
        "  \"agent_concerns\": [],\n"
        "  \"capability_gap\": \"I had to convert between timezones by hand "
        "because I have no tool for timezone conversion.\"}}\n\n"
        "If frame≠none or nothing qualifies: return the envelope with all "
        "lists empty and capability_gap null."
    )

    #: How much of the turn's own thinking the reflection sees.
    _THOUGHTS_CAP = 4000

    def _turn_thoughts(self, source: str) -> str:
        """The `thought` fields of this turn's ACTION lines, in order, from
        the reasoning record the turn just wrote; the tail is kept when the
        cap is hit. Observations are left out on purpose: they are tool
        output, not the agent's noticing. '' when nothing is found."""
        try:
            records = self._load_reasoning_records()
        except Exception as e:                                     # noqa: BLE001
            logger.warning(f"[{self.character_name}] reasoning records unreadable: {e}")
            return ''
        rec = None
        for r in reversed(records or []):
            if r.get('source') == source and not r.get('autonomous'):
                rec = r
                break
        if not rec:
            return ''
        self._last_turn_seq = rec.get('turn_seq')
        out: List[str] = []
        for line in str(rec.get('working_log') or '').splitlines():
            if not line.startswith('ACTION: '):
                continue
            obj = repair_json_string(line[len('ACTION: '):])
            th = (obj or {}).get('thought') if isinstance(obj, dict) else None
            if isinstance(th, str) and th.strip():
                out.append(th.strip())
        text = "\n".join(f"- {t}" for t in out)
        if len(text) > self._THOUGHTS_CAP:
            text = "[earlier thoughts omitted]\n" + text[-self._THOUGHTS_CAP:]
        return text

    def _check_memory_credit(self, convo: str, entity: str,
                             memories: List[Tuple[str, str, str]]
                             ) -> List[Tuple[str, str, str]]:
        """Ask who said it: return `memories` with those that credit `entity`
        with something `entity` did not say corrected or left out. Each change
        is one row in _CREDIT_CHECKS_FILE. A memory with no usable verdict is
        returned unchanged, and logged."""
        from utils.file_utils import append_jsonl
        result = self._llm_generate(
            [{'role': 'system', 'content': _MEMORY_CREDIT_CHECK.format(
                character=self.character_name, entity=entity)},
             {'role': 'user', 'content':
                "## Exchange\n" + convo + "\n\n## Memories\n"
                + "\n".join(f"{n}. {text}" for n, (text, _c, _p)
                            in enumerate(memories, 1))}],
            max_tokens=8192, is_json=True,
            cot_profile='none', reasoning_effort='none')
        reply = result.text if result.success else None
        rows = reply.get('checks') if isinstance(reply, dict) else None
        checks = {str(r.get('n')): r for r in rows if isinstance(r, dict)
                  } if isinstance(rows, list) else {}
        out: List[Tuple[str, str, str]] = []
        unchecked = 0
        for n, old in enumerate(memories, 1):
            check = checks.get(str(n)) or {}
            verdict = check.get('verdict')
            # The reflection parser reads a bare list as memories, and settles
            # a missing or unknown category and polarity.
            new = self._parse_reflection_payload([check])[1]
            if verdict == 'drop':
                new = []
            elif verdict == 'rewrite' and new:
                text, category, polarity = new[0]
                if old[2] == 'positive':
                    # A rewrite may clear the negative mark, never add it: in
                    # tests, marks it added were on Jill's criticisms, which
                    # would then have been shown to her as [avoid].
                    polarity = 'positive'
                new = [(self._cut_logged(text, _MEMORY_TEXT_LIMIT, 'memory'),
                        category, polarity)]
            else:
                unchecked += verdict != 'keep'
                new = [old]
            out += new
            if new == [old]:
                continue
            append_jsonl(self._memory_dir().parent / _CREDIT_CHECKS_FILE, {
                'verdict': verdict, 'before': old,
                'after': new[0] if new else None,
                'basis': str(check.get('basis') or ''), 'entity': entity,
                'turn_seq': getattr(self, '_last_turn_seq', None)},
                character=self.character_name)
        if unchecked:
            logger.warning(f"[{self.character_name}] memory credit check gave "
                           f"no usable verdict for {unchecked} of "
                           f"{len(memories)}; stored as written")
        return out

    def _remember_what_passed(self, source: str) -> List[str]:
        """Save what stays with the character of something it has just lived
        through (chat.lived_sensors). _reflect_and_remember cannot do this: it
        is told to watch a chat for facts about a user. Tried on one encounter
        on 2026-12-26, it called it roleplay and kept nothing for one
        character, and kept two garbled facts for the other."""
        passed = next((t['text'] for t in reversed(self._build_dialog(source, limit=4))
                       if t['source'] == source), '')
        if not passed or not self._memories_collection_id:
            return []
        prompt = _WHAT_STAYS.format(
            character=self.character_name, who=self.config.get('character') or '',
            passed=passed, thoughts=self._turn_thoughts(source) or 'Nothing.',
            limit=_MEMORY_TEXT_LIMIT)
        for attempt in (1, 2):
            result = self._llm_generate([{'role': 'user', 'content': prompt}],
                                        max_tokens=8192, is_json=True, reasoning_effort='low')
            answer = result.text if result.success else None
            if isinstance(answer, str):
                answer = repair_json_string(answer)
            found = answer.get('memories') if isinstance(answer, dict) else None
            if isinstance(found, list):
                break
            logger.warning(f"[{self.character_name}] what stays: reply {attempt} of 2 not usable")
        else:
            return []
        kept = [t for t in (self._cut_logged(str(m).strip(), _MEMORY_TEXT_LIMIT, 'memory')
                            for m in found[:10] if str(m).strip())
                if self._remember(t, entity=self.character_name)]
        logger.info(f"[{self.character_name}] what stays: {len(kept)} memories")
        return kept

    def _reflect_and_remember(self, source: str, entity: Optional[str] = None,
                              memories: bool = True
                              ) -> Tuple[List[str], List[str], List[str]]:
        """Run a single reflection LLM call over the latest exchange; persist
        memories, user_concerns, agent_concerns. Returns the three written-text
        lists. Failure-tolerant: any error path returns three empty lists.

        `source` selects which exchange to reflect over. `entity` is who the
        result is ABOUT — defaults to source, and they are the same for
        every human channel. They come apart for sensor turns: the exchange
        to read is the sensor's report, but the memories and concerns it
        yields belong to the human counterpart, not to the machine that
        pushed the text (live: 21 memories and 2 user_concerns filed under
        `sensor:factorio-telemetry`, among them standing instructions the
        user had given).

        `memories=False` writes none of the memories the call returns; the
        concern stages are unaffected. The caller sets it for a sensor turn
        on which the character said nothing.
        """
        # Off in workflow mode (src/chat/workflow.py). An engagement runs in
        # a world that is retired unread when it ends, so nothing this call
        # writes is ever read by a later session; within the run its three
        # writing stages duplicate channels that already carry the same
        # content authoritatively — the method document and the brief for
        # memories, and the yielded concern's instruction for the semantic
        # remainder. Stage 4 is the one that does harm: it authors an
        # agent_concern that cannot fire (autonomy off), cannot be revised
        # (the WIP rewrite is autonomous-only) and cannot be superseded (that
        # runs on the autonomous successor path), so it persists as a frozen
        # directive alongside the live one. Default True; getattr so a test
        # stub without the attribute behaves as before.
        if not getattr(self, 'reflection_enabled', True):
            return ([], [], [])
        if not self._memories_collection_id:
            return ([], [], [])
        entity = entity or source
        try:
            dialog = self._build_dialog(source, limit=4)
            if not dialog:
                return ([], [], [])
            convo = "\n".join(f"{t['source']}: {t['text']}" for t in dialog)
            # Already updated with this exchange (discourse runs first), so
            # it must not be offered as a list of what is stored: GLM then
            # stored almost nothing (2026-12-23).
            companion = self._companion_state.get(entity, '').strip()
            # Show the LLM the existing concerns from BOTH collections so it
            # doesn't re-derive ones we already track. Two compact sections,
            # one per collection.
            existing_agent = self._top_active_agent_concerns(n=10)
            existing_user = self._top_active_user_concerns(n=10)
            # Memory neighbors near the dialog topic — used by the LLM to
            # avoid re-emitting a memory we already hold (write-time
            # dedupe). Threshold lower than auto-RAG (0.4 vs 0.5) and
            # k larger (8 vs 3) because false-positives here suppress a
            # write that *might* be redundant; false-negatives produce a
            # duplicate. Suppression is the cheaper failure mode.
            existing_memories = self._recall(convo, k=8, threshold=0.4)
            # Pending fire outcomes (STAGE 6): read-only registry peek.
            # Empty on most turns — everything stage-6 below is gated on
            # this list so the empty-registry prompt stays byte-identical
            # to pre-capture behavior. Load failure → [] (stays pending).
            pending_fires = self._load_pending_fire_outcomes()
            # STAGE 7 inputs: the agent's own thoughts from this turn's
            # action loop (never the observations — those are tool output)
            # and memories that came close this week without being used.
            thoughts = self._turn_thoughts(source)
            near = []
            try:
                near = self._near_miss_recurrent()
            except Exception as e:                                 # noqa: BLE001
                logger.warning(f"[{self.character_name}] near-miss read failed: {e}")
            # STAGE 8 inputs: the fresh EXPECT line of each shown concern,
            # keyed by the text the model sees so a check resolves back.
            shown_expect: Dict[str, Tuple[str, str, Dict[str, Any], str, float]] = {}
            for nid, text, _a, p in existing_agent[:5]:
                ex = self.expect_line(p, 'agent')
                if ex:
                    shown_expect[text] = (nid, 'agent', p, ex[0], ex[1])
            for nid, text, _s, p in existing_user[:5]:
                ex = self.expect_line(p, 'user')
                if ex:
                    shown_expect[text] = (nid, 'user', p, ex[0], ex[1])
            template = self._REFLECT_SYS
            if getattr(self, '_lived_sensors', None):
                head, rest = template.split('STAGE 1 — Frame check.', 1)
                template = head + _LIVED_FRAME + 'STAGE 2 — ' + rest.split('STAGE 2 — ', 1)[1]
            sys_msg = template.format(
                character=self.character_name, entity=entity,
                narrowness_rule=_CONCERN_INSTRUCTION_NARROWNESS_RULE,
                meaning_rule=(_MEANING_RULE_HUMAN.format(entity=entity)
                              if source == 'User' else ''),
                mood_skip=_MOOD_SKIP_HUMAN if source == 'User' else _MOOD_SKIP)
            if thoughts or near:
                sys_msg += "\n\n" + _REFLECT_STAGE7_RULE.format(
                    character=self.character_name, entity=entity)
            if shown_expect:
                sys_msg += "\n\n" + _REFLECT_STAGE8_RULE.format(
                    character=self.character_name, entity=entity)
            if pending_fires:
                sys_msg += "\n\n" + _REFLECT_STAGE6_RULE
            user_parts = []
            if companion:
                user_parts.append(
                    "## Existing companion model (background, for "
                    "understanding the exchange. Apply the STAGE 2 rules as "
                    "if this section were absent: take memories only from "
                    "what is said under \"## Latest exchange\", never from "
                    "here, and do not skip a fact because it is also here)\n"
                    + companion)
            if existing_memories:
                mem_lines = []
                for text, cat, pol, *_rest in existing_memories:
                    marker = '[avoid] ' if pol == 'negative' else ''
                    mem_lines.append(f"- ({cat}) {marker}{text}")
                user_parts.append(
                    "## Existing memories (do NOT re-emit anything "
                    "semantically equivalent to these; emit only NEW or "
                    "genuinely-refining memories)\n" + "\n".join(mem_lines))
            if existing_user:
                # Context rides along so dedup / update / close judgments
                # see content, not just terse headlines (reduces
                # thematic-sibling creation).
                lines = []
                for _nid, text, _s, p in existing_user:
                    ctx = str((p or {}).get('context', '') or '').strip()
                    lines.append(f"- {text} — {ctx[:100]}" if ctx else f"- {text}")
                    if text in shown_expect and shown_expect[text][1] == 'user':
                        lines.append(f"    EXPECT: {shown_expect[text][3]}")
                user_parts.append(
                    "## Existing user_concerns (do NOT re-emit; emit only "
                    "NEW user_concerns this exchange surfaced)\n" + "\n".join(lines))
            if existing_agent:
                lines = []
                for _nid, text, _a, _p in existing_agent:
                    lines.append(f"- {text}")
                    if text in shown_expect and shown_expect[text][1] == 'agent':
                        lines.append(f"    EXPECT: {shown_expect[text][3]}")
                from chat.concerns import _AGENT_CONCERN_POPULATION_CAP as _cap
                n_active = self._active_nonseed_agent_count()
                cap_line = (f"{n_active} of {_cap} active. "
                            + ("At the cap: a new one is refused."
                               if n_active >= _cap else ""))
                user_parts.append(
                    "## Existing agent_concerns (do NOT re-emit; emit only "
                    "NEW agent_concerns this exchange surfaced)\n" + cap_line.strip() + "\n"
                    + "\n".join(lines))
            if thoughts:
                user_parts.append(
                    f"## What {self.character_name} thought while reasoning this turn\n"
                    + thoughts)
            if near:
                user_parts.append(
                    "## Memories that came close this week and were not used\n"
                    + "\n".join(f"- ({count}×) {t[:120]}" for _nid, count, t in near))
            if pending_fires:
                # Identity + reach-back beyond the 4-turn dialog window;
                # the reaction evidence itself is usually already in the
                # dialog above (auto_say lines to the same entity).
                lines = [
                    f"- [{r.get('fire_id', '')}] concern: "
                    f"{r.get('concern_text', '')} — {self.character_name} "
                    f"did/said: {r.get('reply_digest', '')} "
                    f"({int(r.get('user_turns_since', 0) or 0)} user turns ago)"
                    for r in pending_fires]
                user_parts.append(
                    "## Recent autonomous acts awaiting outcome\n"
                    + "\n".join(lines))
            user_parts.append("## Latest exchange\n" + convo)
            # Key list grows `fire_outcomes` only when the section above
            # was shown — byte-identical otherwise (KV-cache stability).
            return_keys = ("frame, memories, user_concerns, "
                           "user_concerns_updated, user_concerns_closed, "
                           "agent_concerns")
            if pending_fires:
                return_keys += ", fire_outcomes"
            if thoughts or near:
                return_keys += ", candidates"
            if shown_expect:
                return_keys += ", expectation_checks"
            user_parts.append(
                f"Return the JSON object now (keys: {return_keys}). All "
                "lists empty if frame≠none or nothing qualifies.")
            # Thinking off, positively: reflection is synthesis over a fixed
            # prompt. Omission means the server's default, which on Jill's
            # Qwen3.8 Flash Next container was thinking on (2026-09-07:
            # 2,726 reasoning tokens and 48 s for one memory pass). Never
            # runs in workflow mode, so cloud routes are unaffected.
            user_text = "\n\n".join(user_parts)
            logger.info(f"[{self.character_name}] reflection input: {len(user_text)} chars; "
                        f"thoughts {len(thoughts)} chars, near-misses {len(near)}, "
                        f"expectations shown {len(shown_expect)}")
            # An unreadable reply loses the whole turn, so it is asked for once
            # more. In replay a second request was readable every time.
            for attempt in (1, 2):
                result = self._llm_generate(
                    [{'role': 'system', 'content': sys_msg},
                     {'role': 'user', 'content': user_text}],
                    max_tokens=8192, is_json=True,
                    cot_profile='none', reasoning_effort='none')
                if not result.success:
                    return ([], [], [])
                payload = result.text
                try:
                    _preview = json.dumps(payload) if not isinstance(payload, str) else payload
                except Exception:
                    _preview = repr(payload)
                logger.info(f"[{self.character_name}] reflection raw: {_preview[:800]}")
                if not isinstance(payload, str):
                    break
                raw_reply, payload = payload, repair_json_string(payload)
                if payload is not None:
                    break
                logger.warning(
                    f"[{self.character_name}] reflection reply {attempt} of 2 "
                    f"is not readable JSON: {raw_reply!r}")
            else:
                logger.warning(f"[{self.character_name}] nothing from this "
                               f"turn is stored")
                return ([], [], [])

            (frame, raw_memories, raw_user_concerns, raw_user_concerns_updated,
             raw_user_concerns_closed, raw_agent_concerns) = (
                self._parse_reflection_payload(payload))

            if frame != _REFLECT_FRAME_OK:
                logger.info(
                    f"[{self.character_name}] reflection suppressed "
                    f"(frame={frame!r}) — nothing written")
                return ([], [], [])

            # Capability gap (STAGE 5): {character} lacked a tool this turn.
            # Routed to the self-extension concern (WIP + evidence bump),
            # not the memory/concern lists. Read straight off the payload —
            # _parse_reflection_payload doesn't carry it.
            if isinstance(payload, dict):
                gap = str(payload.get('capability_gap') or '').strip()
                if gap and gap.lower() not in ('null', 'none'):
                    self._record_capability_gap(gap)

            # Fire outcomes (STAGE 6): judged acts leave the pending
            # registry and land in autonomy.jsonl. Read straight off the
            # payload like capability_gap — _parse_reflection_payload
            # doesn't carry it. Gated on pending_fires: we only accept
            # judgments for records the LLM was actually shown.
            if isinstance(payload, dict) and pending_fires:
                self._apply_fire_outcome_judgments(
                    payload.get('fire_outcomes'), pending_fires)

            # STAGE 7 / 8 (shadow): rows to <memory>/, nothing created or
            # bumped unless the flags in concerns.py say so. Gated on the
            # sections having been shown, like fire_outcomes.
            if isinstance(payload, dict):
                turn_seq = getattr(self, '_last_turn_seq', None)
                if thoughts or near:
                    cands = payload.get('candidates')
                    if isinstance(cands, list) and cands:
                        try:
                            n = self._log_concern_candidates(
                                [c for c in cands if isinstance(c, dict)], turn_seq, entity)
                            logger.info(f"[{self.character_name}] reflection: {n} candidate(s) logged")
                        except Exception as e:                     # noqa: BLE001
                            logger.warning(f"[{self.character_name}] candidate log failed: {e}")
                if shown_expect:
                    checks = payload.get('expectation_checks')
                    if isinstance(checks, list) and checks:
                        try:
                            n = self._log_expectation_checks(
                                [c for c in checks if isinstance(c, dict)], shown_expect, turn_seq)
                            logger.info(
                                f"[{self.character_name}] reflection: {n} of "
                                f"{len(checks)} emitted expectation check(s) logged; "
                                f"{len(shown_expect)} shown")
                        except Exception as e:                     # noqa: BLE001
                            logger.warning(f"[{self.character_name}] expectation log failed: {e}")

            mems_written: List[str] = []
            if not memories and raw_memories:
                # One row per withheld memory in memories.jsonl, so the
                # trial can grade what was lost and a wanted one can be
                # stored later with its category and polarity.
                for text, category, polarity in raw_memories:
                    self._write_memory_event({
                        'event': 'withheld_silent_sensor_turn',
                        'text': text, 'category': category,
                        'polarity': polarity, 'entity': entity,
                        'source': source, 'trigger': 'reflection'})
                logger.info(f"[{self.character_name}] reflection: "
                            f"{len(raw_memories)} memories not written "
                            f"(silent sensor turn)")
                raw_memories = []
            # The human's own turns only: on turns of other agents the check
            # corrected nothing on balance, and a sensor report holds no
            # words of the human's to check against.
            if raw_memories and source == 'User':
                raw_memories = self._check_memory_credit(
                    convo, entity, raw_memories)
            for text, category, polarity in raw_memories:
                text = self._cut_logged(text, _MEMORY_TEXT_LIMIT, 'memory')
                if self._remember(text, entity=entity, category=category,
                                  polarity=polarity):
                    mems_written.append(text)

            user_cons_written: List[str] = []
            for text, context in raw_user_concerns:
                text = self._cut_logged(text, 240, 'user concern')
                if self._add_user_concern(text, entity=entity, context=context):
                    user_cons_written.append(text)

            # Updates: the exchange materially developed an existing
            # concern — rewrite its context (current-state, not changelog).
            # Resolved against the same top-K list the LLM was shown.
            user_cons_updated: List[str] = []
            for text, context in raw_user_concerns_updated:
                nid = self._resolve_user_concern_by_text(text, existing_user)
                if not nid:
                    logger.info(
                        f"[{self.character_name}] reflection update skipped — "
                        f"no match for {text[:80]!r}")
                    continue
                if self._update_user_concern_context(nid, context):
                    user_cons_updated.append(text)

            # Closures: the missing half of the single-patch design — the
            # reflection LLM saw evidence this exchange that an existing
            # concern is resolved. Resolve text → note id against the same
            # top-K list it was shown (exact match first, then the 0.8
            # recurrence search) and mark satisfied. Reopens automatically
            # via recurrence bump if the theme genuinely returns.
            user_cons_closed: List[str] = []
            for text in raw_user_concerns_closed:
                nid = self._resolve_user_concern_by_text(text, existing_user)
                if not nid:
                    logger.info(
                        f"[{self.character_name}] reflection close skipped — "
                        f"no match for {text[:80]!r}")
                    continue
                ok, err = self._set_concern_status(nid, 'satisfied')
                if ok:
                    user_cons_closed.append(text)
                else:
                    logger.warning(
                        f"[{self.character_name}] reflection close failed "
                        f"for {nid}: {err}")

            agent_cons_written: List[str] = []
            for c in raw_agent_concerns:
                text = self._cut_logged(c.get('text', ''), 240, 'agent concern')
                # rhythm_source is no longer solicited by the prompt — its
                # only runtime consumer is a legacy pre-category fallback
                # in _is_one_shot_concern, so asking the model for it cost
                # prompt space and a decision it made badly (observed:
                # 'urgency' paired with a 24h rhythm). Reflection-authored
                # concerns are all 'default' now, which is accurate: as far
                # as provenance goes, this stage is guessing. The parser
                # still reads the key if a model volunteers it.
                if self._add_agent_concern(
                        text, entity=entity,
                        provenance='asserted',
                        seed=False,
                        rhythm_hours=c.get('rhythm_hours'),
                        rhythm_source=c.get('rhythm_source') or 'default',
                        instruction=c.get('instruction'),
                        category=c.get('category') or 'durable'):
                    agent_cons_written.append(text)

            if (mems_written or user_cons_written or user_cons_updated
                    or user_cons_closed or agent_cons_written):
                logger.info(
                    f"[{self.character_name}] reflection wrote "
                    f"{len(mems_written)} memory(s), "
                    f"{len(user_cons_written)} user_concern(s) "
                    f"(+{len(user_cons_updated)} updated, "
                    f"+{len(user_cons_closed)} closed), "
                    f"{len(agent_cons_written)} agent_concern(s) "
                    f"from {source}")
            return (mems_written, user_cons_written, agent_cons_written)
        except Exception as e:
            logger.warning(f"[{self.character_name}] _reflect_and_remember failed: {e}")
            return ([], [], [])

    @staticmethod
    def _parse_reflection_payload(
            payload: Any
    ) -> Tuple[str, List[Tuple[str, str, str]], List[Tuple[str, str]],
               List[Tuple[str, str]], List[str], List[Dict[str, Any]]]:
        """Normalize reflection output to (frame, memories, user_concerns,
        user_concerns_updated, user_concerns_closed, agent_concerns).
        memories: list of (text, category, polarity) tuples. Polarity is
                  'positive' (default) or 'negative'.
        user_concerns: list of (text, context) tuples; context may be ''.
        user_concerns_updated: list of (text, context) tuples — text names
                               an existing concern, context is its rewrite.
                               Entries without a context are dropped.
        user_concerns_closed: list of text strings naming existing
                              user_concerns the exchange showed resolved.
        agent_concerns: list of dicts with keys text, instruction,
                        rhythm_hours, rhythm_source, category (any may be
                        missing/None; category normalizes to
                        one_shot|durable, default durable).

        Accepts:
          - New envelope: {"frame", "memories", "user_concerns",
            "user_concerns_updated", "user_concerns_closed",
            "agent_concerns"} (updated/closed keys optional)
          - Legacy envelope with single "concerns" key (single-channel design):
            all concerns are routed to agent_concerns; cadence_hours field is
            read as rhythm_hours.
          - Bare list of strings: assumed frame=none, treated as memories.
        Anything else returns ('unknown', [], [], [], [], []) — caller treats
        non-`none` frame as suppression so this fails safe.
        """

        def _normalize_memories(raw: Any) -> List[Tuple[str, str, str]]:
            out: List[Tuple[str, str, str]] = []
            if not isinstance(raw, list):
                return out
            for item in raw:
                if isinstance(item, str) and item.strip():
                    out.append((item.strip(), 'fact', 'positive'))
                elif isinstance(item, dict):
                    t = str(item.get('text', '') or '').strip()
                    c = str(item.get('category', 'fact') or 'fact').strip().lower()
                    if c not in _MEMORY_CATEGORIES:
                        c = 'fact'
                    p = str(item.get('polarity', 'positive') or 'positive').strip().lower()
                    if p not in ('positive', 'negative'):
                        p = 'positive'
                    if t:
                        out.append((t, c, p))
            return out

        def _normalize_user_concern_texts(raw: Any) -> List[str]:
            out: List[str] = []
            if not isinstance(raw, list):
                return out
            for item in raw:
                if isinstance(item, str) and item.strip():
                    out.append(item.strip())
                elif isinstance(item, dict):
                    t = str(item.get('text', '') or '').strip()
                    if t:
                        out.append(t)
            return out

        def _normalize_user_concern_pairs(raw: Any,
                                          require_context: bool = False
                                          ) -> List[Tuple[str, str]]:
            """(text, context) pairs. Bare strings get context='' unless
            require_context (the updated key is meaningless without one)."""
            out: List[Tuple[str, str]] = []
            if not isinstance(raw, list):
                return out
            for item in raw:
                if isinstance(item, str) and item.strip():
                    if not require_context:
                        out.append((item.strip(), ''))
                elif isinstance(item, dict):
                    t = str(item.get('text', '') or '').strip()
                    c = str(item.get('context', '') or '').strip()
                    if t and (c or not require_context):
                        out.append((t, c))
            return out

        def _normalize_agent_concerns(raw: Any) -> List[Dict[str, Any]]:
            out: List[Dict[str, Any]] = []
            if not isinstance(raw, list):
                return out
            for item in raw:
                if isinstance(item, str) and item.strip():
                    out.append({'text': item.strip(), 'instruction': None,
                                'rhythm_hours': None, 'rhythm_source': 'default',
                                'category': 'durable'})
                elif isinstance(item, dict):
                    t = str(item.get('text', '') or '').strip()
                    if not t:
                        continue
                    instr = item.get('instruction')
                    rhythm_h = item.get('rhythm_hours')
                    if rhythm_h is None:
                        rhythm_h = item.get('cadence_hours')   # legacy field
                    if rhythm_h is None and item.get('cadence_days') is not None:
                        try:
                            rhythm_h = float(item.get('cadence_days')) * 24.0
                        except (TypeError, ValueError):
                            rhythm_h = None
                    src = str(item.get('rhythm_source', 'default') or 'default').strip().lower()
                    if src not in ('external', 'urgency', 'default'):
                        src = 'default'
                    cat = str(item.get('category', '') or '').strip().lower()
                    if cat not in ('one_shot', 'durable'):
                        cat = 'durable'
                    out.append({
                        'text': t,
                        'instruction': str(instr).strip() if instr else None,
                        'rhythm_hours': rhythm_h,
                        'rhythm_source': src,
                        'category': cat,
                    })
            return out

        # Old shape — bare list. Assume frame=none, all memories.
        if isinstance(payload, list):
            return (_REFLECT_FRAME_OK, _normalize_memories(payload),
                    [], [], [], [])

        if isinstance(payload, dict):
            frame = str(payload.get('frame', '') or '').strip().lower() or 'unknown'
            mems = _normalize_memories(payload.get('memories', []))
            user_cons = _normalize_user_concern_pairs(
                payload.get('user_concerns', []))
            user_cons_updated = _normalize_user_concern_pairs(
                payload.get('user_concerns_updated', []), require_context=True)
            user_cons_closed = _normalize_user_concern_texts(
                payload.get('user_concerns_closed', []))
            # Prefer the new agent_concerns field; fall back to legacy
            # single-channel `concerns` (route to agent collection).
            agent_cons_raw = payload.get('agent_concerns')
            if agent_cons_raw is None:
                agent_cons_raw = payload.get('concerns', [])
            agent_cons = _normalize_agent_concerns(agent_cons_raw)
            return (frame, mems, user_cons, user_cons_updated,
                    user_cons_closed, agent_cons)

        return ('unknown', [], [], [], [], [])
