"""A read-only page that shows, turn by turn, why a character did what it did.

    python src/turn_viewer.py scenarios/<world> [--port 8790]

Reads the files of one world folder; needs no running character. It shows what
was recorded, in the words recorded, and chooses or summarises nothing. Plan:
docs/proposals/2026-12-27-turn-viewer.md.
"""
import argparse
import difflib
import json
import re
from collections import Counter
from datetime import datetime
from html import escape
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlencode, urlparse

from chat.zenoh_io import PRIVATE_NOTE
from places.places import LATELY, Places
from utils.json_utils import is_marked

# Worlds whose people have not been asked. Draconia's was here until 2026-12-27,
# when the private mark existed, she had tried it and had told the others.
NOT_YET = {'jill_chat'}

_HEAD = re.compile(r'^={80}\n\[[^\n]* UTC\] source=[^\n]*\n={80}\n', re.M)
_MORE = re.compile(r'^USER: \[\+\d+ chars; first (\d+) unchanged from previous iteration\]\n', re.M)
_ITER = re.compile(r'^--- iter (\d+) ---\n', re.M)
_CONCERN = re.compile(r'^\[(\S+) ([\d.]+)\] (.*)$', re.S)
_DIGEST = re.compile(r'^### trace #(\d+) \(turn from [^\n]*?\): (.*)$', re.M)


def _lines(path: Path) -> list:
    if not path.exists():
        return []
    out = []
    for ln in path.read_text(encoding='utf-8').splitlines():
        if ln.strip():
            try:
                out.append(json.loads(ln))
            except json.JSONDecodeError:
                out.append({'damaged': ln})     # shown as such, never hidden
    return out


def split_prompts(session: str) -> list:
    """The prompt at each step of one session of chat_trace.txt. The file
    holds the first whole and then only what was added; `first N unchanged`
    counts the characters of the USER part that stay."""
    first, *rest = re.split(r'^(?=USER: \[\+)', session, flags=re.M)
    system, _, user = first.partition('\nUSER:\n')
    user = user.partition('\n\nASSISTANT:\n')[0]
    prompts = [(system, user)]
    for part in rest:
        m = _MORE.match(part)
        added = part[m.end():].partition('\n\nASSISTANT:\n')[0]
        user = user[:int(m.group(1))] + added
        prompts.append((system, user))
    return prompts


def steps(turn: dict) -> list:
    """Each step's action, as a dict, and what came back."""
    parts = _ITER.split(turn.get('working_log') or '')[1:]
    out = []
    for body in parts[1::2]:
        raw, _, back = body.partition('\n$step')
        raw = raw.removeprefix('ACTION: ').strip()
        try:
            action = json.loads(raw)
        except json.JSONDecodeError:
            action = {'action': raw}
        out.append((action, ('$step' + back).strip() if back else ''))
    return out


class Person:
    def __init__(self, folder: Path):
        m = folder / 'memory'
        self.name = folder.name
        self.turns = {t['turn_seq']: t for t in _lines(m / 'reasoning_trace.jsonl') if 'turn_seq' in t}
        self.events = _lines(m / 'memories.jsonl')
        self.misses = _lines(m / 'near_misses.jsonl')
        self.reasoning = _lines(m / 'model_reasoning.jsonl')
        text = (m / 'chat_trace.txt').read_text(encoding='utf-8') if (m / 'chat_trace.txt').exists() else ''
        self.sessions = _HEAD.split(text)[1:]
        self.memories = {e['note_id']: e for e in self.events if e.get('event') == 'write'}

    def before(self, seq: int) -> list:
        return [t for s, t in sorted(self.turns.items()) if s < seq]

    def window(self, seq: int) -> tuple:
        """From the end of the turn before to the end of this one."""
        earlier = self.before(seq)
        return (earlier[-1]['ts'] if earlier else ''), self.turns[seq]['ts']

    def session(self, seq: int):
        """The prompts of a turn, or None if the two files do not match."""
        order = sorted(self.turns)
        return self.sessions[order.index(seq)] if len(order) == len(self.sessions) else None

    def gone(self, by: str) -> set:
        """The memories out of use at a time: superseded or retired, and not
        restored since."""
        out = set()
        for e in self.events:
            if e.get('ts', '') <= by:
                if e.get('event') in ('superseded', 'retired'):
                    out.add(e['note_id'])
                elif e.get('event') == 'restored':
                    out.discard(e['note_id'])
        return out


def load(world: Path) -> dict:
    return {f.name: Person(f) for f in sorted(world.iterdir())
            if (f / 'memory' / 'reasoning_trace.jsonl').exists()}


class Private:
    """What the page must not show, given what the characters marked private
    (`"private": true` on act, agent-say or respond).

    A turn is `closed` when something private was done in it or reached the
    person in it: the page then shows only that it took place. It is `veiled`
    when something private was before the person, in the prompt or in the
    orientation: the page then shows what was openly said and done, and none
    of the thinking. What follows from such turns is not shown either."""

    def __init__(self, people: dict, record: list):
        self.people, self.record = people, record
        self.said = {ln['what'] for ln in record if ln.get('private') and ln.get('what')}
        for p in people.values():
            for t in p.turns.values():
                self.said |= {str(a[k]) for a, _ in steps(t) if is_marked(a.get('private')) for k in ('text', 'do', 'say') if a.get(k)}
                if t.get('private'):
                    self.said.add(t['raw_response'])
        self.closed = {p.name: {s for s, t in p.turns.items() if self._closed(t)} for p in people.values()}
        self.kept = {p.name: {m['text'] for m in p.memories.values() if m.get('source_turn_seq') in self.closed[p.name]}
                     for p in people.values()}
        self.veiled = {p.name: {s for s, t in p.turns.items() if s not in self.closed[p.name] and self._veiled(p, t)}
                       for p in people.values()}

    def _closed(self, t: dict) -> bool:
        whole = '\n'.join([t.get('user_input') or '', t.get('raw_response') or '', *(back for _, back in steps(t))])
        return bool(t.get('private') or PRIVATE_NOTE in whole or any(is_marked(a.get('private')) for a, _ in steps(t))
                    or any(x in whole for x in self.said if len(x) > 11))

    def _veiled(self, p: Person, t: dict) -> bool:
        if self.closed[p.name] & set(t.get('prefix_trace_refs') or []):
            return True
        # What Places.lately and Places.did gave to the orientation.
        reached = [ln for ln in self.record if ln.get('what') and when(ln['time']) <= when(t['ts'])]
        if any(ln.get('private') for own in ([ln for ln in reached if p.name in ln['who']], [ln for ln in reached if ln.get('by') == p.name])
               for ln in own[-LATELY:]):
            return True
        shown = '\n'.join([*(t.get('recall_hits') or []), p.session(t['turn_seq']) or ''])
        return any(x in shown for x in self.said | self.kept[p.name] if len(x) > 11)

    def since(self, p: Person, seq: int) -> bool:
        """Whether anything private came before a turn."""
        return any(s < seq for s in self.closed[p.name])

    def memory(self, p: Person, note: str) -> bool:
        return p.memories.get(note, {}).get('source_turn_seq') in self.closed[p.name] | self.veiled[p.name]

    def view(self, p: Person, who: str, seq: int) -> bool:
        """Whether the view of somebody was rewritten after a closed turn."""
        return any(s < seq and p.turns[s]['source'] == who for s in self.closed[p.name])

    def concern(self, p: Person, text: str) -> bool:
        """Whether a concern was first shown after something private."""
        first = next((s for s, t in sorted(p.turns.items()) if text in concerns(t)), None)
        return first is None or self.since(p, first)


# ---- html ----
E = lambda x: escape(str(x))
when = lambda ts: datetime.fromisoformat(ts).astimezone()
url = lambda **k: '/?' + urlencode(k)
pre = lambda x: f'<pre>{E(x)}</pre>'
fold = lambda title, body: f'<details><summary>{E(title)}</summary>{body}</details>'
box = lambda title, body: f'<section><h3>{title}</h3>{body}</section>'
rows = lambda pairs: '<dl>' + ''.join(f'<dt>{a}</dt><dd>{b}</dd>' for a, b in pairs if b) + '</dl>'


LEFT_OUT = '<span class="tag">(something private)</span>'
LEFT_OUT_VIEW = '<p>{}: <span class="tag">not shown, because it was rewritten after something private</span></p>'


def kind(source: str) -> str:
    return {'sensor:surroundings': 'what happened around', 'sensor:afterwards': 'looking back',
            'User': 'message from Bruce'}.get(source) or (
                source.removeprefix('sensor:') if source.startswith('sensor:') else f'message from {source}')


def outcome(t: dict) -> str:
    c = Counter(a.get('tool', 'unreadable action') for a, _ in steps(t))
    said = t.get('raw_response') not in ('', '(no reply)', None)
    c.pop('respond', None)
    return ', '.join(f'{k} {n}' if n > 1 else k for k, n in c.items()) or ('replied' if said else 'let it pass')


def mem_link(p: Person, note: str, text: str) -> str:
    return f'<a href="{E(url(who=p.name, view="memory", id=note))}">{E(text)}</a>'


def recalled(p: Person, t: dict) -> list:
    """(note_id, text) for each memory the prompt held."""
    out = []
    for h in t.get('recall_hits') or []:
        m = re.match(r'\[(Note_\d+)[^\]]*\]\s*(.*)', h, re.S)
        out.append((m.group(1), m.group(2)) if m else ('', h))
    return out


def misses(p: Person, seq: int) -> list:
    a, b = p.window(seq)
    return [m for m in p.misses if a < m.get('ts', '') <= b]


def concerns(t: dict) -> dict:
    found = (_CONCERN.match(c) for c in t.get('active_concerns') or [])
    return {m.group(3): m.group(2) for m in found if m}


def orientation_reasoning(p: Person, t: dict) -> str:
    """The model's reasoning in the call that wrote a turn's orientation: the
    call whose answer holds sentences that stand in it."""
    for rec in p.reasoning:
        try:
            answer = json.loads(rec['output'])
        except (json.JSONDecodeError, KeyError):
            continue
        said = [v for v in answer.values() if isinstance(v, str) and len(v) > 20] if isinstance(answer, dict) and 'tool' not in answer else []
        if any(' '.join(v.split()) in t['orientation'] for v in said):
            return rec['reasoning']
    return ''


def causes(people: dict, p: Person, t: dict) -> str:
    other = people.get(t['source'])
    if not other:
        return ''
    sent = [s for s, o in other.turns.items() if o['ts'] <= t['ts'] and (
        o.get('raw_response') == t['user_input']
        or any(a.get('text') == t['user_input'] for a, _ in steps(o)))]
    if len(sent) != 1:
        return f'{len(sent)} turns of {E(other.name)} hold exactly these words, so the cause is not certain.'
    return f'<a href="{E(url(who=other.name, turn=sent[0]))}">{E(other.name)} {sent[0]}</a>'


def turn_page(people: dict, p: Person, seq: int, private: Private) -> str:
    if seq in private.closed[p.name]:
        return box('Private', f'Something in this turn was marked private. The page shows that it took place, and nothing of it.')
    t, st = p.turns[seq], steps(p.turns[seq])
    veiled = seq in private.veiled[p.name]
    thinking = {r['output'].strip(): r['reasoning'] for r in p.reasoning if 'output' in r}
    session = p.session(seq)
    prompts = split_prompts(session) if session else []
    out = [box('What started it', rows([
        (E(kind(t['source'])), pre(t['user_input'])), ('Caused by', causes(people, p, t))]))]
    if veiled:
        out.append(box('Not shown', f'Something marked private was before {E(p.name)} on this turn. What {E(p.name)} said and did openly is below; the orientation, the reasons and what came of it are left out.'))
    if t.get('orientation') and not veiled:
        head, _, lines = t['orientation'].partition('\n')
        raw = orientation_reasoning(p, t)
        out.append(box('Orientation', f'<p class="tag" style="margin-top:0">Written by a separate model call before the first step, and given to {E(p.name)} as guidance. '
                       f'It is not what {E(p.name)} thought.</p>'
                       + rows([(E(k.removeprefix('- ')), E(v)) for k, s, v in (ln.partition(': ') for ln in lines.splitlines()) if s])
                       + (fold('The reasoning behind it', pre(raw)) if raw else '')))

    near = misses(p, seq)
    view = '' if private.view(p, t['source'], seq) else t.get('companion_state') or ''
    body = rows([
        ('Came to mind', '<br>'.join(LEFT_OUT if private.memory(p, n) else mem_link(p, n, x) for n, x in recalled(p, t)) or 'Nothing.'),
        ('Nearly came to mind <span class="tag">matched by time</span>', '<br>'.join(
            (LEFT_OUT if private.memory(p, m['note_id']) else mem_link(p, m['note_id'], p.memories.get(m['note_id'], {}).get('text', m['note_id'])))
            + f' <span class="tag">ranked {m["rank"]} of {m["of"]}</span>' for m in near)),
        (f'View of {E(t["source"])}', view and fold(f'{len(view):,} characters', pre(view))),
        ('Concerns shown', '<br>'.join(f'{LEFT_OUT if private.concern(p, c) else E(c)} <span class="tag">{v}</span>' for c, v in concerns(t).items()) or 'None.')])
    if private.since(p, seq):
        body += '<div class="warn">The prompts are not shown: they may hold what came of something private.</div>'
    elif prompts:
        system, user = prompts[0]
        short = [(int(n), d) for n, d in _DIGEST.findall(user) if int(n) in p.turns]
        if short:
            body += '<div class="warn" style="margin-top:12px">Shortened in this prompt: ' + ''.join(fold(
                f'turn {n}, {kind(p.turns[n]["source"])}: {len(p.turns[n]["user_input"]):,} characters became one line',
                f'<div class="two"><div><b>What reached {E(p.name)} then</b>{pre(p.turns[n]["user_input"])}</div>'
                f'<div><b>What this prompt showed</b>{pre(d)}</div></div>') for n, d in short) + '</div>'
        whole = system + '\n' + user
        parts = re.split(r'^(?=## )', whole, flags=re.M)
        body += fold(f'The prompt at the start: {len(whole):,} characters in {len(parts)} sections', ''.join(
            fold(f'{s.splitlines()[0][:90] if s.strip() else "(empty)"}: {len(s):,}', pre(s)) for s in parts))
    else:
        body += '<div class="warn">The prompts are not shown: chat_trace.txt and reasoning_trace.jsonl hold different numbers of turns.</div>'
    if not veiled:
        out.append(box(f'What {E(p.name)} had at the start', body))

    for i, (a, back) in enumerate(st):
        did = {k: v for k, v in a.items() if k not in ('thought', 'points', 'tool')}
        # Notes to oneself and look-ups in one's own memory are not open doings.
        if (veiled or private.since(p, seq)) and a.get('tool') not in ('act', 'agent-say', 'respond'):
            did, back = {'': 'Not shown: it may hold something private.'}, ''
        raw = next((r for o, r in thinking.items() if _same(o, a)), '')
        prompt = i and i < len(prompts) and not private.since(p, seq) and fold(f'The prompt as it was at step {i + 1}', pre('\n'.join(prompts[i])))
        out.append(box(f'Step {i + 1} <span class="tag">{E(a.get("tool", "unreadable action"))}</span>', rows([
            ('Reason', not veiled and E(a.get('thought', ''))),
            ('Did', '<br>'.join(f'<span class="tag">{E(k)}</span> {E(v)}' for k, v in did.items() if v) or 'Nothing: ended the turn.'),
            ('Came back', back and pre(back)),
            ('Claims and sources', not veiled and a.get('points') and pre(json.dumps(a['points'], ensure_ascii=False, indent=1)))])
            + (fold('The model\u2019s own reasoning before this step', pre(raw)) if raw and not veiled else '') + (prompt or '')))
    if t.get('raw_response') not in ('', '(no reply)', None):
        out.append(box('The reply', f'<blockquote>{E(t["raw_response"])}</blockquote>'))

    if veiled:
        return ''.join(out)
    later = [x for s, x in sorted(p.turns.items()) if s > seq]
    after = next((x for x in later if x['source'] == t['source'] and x.get('companion_state')), None)
    change = []
    if after and view and not private.view(p, t['source'], after['turn_seq']):
        change = [f'<span class="add">+ {E(d[2:])}</span>' if d[0] == '+' else f'<del>{E(d[2:])}</del>'
                  for d in difflib.ndiff(view.splitlines(), after['companion_state'].splitlines()) if d[0] in '+-']
    levels = []
    for c, v in concerns(t).items():
        if private.concern(p, c):
            continue
        n = next(((x['turn_seq'], concerns(x)[c]) for x in later if c in concerns(x)), None)
        levels.append(f'{E(c)}: {v}, ' + (f'then {n[1]} at turn {n[0]}' if n else 'not shown again'))
    out.append(box('What changed afterwards', rows([
        ('Memories saved', '<br>'.join('+ ' + mem_link(p, n, m['text']) for n, m in p.memories.items()
                                       if m.get('source_turn_seq') == seq) or 'None.'),
        (f'View of {E(t["source"])}, by turn {after["turn_seq"] if after else ""}', '<br>'.join(change)),
        ('Concerns, next time shown', '<br>'.join(levels) and '<br>'.join(levels) + '<br><span class="tag">The cause is not recorded.</span>')])))
    return ''.join(out)


def _same(output: str, action: dict) -> bool:
    try:
        return json.loads(output) == action
    except json.JSONDecodeError:
        return False


def then_page(p: Person, seq: int, private: Private) -> str:
    earlier, now = p.before(seq), p.turns[seq]
    views = {t['source']: t['companion_state'] for t in [*earlier, now] if t.get('companion_state')}
    known = {}
    for t in [*earlier, now]:
        known.update({c: (v, t['turn_seq']) for c, v in concerns(t).items()})
    # Memories are saved some seconds after the turn they come from.
    gone = p.gone(now['ts'])
    mems = [(n, m) for n, m in p.memories.items() if m['ts'] <= now['ts'] and m.get('source_turn_seq', 0) < seq and n not in gone]
    return (box('Views of others', ''.join(LEFT_OUT_VIEW.format(E(who)) if private.view(p, who, seq) else fold(f'{who}: {len(v):,} characters', pre(v)) for who, v in views.items()) or 'None recorded.')
            + box('Concerns', '<table class="left">' + ''.join(
                f'<tr><td>{LEFT_OUT if private.concern(p, c) else E(c)}</td><td>{v if s == seq else f"Not shown at this turn, so its level is unknown. Last known {v} at turn {s}."}</td></tr>'
                for c, (v, s) in known.items()) + '</table>')
            + box(f'Memories: {len(mems)}', '<table class="left">' + ''.join(
                f'<tr><td>{LEFT_OUT if private.memory(p, n) else mem_link(p, n, m["text"])}</td><td>turn {m.get("source_turn_seq")}</td></tr>' for n, m in reversed(mems)) + '</table>'))


def memory_page(p: Person, note: str, private: Private) -> str:
    m = p.memories.get(note)
    if private.memory(p, note):
        return box('Private', 'This memory comes from a turn that held something private.')
    if not m:
        return box(E(note), 'This memory is not in the files.')
    hist = [(m['ts'], m.get('source_turn_seq'), 'Saved after this turn.')]
    for s, t in p.turns.items():
        if note in [n for n, _ in recalled(p, t)]:
            hist.append((t['ts'], s, f'Came to mind. {"Something private" if s in private.closed[p.name] else E(outcome(t))}.'))
        hist += [(x['ts'], s, f'Nearly came to mind, ranked {x["rank"]} of {x["of"]}.') for x in misses(p, s) if x['note_id'] == note]
        if any(note in back for a, back in steps(t)):
            hist.append((t['ts'], s, 'In what a step of this turn brought back.'))
    hist += [(e['ts'], None, 'Recorded: ' + E(', '.join(f'{k} {v}' for k, v in e.items() if k not in ('ts', 'character'))))
             for e in p.events if e.get('event') != 'write' and note in (v for k, v in e.items() if k != 'ts')]
    link = lambda s: f'<a href="{E(url(who=p.name, turn=s))}">{E(p.name)} {s}</a>' if s in p.turns else '<span></span>'
    return (box(E(m['text']), rows([('About', E(m.get('entity', ''))), ('Kind', E(m.get('category', ''))), ('Saved by', E(m.get('trigger', '')))]))
            + box('Its history', '<ul class="life">' + ''.join(
                f'<li><time>{when(ts):%a %H:%M:%S}</time>{link(s)}<span>{x}</span></li>' for ts, s, x in sorted(hist, key=lambda h: h[0])) + '</ul>')
            + box('What this does not say', f'That a memory came to mind means {E(p.name)} was shown it, not that it is why {E(p.name)} answered so.'))


#: Turns listed at once in the world view.
TURNS = 80


def world_page(people: dict, folder: Path, at: datetime = None) -> str:
    """The shared world as it stood at a time, or now. What was said and done
    is folded, and hidden.md is never read: Bruce has asked not to know some
    things that are in the world."""
    w = Places(folder)
    whole = w.record()
    record = [ln for ln in whole if not at or datetime.fromisoformat(ln['time']).astimezone() <= at]
    where = w.where(record)
    ask = lambda n: None if at else sum(bool(ln['what']) and n in ln['who'] and ln['id'] > w.seen(n)['told'] for ln in record)
    out = [box('Where everyone is', '<table class="left"><tr><td><b>Who</b></td><td><b>Where</b></td><td><b>With</b></td>'
               + ('' if at else '<td><b>Not yet told</b></td>') + '</tr>' + ''.join(
                   f'<tr><td>{E(n)}</td><td>{E(where[n])}</td><td>{E(", ".join(w.with_(n, record)) or "nobody")}</td>'
                   + ('' if at else f'<td>{ask(n)}</td>') + '</tr>' for n in w.start) + '</table>')]

    def maker(ln):
        """The turn that made an entry: a character acts only within its own turns."""
        p, ts = people.get(ln.get('by')), datetime.fromisoformat(ln['time']).astimezone()
        seq = p and next((s for s, x in sorted(p.turns.items()) if ts <= when(x['ts'])), None)
        return f'<a href="{E(url(who=p.name, turn=seq))}">{E(p.name)} {seq}</a>' if seq else f'<span>{E(ln.get("by") or "the world")}</span>'
    told = [ln for ln in record if ln['what']]
    # The entries of one turn in one place are one line of the list.
    groups = []
    for ln in told:
        key = (maker(ln), ln.get('place'))
        if groups and groups[-1][0] == key and ln.get('by'):
            groups[-1][1].append(ln)
        else:
            groups.append((key, [ln]))
    clock = lambda ln: f'{datetime.fromisoformat(ln["time"]):%H:%M:%S}'

    def shown(place, lines):
        hidden = sum(bool(ln.get('private')) for ln in lines)
        if hidden == len(lines):
            return LEFT_OUT
        n = len(lines)
        return fold(f'{place or "somewhere"}: {n} entr{"y" if n == 1 else "ies"}' + (f', {hidden} private' if hidden else ''), ''.join(
            f'<p class="tag">{clock(ln)} {LEFT_OUT}</p>' if ln.get('private') else
            f'<p class="tag">{clock(ln)}, taken in by {E(", ".join(ln["who"]) or "nobody")}</p>{pre(ln["what"])}' for ln in lines))
    out.append(box(f'What happened: {len(told):,} entries' + (f', the last {TURNS} turns' if len(groups) > TURNS else ''),
        '<p class="tag">Newest turn first. Open one to read it, oldest entry first.</p><ul class="life">' + ''.join(
            f'<li><time>{datetime.fromisoformat(lines[0]["time"]):%a %H:%M:%S}</time>{who}<div>{shown(place, lines)}</div></li>'
            for (who, place), lines in groups[:-TURNS - 1:-1]) + '</ul>'))
    if not at:
        done = {ln.get('due') for ln in whole}
        due = [d for d in (json.loads((folder / 'due.json').read_text()) if (folder / 'due.json').exists() else [])
               if f"{d['at']} {d['what']}" not in done]
        out.append(box(f'Set to happen: {len(due)}', ''.join(fold(
            f'{datetime.fromisoformat(d["at"]):%A %-d %B %Y, %H:%M}, ' + (f'for {", ".join(d["who"])}' if d.get('who') else d.get('in', '')),
            pre(d['what'])) for d in sorted(due, key=lambda d: d['at'])) or 'Nothing.'))
        out.append(box('The places', fold('What anyone may know of them (places.md)', pre((folder / 'places.md').read_text()))
                       if (folder / 'places.md').exists() else 'None described.'))
    return ''.join(out)


def page(world: Path, q: dict) -> str:
    people = load(world)
    if m := re.fullmatch(r'\s*(\w+)\s+(\d+)\s*', q.get('go', '')):
        q = {**q, 'who': m.group(1).capitalize(), 'turn': m.group(2)}
    record = Places(world / 'world').record() if (world / 'world' / 'people.json').exists() else []
    private = Private(people, record)
    said = lambda o, s: 'something private' if s in private.closed[o.name] else outcome(o.turns[s])
    all_turns = sorted(((t['ts'], p, s) for p in people.values() for s, t in p.turns.items()), key=lambda x: x[0])
    if not all_turns:
        return 'No turns in this folder.'
    p = people.get(q.get('who')) or all_turns[-1][1]
    seq = int(q['turn']) if q.get('turn', '').isdigit() else (0 if q.get('id') else max(p.turns))
    view = q.get('view', 'turn')
    days = sorted({f'{when(ts):%Y-%m-%d}' for ts, _, _ in all_turns})
    day = q.get('day') or (f'{when(p.turns[seq]["ts"]):%Y-%m-%d}' if seq in p.turns else days[-1])
    show = q.get('show', '').split(',') if q.get('show') else list(people)
    keep = {'day': day, 'show': ','.join(show)}
    nav = ''.join(
        f'<a class="r{" sel" if (o, s) == (p, seq) else ""}{" pass" if said(o, s) == "let it pass" else ""}" href="{E(url(who=o.name, turn=s, **keep))}">'
        f'<time>{when(ts):%H:%M}</time><span>{E(o.name)} {s}</span><span>{E(kind(o.turns[s]["source"]))}<small>{o.turns[s]["iters"]} step{"s" * (o.turns[s]["iters"] != 1)}, {E(said(o, s))}</small></span></a>'
        for ts, o, s in all_turns if o.name in show and f'{when(ts):%Y-%m-%d}' == day)
    has_world = (world / 'world' / 'people.json').exists()
    if view == 'world' and has_world:
        at = when(p.turns[seq]['ts']) if q.get('turn') and seq in p.turns else None
        title = f'The world at the end of {p.name}, turn {seq}' if at else 'The world now'
        sub = f'{at:%A %-d %B, %H:%M:%S}' if at else 'As the files stand.'
        body = world_page(people, world / 'world', at)
    elif view == 'memory':
        title, sub, body = f'A memory of {p.name}', q.get('id', ''), memory_page(p, q.get('id', ''), private)
    elif seq not in p.turns:
        title, sub, body = f'{p.name} has no turn {seq}', f'Turns {min(p.turns)} to {max(p.turns)}.', ''
    else:
        t = p.turns[seq]
        sub = f'Ended {when(t["ts"]):%A %-d %B, %H:%M:%S}. {t["iters"]} step{"s" * (t["iters"] != 1)}.'
        title = f'{p.name}, turn {seq}' if view == 'turn' else f'{p.name} just before turn {seq}'
        body = turn_page(people, p, seq, private) if view == 'turn' else then_page(p, seq, private)
    tabs = '' if view == 'memory' or view == 'world' and not q.get('turn') else '<div class="tabs">' + ''.join(
        f'<a class="{"on" if view == v else ""}" href="{E(url(who=p.name, turn=seq, view=v, **keep))}">{x}</a>' for v, x in (('turn', 'The turn'), ('then', f'{p.name} then'), *([('world', 'The world then')] if has_world else []))) + '</div>'
    boxes = ''.join(f'<label><input type="checkbox" value="{E(n)}"{" checked" if n in show else ""} onchange="pick()"> {E(n)}</label>' for n in people)
    return f'''<!DOCTYPE html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>{E(title)}</title><style>{CSS}</style></head><body>
<header><b>Turns</b><form><input name="go" aria-label="Go to a turn" placeholder="{E(p.name)} {seq or 1}" size="12"></form>
<select id="day" aria-label="Day" onchange="pick()">{"".join(f'<option value="{d}"{" selected" if d == day else ""}>{datetime.fromisoformat(d):%A %-d %B}</option>' for d in days)}</select>{boxes}{f'<a href="{E(url(view="world", **keep))}">The world now</a>' if has_world else ''}<span class="tag" style="margin-left:auto">{E(world.name)}</span></header>
<main><nav><h2>Who, when and what kind. Open a turn to read it.</h2>{nav}</nav><article><h1>{E(title)}</h1><div class="sub">{E(sub)}</div>{tabs}{body}</article></main>
<script>document.querySelector('nav .sel')?.scrollIntoView({{block:'center'}});scrollTo(0,0);
function pick(){{const u=new URLSearchParams(location.search);u.set('day',day.value);u.set('show',[...document.querySelectorAll('header input:checked')].map(e=>e.value).join(','));u.delete('go');location.search=u}}</script></body></html>'''


CSS = ''':root{--bg:#f6f7f8;--card:#fff;--ink:#1d2429;--dim:#5f6b75;--line:#d9dee2;--acc:#1f6f78;--sel:#e3f0f1;--warn:#8a4b08;--warnbg:#fdf1e0;--add:#1c6b3a}
@media(prefers-color-scheme:dark){:root{--bg:#14181b;--card:#1c2226;--ink:#e4e9ec;--dim:#98a5ae;--line:#323b41;--acc:#6cc3cc;--sel:#1f3539;--warn:#f0b266;--warnbg:#352a1a;--add:#7fd19d}}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--ink);font:15px/1.5 system-ui,sans-serif}
header{display:flex;flex-wrap:wrap;gap:12px;align-items:center;padding:10px 16px;border-bottom:1px solid var(--line);background:var(--card)}
header b{margin-right:8px}input,button,select{font:inherit;color:inherit;background:var(--bg);border:1px solid var(--line);border-radius:6px;padding:4px 10px}
label{font-size:14px}.note{margin-left:auto;color:var(--warn);font-size:13px}
main{display:grid;grid-template-columns:390px minmax(0,1fr);min-height:calc(100vh - 54px)}
nav{overflow:auto;max-height:calc(100vh - 54px);position:sticky;top:0;border-right:1px solid var(--line);padding:8px 0}nav h2{font-size:13px;color:var(--dim);margin:8px 16px;font-weight:600}
.r{display:grid;grid-template-columns:52px 88px 1fr;gap:8px;padding:6px 16px;font-size:14px;border-left:3px solid transparent}.r time{color:var(--dim);font-variant-numeric:tabular-nums}.r small{display:block;color:var(--dim)}
.r.sel{background:var(--sel);border-color:var(--acc)}.r.pass{opacity:.72;font-style:italic}
article{padding:18px 26px;max-width:900px}h1{font-size:21px;margin:0 0 2px}.sub{color:var(--dim);margin-bottom:14px}a{color:var(--acc)}
section{background:var(--card);border:1px solid var(--line);border-radius:8px;padding:12px 16px;margin-bottom:12px}section h3{margin:0 0 8px;font-size:16px}
dl{display:grid;grid-template-columns:150px minmax(0,1fr);gap:6px 14px;margin:0}dt{color:var(--dim)}dd{margin:0}
.warn{background:var(--warnbg);color:var(--warn);border-radius:6px;padding:6px 10px}.add{color:var(--add)}
ol{margin:0;padding-left:20px}li{margin-bottom:6px}li i{color:var(--dim)}blockquote{margin:8px 0 0;padding:8px 12px;border-left:3px solid var(--acc);background:var(--bg)}
summary{cursor:pointer}table{width:100%;border-collapse:collapse;font-size:14px;margin-top:8px}td{border-top:1px solid var(--line);padding:4px 0}td:last-child{text-align:right;color:var(--dim)}
@media(max-width:820px){main{grid-template-columns:1fr}nav{overflow:auto;max-height:calc(100vh - 54px);position:sticky;top:0;border-right:0;border-bottom:1px solid var(--line)}dl{grid-template-columns:1fr}.note{margin-left:0}}

nav a.r{color:inherit;text-decoration:none}nav a.r:hover{background:var(--sel)}
.tabs{display:flex;flex-wrap:wrap;gap:6px;margin:0 0 14px}.tabs a{padding:5px 12px;border:1px solid var(--line);border-radius:6px;text-decoration:none;color:var(--ink);background:var(--card)}.tabs a.on{background:var(--sel);border-color:var(--acc);font-weight:600}
.tag{color:var(--dim);font-size:13px}.step h3 span{font-weight:400;color:var(--dim);font-size:14px}
pre{white-space:pre-wrap;font:13px/1.5 ui-monospace,monospace;background:var(--bg);border:1px solid var(--line);border-radius:6px;padding:10px;margin:8px 0 0}
.two{display:grid;grid-template-columns:1fr 1fr;gap:10px;margin-top:8px}.two>div{min-width:0}@media(max-width:820px){.two{grid-template-columns:1fr}}
.life{list-style:none;padding:0;margin:0}.life li{display:grid;grid-template-columns:110px 90px minmax(0,1fr);gap:10px;padding:8px 0;border-top:1px solid var(--line);margin:0}.life li:first-child{border-top:0}.life time{color:var(--dim)}
.gap{color:var(--warn)}del{color:var(--dim)}td a{white-space:nowrap}.left td:last-child{text-align:left;color:inherit}'''


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('world', type=Path)
    ap.add_argument('--port', type=int, default=8790)
    a = ap.parse_args()
    world = a.world.resolve()
    if world.name in NOT_YET:
        raise SystemExit(f'{world.name} is not shown yet: see NOT_YET in {__file__}.')

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            u = urlparse(self.path)
            if u.path != '/':
                return self.send_error(404)
            body = page(world, {k: v[0] for k, v in parse_qs(u.query).items()}).encode()
            self.send_response(200)
            self.send_header('Content-Type', 'text/html; charset=utf-8')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, *args):
            pass

    print(f'http://127.0.0.1:{a.port}/')
    ThreadingHTTPServer(('127.0.0.1', a.port), Handler).serve_forever()


if __name__ == '__main__':
    main()
