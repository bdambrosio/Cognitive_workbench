"""A read-only page that shows, turn by turn, why a character did what it did.

    python src/turn_viewer.py scenarios/<world> [--port 8790]

Reads the files of one world folder; needs no running character. It shows what
was recorded, in the words recorded, and chooses or summarises nothing. For
Bruce only: the characters do not know of it.
"""
import argparse
import difflib
import json
import re
from collections import Counter
from datetime import datetime, timedelta
from html import escape
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlencode, urlparse

from places.board import Board
from places.places import NoWorld, Places, names, told
from utils.turn_record import steps

# Worlds whose people have not been asked.
NOT_YET = {'jill_chat'}

_HEAD = re.compile(r'^={80}\n\[[^\n]* UTC\] source=[^\n]*\n={80}\n', re.M)
_MORE = re.compile(r'^USER: \[\+\d+ chars; first (\d+) unchanged from previous iteration\]\n', re.M)
_CONCERN = re.compile(r'^\[(\S+) ([\d.]+)\] (.*)$', re.S)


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


class Person:
    def __init__(self, folder: Path):
        m = folder / 'memory'
        self.name = folder.name
        came = {c['turn_seq']: c for c in _lines(m / 'came.jsonl') if 'turn_seq' in c}
        self.turns = {t['turn_seq']: {**t, 'came': came.get(t['turn_seq']) or {}} for t in _lines(m / 'reasoning_trace.jsonl') if 'turn_seq' in t}
        self.events = _lines(m / 'memories.jsonl')
        self.misses = _lines(m / 'near_misses.jsonl')
        self.reasoning = _lines(m / 'model_reasoning.jsonl')
        self.views = _lines(m / 'views.jsonl')
        self.came_to_mind = [e for e in _lines(m / 'autonomy.jsonl') if e.get('event') == 'came_to_mind']
        self.noticed = [e for e in _lines(m / 'concern_candidates.jsonl') if e.get('text')]
        text = (m / 'chat_trace.txt').read_text(encoding='utf-8') if (m / 'chat_trace.txt').exists() else ''
        self.sessions = _HEAD.split(text)[1:]
        self.memories = {e['note_id']: e for e in self.events if e.get('event') == 'write'}

    def window(self, seq: int) -> tuple:
        """From the end of the turn before to the end of this one."""
        earlier = [s for s in self.turns if s < seq]
        return (self.turns[max(earlier)]['ts'] if earlier else ''), self.turns[seq]['ts']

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


# ---- html ----
E = lambda x: escape(str(x))
when = lambda ts: datetime.fromisoformat(ts).astimezone()
url = lambda **k: '/?' + urlencode(k)
pre = lambda x: f'<pre>{E(x)}</pre>'
fold = lambda title, body: f'<details><summary>{E(title)}</summary>{body}</details>'
box = lambda title, body: f'<section><h3>{title}</h3>{body}</section>'
rows = lambda pairs: '<dl>' + ''.join(f'<dt>{a}</dt><dd>{b}</dd>' for a, b in pairs if b) + '</dl>'
answered = lambda t: t.get('raw_response') not in ('', '(no reply)', None)


def kind(t: dict) -> str:
    came = t['came']
    if came.get('kind') == 'room':
        return f"{came['place']}: {names(came['active']) or 'a lull'}"
    return 'something on their mind' if t.get('autonomous') else f'letter from {t["source"]}'


def outcome(t: dict) -> str:
    c = Counter(a.get('tool', 'unreadable action') for a, _ in steps(t))
    c.pop('respond', None)
    done = [f'{k} {n}' if n > 1 else k for k, n in c.items()]
    if answered(t) and not t.get('autonomous'):
        done.append('answered')
    return ', '.join(done) or 'let it pass'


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
    """The turn in which the letter was written, by its exact words."""
    other = people.get(t['source'])
    if not other or t.get('autonomous') or t['came']:
        return ''
    sent = [s for s, o in other.turns.items() if when(o['ts']) <= when(t['ts']) and (
        o.get('raw_response') == t['user_input'] or any(a.get('text') == t['user_input'] for a, _ in steps(o)))]
    if len(sent) != 1:
        return f'{len(sent)} finished turns of {E(other.name)} hold exactly these words, so the cause is not certain.'
    return f'<a href="{E(url(who=other.name, turn=sent[0]))}">{E(other.name)} {sent[0]}</a>'


def diff(before: str, after: str) -> str:
    """What changed, sentence by sentence."""
    parts = lambda x: re.split(r'(?<=[.!?])\s+|\n', x.strip()) if x.strip() else []
    return '<br>'.join(f'<span class="add">+ {E(d[2:])}</span>' if d[0] == '+' else f'<del>{E(d[2:])}</del>' if d[0] == '-' else E(d[2:])
                       for d in difflib.ndiff(parts(before), parts(after)) if d[0] in '+- ')


def turn_page(people: dict, p: Person, seq: int, letter: dict) -> str:
    t, st = p.turns[seq], steps(p.turns[seq])
    thinking = {r['output'].strip(): r['reasoning'] for r in p.reasoning if 'output' in r}
    session = p.session(seq)
    prompts = split_prompts(session) if session else []
    out = [box('What started it', rows([
        (E(kind(t)), pre(t['user_input'])),
        ('Where', E(t['came'].get('place', '')) + (f", with {E(names(t['came']['with']))}" if t['came'].get('with') else '')),
        ('Sent', letter and f'{when(letter["time"]):%A %-d %B, %H:%M:%S}, to {E(", ".join(letter["to"]))}'),
        ('Written in', causes(people, p, t))]))]
    if t.get('orientation'):
        _head, _, lines = t['orientation'].partition('\n')
        raw = orientation_reasoning(p, t)
        out.append(box('How things stood', f'<p class="tag" style="margin-top:0">Written by a separate model call before the first step, and given to {E(p.name)} as guidance. '
                       f'It is not what {E(p.name)} thought.</p>'
                       + rows([(E(k.removeprefix('- ')), E(v)) for k, s, v in (ln.partition(': ') for ln in lines.splitlines()) if s])
                       + (fold('The reasoning behind it', pre(raw)) if raw else '')))

    view = t.get('companion_state') or ''
    body = rows([
        ('Came to mind', '<br>'.join(mem_link(p, n, x) for n, x in recalled(p, t)) or 'Nothing.'),
        ('Nearly came to mind <span class="tag">matched by time</span>', '<br>'.join(
            mem_link(p, m['note_id'], p.memories.get(m['note_id'], {}).get('text', m['note_id']))
            + f' <span class="tag">ranked {m["rank"]} of {m["of"]}</span>' for m in misses(p, seq))),
        (f'View of {E(t["source"])}', view and fold(f'{len(view):,} characters', pre(view))),
        ('On their mind, of what can start a turn', '<br>'.join(f'{E(c)} <span class="tag">{v}</span>' for c, v in concerns(t).items()) or 'Nothing.')])
    if prompts:
        whole = '\n'.join(prompts[0])
        parts = re.split(r'^(?=## )', whole, flags=re.M)
        body += fold(f'The prompt at the start: {len(whole):,} characters in {len(parts)} sections', ''.join(
            fold(f'{s.splitlines()[0][:90] if s.strip() else "(empty)"}: {len(s):,}', pre(s)) for s in parts))
    else:
        body += '<div class="warn">The prompts are not shown: chat_trace.txt and reasoning_trace.jsonl hold different numbers of turns.</div>'
    out.append(box(f'What {E(p.name)} had at the start', body))

    for i, (a, back) in enumerate(st):
        did = {k: v for k, v in a.items() if k not in ('thought', 'tool')}
        raw = next((r for o, r in thinking.items() if _same(o, a)), '')
        prompt = fold(f'The prompt as it was at step {i + 1}', pre('\n'.join(prompts[i]))) if 0 < i < len(prompts) else ''
        out.append(box(f'Step {i + 1} <span class="tag">{E(a.get("tool", "unreadable action"))}</span>', rows([
            ('Reason', E(a.get('thought', ''))),
            ('Did', '<br>'.join(f'<span class="tag">{E(k)}</span> {E(v)}' for k, v in did.items() if v) or 'Nothing: ended the turn.'),
            ('Came back', back and pre(back))])
            + (fold('The model\u2019s own reasoning before this step', pre(raw)) if raw else '') + prompt))
    if answered(t):
        out.append(box(('Said aloud, to ' + E(names(t['came']['heard'])) if t['came'].get('heard') else 'Said to nobody: they were alone') if t['came'].get('kind') == 'room' else
                       'Concluded, and sent to nobody' if t.get('autonomous') else f'The answer, sent to {E(t["source"])}', f'<blockquote>{E(t["raw_response"])}</blockquote>'))

    of = lambda found: [e for e in found if e.get('turn_seq') == seq]
    out.append(box('What came of it afterwards', rows([
        ('Memories kept', '<br>'.join('+ ' + mem_link(p, n, m['text']) for n, m in p.memories.items() if m.get('source_turn_seq') == seq) or 'None.'),
        *[(f'What {E(p.name)} makes of {E(v["of"])}', diff(v['before'], v['view'])) for v in of(p.views)],
        *[(f'Settled with {E(v["of"])}', diff(v['settled_before'], v['settled'])) for v in of(p.views)],
        ('Taken to heart', '<br>'.join(E(e['text']) for e in of(p.came_to_mind))),
        ('Noticed', '<br>'.join(E(e['text']) for e in of(p.noticed)))])))
    return ''.join(out)


def _same(output: str, action: dict) -> bool:
    try:
        return json.loads(output) == action
    except json.JSONDecodeError:
        return False


def then_page(p: Person, seq: int) -> str:
    now = p.turns[seq]
    views = {v['of']: v for v in p.views if v['turn_seq'] < seq}
    # Memories are saved some seconds after the turn they come from.
    gone = p.gone(now['ts'])
    mems = [(n, m) for n, m in p.memories.items() if m['ts'] <= now['ts'] and m.get('source_turn_seq', 0) < seq and n not in gone]
    return (box('What they made of the others', ''.join(fold(f'{who}, since turn {v["turn_seq"]}', pre(v['view'] + ('\n\nSettled:\n' + v['settled'] if v['settled'] else '')))
                                                       for who, v in views.items()) or 'Nothing beyond what they knew of themselves.')
            # Only what this turn was shown. The trace does not say when a
            # concern ended, so an earlier one may be long gone.
            + box('On their mind, of what can start a turn', '<table class="left">' + ''.join(
                f'<tr><td>{E(c)}</td><td>{v}</td></tr>' for c, v in concerns(now).items()) + '</table>' if concerns(now) else 'Nothing.')
            + box(f'Memories: {len(mems)}', '<table class="left">' + ''.join(
                f'<tr><td>{mem_link(p, n, m["text"])}</td><td>turn {m.get("source_turn_seq")}</td></tr>' for n, m in reversed(mems)) + '</table>'))


def memory_page(p: Person, note: str) -> str:
    m = p.memories.get(note)
    if not m:
        return box(E(note), 'This memory is not in the files.')
    hist = [(m['ts'], m.get('source_turn_seq'), 'Saved after this turn.')]
    for s, t in p.turns.items():
        if note in [n for n, _ in recalled(p, t)]:
            hist.append((t['ts'], s, f'Came to mind. {E(outcome(t))}.'))
        hist += [(x['ts'], s, f'Nearly came to mind, ranked {x["rank"]} of {x["of"]}.') for x in misses(p, s) if x['note_id'] == note]
        if any(note in back for a, back in steps(t)):
            hist.append((t['ts'], s, 'In what a step of this turn brought back.'))
    hist += [(e['ts'], None, 'Recorded: ' + E(', '.join(f'{k} {v}' for k, v in e.items() if k not in ('ts', 'character'))))
             for e in p.events if e.get('event') != 'write' and note in (v for k, v in e.items() if k != 'ts')]
    link = lambda s: f'<a href="{E(url(who=p.name, turn=s))}">{E(p.name)} {s}</a>' if s in p.turns else '<span></span>'
    return (box(E(m['text']), rows([('From a turn with', E(m.get('entity', '')))]))
            + box('Its history', '<ul class="life">' + ''.join(
                f'<li><time>{when(ts):%a %H:%M:%S}</time>{link(s)}<span>{x}</span></li>' for ts, s, x in sorted(hist, key=lambda h: h[0])) + '</ul>')
            + box('What this does not say', f'That a memory came to mind means {E(p.name)} was shown it, not that it is why {E(p.name)} answered so.'))


def world_page(people: dict, w: Places) -> str:
    """Where everyone is, and every letter, with who has not yet read it."""
    unread = {n: {e['id'] for e in w.waiting(n, lulls=False)} for n in [*w.people, *w.others]}
    log = w.log()
    out = [box('Where everyone is', '<table class="left"><tr><td><b>Who</b></td><td><b>Where</b></td><td><b>Turns</b></td><td><b>Not yet taken in</b></td></tr>' + ''.join(
        f'<tr><td>{E(n)}</td><td>{E(w.at(n) or at)}</td><td>{len(people[n].turns) if n in people else 0}</td><td>{len(unread[n])}</td></tr>' for n, at in w.people.items()) + '</table>')]
    things = w.state()['things']
    if things:
        out.append(box('Things', '<table class="left">' + ''.join(f'<tr><td>{E(t)}</td><td>{E(x["at"])}</td><td>{E(x.get("note", ""))}</td></tr>' for t, x in things.items()) + '</table>'))
    around = [e for e in log if e.get('place')]
    if around:
        out.append(box(f'Said and done: {len(around)}', '<p class="tag">Newest first.</p><ul class="life">' + ''.join(
            f'<li><time>{when(e["time"]):%a %H:%M:%S}</time><span class="tag">{E(e["place"])}</span><div>{E(told(e))}</div></li>' for e in reversed(around)) + '</ul>'))
    log = [e for e in log if e['kind'] == 'letter']
    out.append(box(f'Letters: {len(log)}', '<p class="tag">Newest first.</p><ul class="life">' + ''.join(
        f'<li><time>{when(e["time"]):%a %H:%M:%S}</time><span>{E(e["by"])}</span><div>'
        + fold(f'to {", ".join(e["to"])}' + (', not yet read' if any(e['id'] in unread[n] for n in e['to']) else ''), pre(e['text']))
        + '</div></li>' for e in reversed(log)) + '</ul>'))
    return ''.join(out)


# ---- a working group: its board, and what passes between its people ----
above = lambda e: e.get('serves') or e.get('about')
minutes = lambda a, b: f'{(when(b) - when(a)).total_seconds() / 60:.0f} min'


def _files(world: Path, n: int) -> str:
    folder = world / 'shared' / 'pieces' / str(n)
    files = [f for f in sorted(folder.rglob('*')) if f.is_file()]
    return fold(f'Files: {len(files)}', '<ul>' + ''.join(
        f'<li><a href="{E(url(view="file", name=f.relative_to(world / "shared")))}">{E(f.relative_to(folder))}</a> <i>{f.stat().st_size:,} bytes</i></li>'
        for f in files) + '</ul>') if files else '<p class="tag">No files yet.</p>'


def file_page(world: Path, name: str) -> str:
    shared = (world / 'shared').resolve()
    file = (shared / name).resolve()
    if not file.is_relative_to(shared) or not file.is_file():
        return box('No such file', E(name))
    return pre(file.read_text(encoding='utf-8', errors='replace'))


def board_page(world: Path, board: Board) -> str:
    """Each entry under the one that it serves or is about, so that a proposal
    has below it the decision, the report and, below that, the check."""
    entries, pieces, times = board.entries(), board.pieces(), board._lines('time.jsonl')
    of = {p['proposal']['id']: p for p in pieces}
    reports = {e['about']: e for e in entries if e['kind'] == 'report'}     # the last one of each piece
    checks = {}
    for e in entries:
        if e['kind'] == 'check':
            checks.setdefault(e['about'], e)

    def row(p: dict) -> str:
        n = p['proposal']['id']
        r = reports.get(n)
        c = checks.get(r['id']) if r else None
        sat = sum(t['piece'] == n for t in times)
        time = f'{p["used"]:.1f} of {p["allowed"]:g} h, {sat} sitting{"s" * (sat != 1)}' if p['allowed'] else ''
        return (f'<tr><td><a href="#e{n}">{n}</a></td><td>{E(p["worker"])}</td><td>{E(p["proposal"]["question"])}</td><td>{E(p["state"])}</td>'
                f'<td>{time}</td>'
                f'<td>{E(c["by"]) + " after " + minutes(r["time"], c["time"]) if c else ""}</td></tr>')

    def tree(top) -> str:
        out = ''
        for e in entries:
            if above(e) == top:
                n = e['id']
                out += (f'<li id="e{n}"{"" if board.is_open(n, entries) else " class=shut"}><b>{E(board.head(e, entries))}</b>'
                        + (f'<div>{E(e["question"])}</div>' if e.get('question') else '')
                        + fold(' '.join(e['text'].split())[:140], pre('\n'.join(filter(None, [
                            e.get('finished') and f'finished: {e["finished"]}', e['text'], e.get('to') and f'to: {names(e["to"])}']))))
                        + (_files(world, n) if n in of else '') + tree(n) + '</li>')
        return f'<ul class="tree">{out}</ul>' if out else ''
    return (box(f'Pieces of work: {len(pieces)}', '<table class="left"><tr>' + ''.join(f'<td><b>{h}</b></td>' for h in (
                'Entry', 'Who', 'Question', 'State', 'Time', 'First check of the last report')) + '</tr>' + ''.join(map(row, pieces)) + '</table>')
            + box(f'The board: {len(entries)} entries', tree(None)))


def traffic_page(people: dict, board: Board, day: str, show: list, piece: int) -> str:
    """Letters and talk of a day. One person chosen: all to and from them.
    Several: what passed between those. All: everything."""
    w, entries = board.world, {e['id']: e for e in board.entries()}
    sittings = [(t['by'], when(t['began']), when(t['began']) + timedelta(seconds=t['seconds'])) for t in board._lines('time.jsonl') if t['piece'] == piece]

    def on_piece(e: dict) -> bool:
        n = e.get('entry')
        while n and n != piece:
            n = above(entries[n])
        return n == piece or any(e['by'] == by and a <= when(e['time']) <= b for by, a, b in sittings)

    def between(e: dict) -> bool:
        if set(show) >= set(w.people):
            return True
        if len(show) == 1:
            return show[0] in [e['by'], *e['to']]
        return e['by'] in show and bool(set(show) & set(e['to']))

    def turn(e: dict) -> str:
        p = people.get(e['by'])
        n = p and min((s for s, t in p.turns.items() if when(t['ts']) >= when(e['time'])), default=None)
        return f' <a href="{E(url(who=p.name, turn=n))}">{E(p.name)} {n}</a>' if n else ''

    def item(e: dict) -> str:
        if e['kind'] != 'letter':
            return f'<div>{E(told(e))} <span class="tag">{E(e["place"])}</span>{turn(e)}</div>'
        text = e['text'].split('\n', 3)[-1] if e.get('entry') else e['text']
        about = f'<a href="{E(url(view="board"))}#e{e["entry"]}">Entry {e["entry"]}, {E(entries[e["entry"]]["kind"])}</a>' if e.get('entry') else 'Letter'
        return f'<div>{about} to {E(names(e["to"]))}{turn(e)}{fold(" ".join(text.split())[:140], pre(e["text"]))}</div>'
    found = [e for e in w.log() if e['kind'] in ('letter', 'say', 'go') and f'{when(e["time"]):%Y-%m-%d}' == day and between(e) and (not piece or on_piece(e))]
    choose = '<p><select id="piece" aria-label="Piece of work" onchange="pick()"><option value="">All pieces of work</option>' + ''.join(
        f'<option value="{n}"{" selected" if n == piece else ""}>{n}: {E(p["worker"])}, {E(p["proposal"]["question"][:80])}</option>'
        for p in board.pieces() for n in [p['proposal']['id']]) + '</select></p>'
    note = 'Newest first. ' + ('For a piece of work: what is about its entries, and what its worker wrote or said during a sitting on it.' if piece else
                               'Tick one person for all to and from them, two or more for what passed between those.')
    return choose + box(f'Letters and talk: {len(found)}', f'<p class="tag">{note}</p><ul class="life">' + ''.join(
        f'<li><time>{when(e["time"]):%H:%M:%S}</time><span>{E(e["by"])}</span>{item(e)}</li>' for e in reversed(found)) + '</ul>')


def page(world: Path, q: dict) -> str:
    people = load(world)
    if m := re.fullmatch(r'\s*(\w+)\s+(\d+)\s*', q.get('go', '')):
        q = {**q, 'who': m.group(1).capitalize(), 'turn': m.group(2)}
    try:
        shared = Places(world / 'world')
    except (NoWorld, KeyError):     # KeyError: a world from before 2026-12-29
        shared = None
    board = Board(shared) if shared and (shared.dir / 'group.json').exists() else None
    all_turns = sorted(((t['ts'], p, s) for p in people.values() for s, t in p.turns.items()), key=lambda x: x[0])
    if not all_turns:
        return 'Nobody here has had a turn yet.'
    p = people.get(q.get('who')) or all_turns[-1][1]
    seq = int(q['turn']) if q.get('turn', '').isdigit() else (0 if q.get('id') else max(p.turns))
    view = q.get('view', 'turn')
    days = sorted({f'{when(ts):%Y-%m-%d}' for ts, _, _ in all_turns})
    day = q.get('day') or (f'{when(p.turns[seq]["ts"]):%Y-%m-%d}' if seq in p.turns else days[-1])
    everybody = list(shared.people) if board else list(people)
    show = q.get('show', '').split(',') if q.get('show') else everybody
    keep = {'day': day, 'show': ','.join(show)}
    nav = ''.join(
        f'<a class="r{" sel" if (o, s) == (p, seq) else ""}{" pass" if outcome(o.turns[s]) == "let it pass" else ""}" href="{E(url(who=o.name, turn=s, **keep))}">'
        f'<time>{when(ts):%H:%M}</time><span>{E(o.name)} {s}</span><span>{E(kind(o.turns[s]))}<small>{o.turns[s]["iters"]} step{"s" * (o.turns[s]["iters"] != 1)}, {E(outcome(o.turns[s]))}</small></span></a>'
        for ts, o, s in all_turns if o.name in show and f'{when(ts):%Y-%m-%d}' == day)
    if view == 'world' and shared:
        title, sub, body = 'The world now', 'As the files stand.', world_page(people, shared)
    elif view == 'board' and board:
        title, sub, body = 'The board', 'As the files stand.', board_page(world, board)
    elif view == 'traffic' and board:
        title, sub, body = 'Letters and talk', f'{datetime.fromisoformat(day):%A %-d %B}', traffic_page(people, board, day, show, int(q.get('piece') or 0))
    elif view == 'file' and board:
        title, sub, body = 'A file', q.get('name', ''), file_page(world, q.get('name', ''))
    elif view == 'memory':
        title, sub, body = f'A memory of {p.name}', q.get('id', ''), memory_page(p, q.get('id', ''))
    elif seq not in p.turns:
        title, sub, body = f'{p.name} has no turn {seq}', f'Turns {min(p.turns)} to {max(p.turns)}.', ''
    else:
        t = p.turns[seq]
        sub = f'Ended {when(t["ts"]):%A %-d %B, %H:%M:%S}. {t["iters"]} step{"s" * (t["iters"] != 1)}.'
        title = f'{p.name}, turn {seq}' if view == 'turn' else f'{p.name} just before turn {seq}'
        letter = None if t.get('autonomous') or not shared else next((e for e in reversed(shared.log()) if e['by'] == t['source'] and p.name in e['to']
                                                                      and e['text'] == t['user_input'] and when(e['time']) <= when(t['ts'])), None)
        body = turn_page(people, p, seq, letter) if view == 'turn' else then_page(p, seq)
    tabs = '' if view not in ('turn', 'then') else '<div class="tabs">' + ''.join(
        f'<a class="{"on" if view == v else ""}" href="{E(url(who=p.name, turn=seq, view=v, **keep))}">{x}</a>' for v, x in (('turn', 'The turn'), ('then', f'{p.name} then'))) + '</div>'
    boxes = ''.join(f'<label><input type="checkbox" value="{E(n)}"{" checked" if n in show else ""} onchange="pick()"> {E(n)}</label>' for n in everybody)
    links = ''.join(f'<a href="{E(url(view=v, **keep))}">{x}</a>' for v, x in (
        *((('board', 'The board'), ('traffic', 'Letters and talk')) if board else ()), *((('world', 'The world now'),) if shared else ())))
    return f'''<!DOCTYPE html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>{E(world.name)}: {E(title)}</title><style>{CSS}</style></head><body>
<header><b>{E(world.name)}</b><form><input name="go" aria-label="Go to a turn" placeholder="{E(p.name)} {seq or 1}" size="12"></form>
<select id="day" aria-label="Day" onchange="pick()">{"".join(f'<option value="{d}"{" selected" if d == day else ""}>{datetime.fromisoformat(d):%A %-d %B}</option>' for d in days)}</select>{boxes}{links}</header>
<main><nav><h2>Who, when and what kind. Open a turn to read it.</h2>{nav}</nav><article><h1>{E(title)}</h1><div class="sub">{E(sub)}</div>{tabs}{body}</article></main>
<script>document.querySelector('nav .sel')?.scrollIntoView({{block:'center'}});scrollTo(0,0);
function pick(){{const u=new URLSearchParams(location.search);u.set('day',day.value);u.set('show',[...document.querySelectorAll('header input:checked')].map(e=>e.value).join(','));u.delete('go');const p=document.getElementById('piece');if(p)u.set('piece',p.value);location.search=u}}</script></body></html>'''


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
.tree{list-style:none;padding-left:16px;border-left:1px solid var(--line);margin-top:8px}.tree b{font-weight:600}.tree .shut>b{color:var(--dim)}
.gap{color:var(--warn)}del{color:var(--dim)}td a{white-space:nowrap}.left td{padding-right:14px;vertical-align:top}.left td:last-child{text-align:left;color:inherit}'''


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
