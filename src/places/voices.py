"""People whom places.md describes by name but who are not characters: they
answer when spoken to, and start nothing.

What one of them says is asked for on its own, after the act. When the world
was allowed to write it with the act, it also wrote answers for the characters
and for Bruce: 12 in a ten-minute seminar, none in six balls without that rule
(rehearsals, 2026-12-28)."""
import re

#: Most entries that are shown to whoever answers for them.
SHOWN = 40


def leave_out(names: list, start: dict, places: str) -> None:
    """Take out of `names` the people who are only described in `places`:
    nothing is told to them. Any other name that is not, or may be meant for,
    one of ours is an error."""
    ours = {w for p in start for w in p.split()}
    names[:] = [n for n in names if n in start or ours & set(n.split())
                or not re.search(rf'\b{re.escape(n)}\b', places)]
    if unknown := [n for n in names if n not in start]:
        raise ValueError(f'not people in WHERE EVERYONE IS: {unknown}')


def answers(world, backend, prompt: str, name: str, do: str, say: str, a: dict, record: list) -> list:
    """What those named in a['spoken_to'] do and say in return, as entries for
    whoever took in what was said or done to them."""
    places = world._text('places.md')
    to = [n for n in a.get('spoken_to') or [] if n not in world.start and re.search(rf'\b{re.escape(n)}\b', places)]
    if not to:
        return []
    who = a['words']['heard_by'] if say else [p for h in a['happened'] for p in h['who']]
    who = list(dict.fromkeys([name, *who]))
    # They know what passed openly before the people now there, and no more.
    open_ = [ln['what'] for ln in record if ln.get('what') and not ln.get('private') and set(who) <= set(ln['who'])]

    def check(x):
        for r in x['answers']:
            if not any(set(n.split()) <= set(r['name'].split()) for n in to):
                raise ValueError(f"only these answer: {to}")
            if not (str(r['does']).strip() or str(r['says']).strip()):
                raise ValueError('an answer has neither "does" nor "says"')
            if str(r['does']).strip() and not set(r['name'].split()) & set(re.findall(r'\w+', r['does'])):
                raise ValueError(f"\"does\" must begin with the name: {r['does']}")
    x = world._ask(backend, prompt.replace('<<name>>', name).replace('<<them>>', ', '.join(to)), [
        ('THE PLACES', places), ('WHAT PASSED BEFORE THEM', '\n'.join(open_[-SHOWN:])),
        (f'WHAT {name} DOES NOW', '\n'.join(filter(None, [do, say and f'{name}: "{say}"'])))], check)
    out = []
    for r in x['answers']:
        does, says = str(r['does']).strip(), str(r['says']).strip().strip('"“”')
        out += [{'what': w, 'who': list(who)} for w in (does, says and f'{r["name"]}: "{says}"') if w]
    return out
