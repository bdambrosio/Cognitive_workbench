"""The core serves every agent, so no file of it may name one, in a comment or
elsewhere. A core that knows whom it runs can treat that agent differently, and
that is a difference nobody sees in the agent's own extension."""
import re
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
CORE = ROOT / 'src' / 'core'


def _names():
    names = {p.stem for p in (CORE / 'extensions').iterdir() if not p.name.startswith('_')}
    for f in (ROOT / 'scenarios').glob('*.yaml'):
        names |= {str(n) for n in ((yaml.safe_load(f.read_text()) or {}).get('characters') or {})}
    return names


def test_no_core_file_names_an_agent_or_an_extension():
    names = _names()
    assert 'jill' in names and 'hogsworth' in names
    found = []
    word = re.compile(r'(?<![A-Za-z])(' + '|'.join(map(re.escape, sorted(names))) + r'|core\.extensions)(?![a-z])', re.I)
    for f in sorted(CORE.glob('*.py')):
        found += [f'{f.name}:{n}: {ln.strip()[:100]}' for n, ln in enumerate(f.read_text().splitlines(), 1) if word.search(ln)]
    assert not found, 'the core names an agent:\n' + '\n'.join(found)
