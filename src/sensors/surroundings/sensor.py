"""surroundings: that something has reached a character. See SKILL.md."""
from places.places import Places


def run(context):
    # What it is, the character takes from the world itself when the turn
    # begins (src/core/company.py), so nothing piles up during a long turn.
    if not Places().waiting(context['character_name']):
        return {'status': 'nothing', 'content': '', 'metadata': {}}
    return {'status': 'ok', 'content': 'Something has come.', 'metadata': {}}
