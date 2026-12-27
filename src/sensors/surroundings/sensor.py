"""surroundings: what has just happened where a character is. See SKILL.md."""
from places.places import Busy, Places

_NOTHING = {'status': 'nothing', 'content': '', 'metadata': {}}
_CLOSING = ("You take this in where you are. What do you do? Whatever you do "
            "or say here, you do with act; what you put in respond is not "
            "heard. You may also let it pass. Then end with an empty respond.")


def run(context):
    world = Places()
    name = context['character_name']
    try:
        text = world.news(name)
    except Busy:
        return _NOTHING
    if not text:
        return _NOTHING
    return {'status': 'ok', 'metadata': {},
            'content': f'{world.here(name)}\n\n{text}\n\n{_CLOSING}'}
