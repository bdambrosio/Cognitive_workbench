"""afterwards: what a character has just been through, once it is over. See SKILL.md."""
from places.places import Busy, Places

_NOTHING = {'status': 'nothing', 'content': '', 'metadata': {}}


def run(context):
    try:
        text = Places().over(context['character_name'])
    except Busy:
        return _NOTHING
    if not text:
        return _NOTHING
    return {'status': 'ok', 'metadata': {}, 'content': (
        "This is over now, and you have a moment to yourself. What you saw and "
        f"heard:\n\n{text}\n\nWhat will stay with you is kept without your doing "
        "anything. If it leaves you with something you want to do or to tell "
        "someone, you may. Otherwise end with an empty respond.")}
