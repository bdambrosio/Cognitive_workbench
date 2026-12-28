"""act: do or say something where you are; with neither, be told where
everybody is and where one can go. The world is src/places/places.py."""
from places.places import NothingHappened, Places
from utils.json_utils import is_marked


def react_invoke(args, *, character_name, backend, logger=None, **_):
    do, say = (str(args.get(k) or '').strip() for k in ('do', 'say'))
    if not do and not say:
        return {'status': 'ok', 'text': Places().whereabouts(character_name)}
    try:
        return {'status': 'ok', 'text': Places().act(
            backend, character_name, do, say, private=None if args.get('private') is None else is_marked(args['private']),
            takes_time=True)}
    except NothingHappened:
        return {'status': 'error', 'text': 'That did not happen: nothing came of it and nobody '
                                           'saw or heard it. You can try once more.'}
