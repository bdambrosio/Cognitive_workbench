"""act: do or say something where you are. The world is src/places/places.py."""
from places.places import NothingHappened, Places


def react_invoke(args, *, character_name, backend, logger=None, **_):
    do, say = (str(args.get(k) or '').strip() for k in ('do', 'say'))
    if not do and not say:
        return {'status': 'error', 'text': 'Give `do`, `say` or both.'}
    try:
        return {'status': 'ok', 'text': Places().act(backend, character_name, do, say)}
    except NothingHappened:
        return {'status': 'error', 'text': 'That did not happen: nothing came of it and nobody '
                                           'saw or heard it. You can try once more.'}
