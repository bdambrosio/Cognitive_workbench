"""view-image — look at an image file in your own scratch directory.

ReAct entry-point. Returns the image to the caller's visual input through the
tool result's `image` field, the same way camera-capture does. Only a file
inside the caller's own scratch directory is returned (agreed with Jill,
2026-11-27): that is the directory exec-script writes to, so this shows what
she or a worker built, and nothing else on the machine.
"""
import importlib.util
import io
import os
import sys
from pathlib import Path

_THIS = Path(__file__).resolve().parent
_SRC = _THIS.parent.parent
if str(_SRC) not in sys.path:
    sys.path.insert(0, str(_SRC))

from utils.chatter_link import jpeg_to_data_uri  # noqa: E402

_MAX_BYTES = 10 * 1024 ** 2
#: Longest side sent to the model. Larger images are scaled down.
_MAX_SIDE = 1568
_FORMATS = {"PNG", "JPEG", "WEBP"}


def _scratch_dir(agent_name):
    """exec-script's own definition of a caller's scratch directory, so the
    two tools cannot disagree about where it is."""
    spec = importlib.util.spec_from_file_location(
        "_view_image_exec_script", _THIS.parent / "exec-script" / "tool.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod._scratch_dir(agent_name)


def react_invoke(args, *, character_name=None, backend=None, logger=None):
    """Args: `path` (see Skill.md). Returns {status, text, image}."""
    given = str((args or {}).get("path") or "").strip()
    if not given:
        return {"status": "error", "text": "view-image needs a `path`"}
    root = Path(os.path.realpath(_scratch_dir(character_name)))
    candidate = given if os.path.isabs(given) else str(root / given)
    real = Path(os.path.realpath(candidate))
    if real != root and root not in real.parents:
        return {"status": "error",
                "text": (f"{given} is not inside your scratch directory {root}; "
                         f"view-image shows only files there")}
    if not real.is_file():
        return {"status": "error", "text": f"no file at {real}"}
    size = real.stat().st_size
    if size > _MAX_BYTES:
        return {"status": "error",
                "text": f"{real} is {size:,} bytes; the limit is {_MAX_BYTES:,}"}
    data = real.read_bytes()
    try:
        from PIL import Image
        with Image.open(io.BytesIO(data)) as im:
            fmt, (w, h) = im.format, im.size
    except Exception as e:
        return {"status": "error", "text": f"{real} is not an image PIL can read: {e}"}
    if fmt not in _FORMATS:
        return {"status": "error",
                "text": f"{real} is {fmt}; view-image takes PNG, JPEG or WEBP"}
    data_uri = jpeg_to_data_uri(data, max_wh=(_MAX_SIDE, _MAX_SIDE))
    scaled = "" if max(w, h) <= _MAX_SIDE else f", scaled to at most {_MAX_SIDE} px a side"
    return {"status": "ok",
            "text": f"{real}: {fmt} {w}x{h}{scaled}",
            "image": {"data_uri": data_uri, "label": real.name}}
