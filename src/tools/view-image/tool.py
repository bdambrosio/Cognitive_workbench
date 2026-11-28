"""view-image — look at an image file in your own scratch directory.

ReAct entry-point. Returns the image to the caller's visual input through the
tool result's `image` field, the same way camera-capture does. Only a file
inside the caller's own scratch directory is returned (agreed with Jill,
2026-11-27): that is the directory exec-script writes to, so this shows what
she or a worker built, and nothing else on the machine.
"""
import base64
import importlib.util
import io
import os
import stat
from pathlib import Path

_THIS = Path(__file__).resolve().parent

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

    def outside(p: Path) -> bool:
        return p != root and root not in p.parents
    if outside(Path(os.path.realpath(candidate))):
        return {"status": "error",
                "text": (f"{given} is not inside your scratch directory {root}; "
                         f"view-image shows only files there")}
    # Opened once and read through the descriptor, whose real path is checked
    # again, so a link swapped in after the check above cannot redirect the read.
    try:
        fd = os.open(candidate, os.O_RDONLY | os.O_NOFOLLOW)
    except OSError as e:
        return {"status": "error", "text": f"cannot open {given}: {e.strerror}"}
    with os.fdopen(fd, "rb") as f:
        real = Path(os.path.realpath(f"/proc/self/fd/{f.fileno()}"))
        if outside(real):
            return {"status": "error",
                    "text": f"{given} is not inside your scratch directory {root}"}
        st = os.fstat(f.fileno())
        if not stat.S_ISREG(st.st_mode):
            return {"status": "error", "text": f"{real} is not a file"}
        size = st.st_size
        if size > _MAX_BYTES:
            return {"status": "error",
                    "text": f"{real} is {size:,} bytes; the limit is {_MAX_BYTES:,}"}
        data = f.read()
    try:
        from PIL import Image
        with Image.open(io.BytesIO(data)) as im:
            fmt, (w, h) = im.format, im.size
            if fmt not in _FORMATS:
                return {"status": "error",
                        "text": f"{real} is {fmt}; view-image takes PNG, JPEG or WEBP"}
            im.load()                       # decodes the whole file: a damaged one fails here
            im.thumbnail((_MAX_SIDE, _MAX_SIDE))
            buf = io.BytesIO()
            im.convert("RGB").save(buf, format="JPEG", quality=85)
    except Exception as e:
        return {"status": "error", "text": f"{real} is not an image that can be read: {e}"}
    data_uri = "data:image/jpeg;base64," + base64.b64encode(buf.getvalue()).decode("ascii")
    scaled = "" if max(w, h) <= _MAX_SIDE else f", scaled to at most {_MAX_SIDE} px a side"
    return {"status": "ok",
            "text": f"{real}: {fmt} {w}x{h}{scaled}",
            "image": {"data_uri": data_uri, "label": real.name}}
