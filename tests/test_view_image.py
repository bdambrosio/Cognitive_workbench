"""view-image returns only a file inside the caller's own scratch directory
(Jill's condition for the tool, 2026-11-27)."""
import importlib.util
import shutil
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "src"))
_spec = importlib.util.spec_from_file_location("view_image_tool", REPO / "src/tools/view-image/tool.py")
view_image = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(view_image)

NAME = "TestViewer"
SCRATCH = REPO / "scratch" / NAME


@pytest.fixture(autouse=True)
def _clean():
    yield
    shutil.rmtree(SCRATCH, ignore_errors=True)


def _png(path: Path):
    from PIL import Image
    path.parent.mkdir(parents=True, exist_ok=True)
    Image.new("RGB", (40, 20), (200, 30, 30)).save(path)


def test_an_image_in_the_callers_scratch_is_returned(tmp_path):
    _png(SCRATCH / "a.png")
    r = view_image.react_invoke({"path": "a.png"}, character_name=NAME)
    assert r["status"] == "ok" and r["image"]["data_uri"].startswith("data:image/")


def test_an_image_outside_the_callers_scratch_is_refused(tmp_path):
    _png(tmp_path / "b.png")
    _png(REPO / "scratch" / "SomeoneElse" / "c.png")
    try:
        for path in (str(tmp_path / "b.png"), "../SomeoneElse/c.png"):
            r = view_image.react_invoke({"path": path}, character_name=NAME)
            assert r["status"] == "error" and "image" not in r, path
    finally:
        shutil.rmtree(REPO / "scratch" / "SomeoneElse", ignore_errors=True)


def test_a_link_in_scratch_that_leads_out_is_refused(tmp_path):
    _png(tmp_path / "d.png")
    SCRATCH.mkdir(parents=True, exist_ok=True)
    (SCRATCH / "link.png").symlink_to(tmp_path / "d.png")
    r = view_image.react_invoke({"path": "link.png"}, character_name=NAME)
    assert r["status"] == "error" and "image" not in r


def test_a_damaged_image_is_refused(tmp_path):
    # PIL reads the header lazily; a cut-off file must still be refused, not
    # sent to the model at full size.
    _png(tmp_path / "whole.png")
    SCRATCH.mkdir(parents=True, exist_ok=True)
    data = (tmp_path / "whole.png").read_bytes()
    (SCRATCH / "cut.png").write_bytes(data[: len(data) // 2])
    r = view_image.react_invoke({"path": "cut.png"}, character_name=NAME)
    assert r["status"] == "error" and "image" not in r
