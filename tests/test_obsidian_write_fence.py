"""The vault tool places every write under CW/<agent>/. A path that would
leave that area once the HTTP client decodes it is refused."""
import importlib.util
import sys
from pathlib import Path

import pytest

SRC = Path(__file__).resolve().parents[1] / "src"
sys.path.insert(0, str(SRC))
_spec = importlib.util.spec_from_file_location("obsidian_tool", SRC / "tools" / "obsidian" / "tool.py")
obsidian = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(obsidian)


@pytest.mark.parametrize("path", ["%2e%2e/Jill/note.md", "%252e%252e/Jill/note.md",
                                  "a/%2E%2E/%2e%2e/Daily/x.md"])
def test_an_encoded_climb_out_of_the_write_area_is_refused(path):
    with pytest.raises(obsidian.VaultPathError):
        obsidian._resolve_write_path(path, "Jill-worker-a")


def test_a_plain_path_is_placed_in_the_callers_area():
    assert obsidian._resolve_write_path("notes/n.md", "Jill-worker-a") == "/CW/Jill-worker-a/notes/n.md"
