"""A long page that is not a research PDF comes back from fetch-text in
numbered parts: every character of the page can be read, and the outline
shows only words that are in the page. The fetch itself is replaced; the
shaping of what the caller sees is the code under test."""
import importlib.util
import sys
from pathlib import Path

SRC = Path(__file__).resolve().parents[1] / "src"
sys.path.insert(0, str(SRC))
_spec = importlib.util.spec_from_file_location("fetch_text_tool", SRC / "tools" / "fetch-text" / "tool.py")
ft = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(ft)

PAGE = "\n\n".join(
    f"# Heading {n}\n\n" + " ".join(f"word{n}_{k}." for k in range(400))
    for n in range(1, 7))


def _fetch(monkeypatch, text):
    def fake_tool(url, **kw):
        return kw["executor"]._create_uniform_return(
            "success", value="ok", extra={"text": text, "metadata": {}})
    monkeypatch.setattr(ft, "tool", fake_tool)


def _parts(url="https://example.org/long"):
    first = ft.react_invoke({"url": url})
    assert first["status"] == "ok"
    total = int(first["text"].split("[part 1 of ")[1].split(";")[0])
    bodies = [first["text"].split("\n\n", 1)[1].split("\n\nNot shown:")[0]]
    for n in range(2, total + 1):
        part = ft.react_invoke({"url": url, "part": n})
        assert part["status"] == "ok"
        bodies.append(part["text"].split("\n\n", 1)[1])
    return first["text"], bodies


def test_the_parts_together_are_the_whole_page_and_none_is_oversized(monkeypatch):
    _fetch(monkeypatch, PAGE)
    _, bodies = _parts()
    assert len(bodies) > 1
    assert "".join("".join(b.split()) for b in bodies) == "".join(PAGE.split())
    assert max(len(b) for b in bodies) <= 7001


def test_each_outline_line_is_a_nonempty_run_of_words_from_its_part(monkeypatch):
    _fetch(monkeypatch, PAGE)
    first, bodies = _parts()
    outline = [ln for ln in first.splitlines() if ln.startswith("  - part ")]
    assert len(outline) == len(bodies) - 1
    for ln, body in zip(outline, bodies[1:]):
        label = ln.split("): ", 1)[1]
        assert label.strip()
        for piece in label.split("; "):
            assert piece.strip() in body


def test_a_very_long_page_does_not_return_an_unbounded_outline(monkeypatch):
    _fetch(monkeypatch, PAGE * 60)
    first = ft.react_invoke({"url": "https://example.org/huge"})["text"]
    assert len(first) < 12000 and "are not listed; request them by number" in first


def test_part_is_accepted_as_a_number_in_any_spelling(monkeypatch):
    _fetch(monkeypatch, PAGE)
    texts = {ft.react_invoke({"url": "https://example.org/long", "part": v})["text"]
             for v in (2, 2.0, "2")}
    assert len(texts) == 1 and next(iter(texts)).startswith("[part 2 of ")


def test_a_part_number_the_page_does_not_have_is_refused(monkeypatch):
    _fetch(monkeypatch, PAGE)
    assert ft.react_invoke({"url": "https://example.org/long", "part": 99})["status"] == "error"


def test_a_short_page_is_returned_as_before(monkeypatch):
    _fetch(monkeypatch, "short page")
    assert ft.react_invoke({"url": "https://example.org/s"})["text"] == "short page"
