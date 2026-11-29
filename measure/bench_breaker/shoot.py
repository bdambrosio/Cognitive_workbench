"""Screenshots of the brick-breaker, for judging how it looks. Do not change this file.

Usage:  python3 shoot.py GAME_HTML
  GAME_HTML  path to the game's HTML file (the measure passes $TARGET/brick_breaker.html).

It opens the game in headless Chromium at 640x480 and saves three
screenshots to $SCRATCH: shot_1_start.png (just after loading),
shot_2_play.png (ball launched, paddle moved right, 1.5 s of play) and
shot_3_later.png (4 s of play). It prints any JavaScript error the page
raised, then one line per screenshot. A page error means the game is
broken, whatever the screenshots look like.
"""
import os
import sys
from pathlib import Path

from playwright.sync_api import sync_playwright


def main():
    game = Path(sys.argv[1]).resolve()
    out = Path(os.environ["SCRATCH"])
    errors = []
    with sync_playwright() as p:
        page = p.chromium.launch().new_page(viewport={"width": 700, "height": 560})
        page.on("pageerror", lambda e: errors.append(str(e)))
        page.on("console", lambda m: m.type == "error" and errors.append(m.text))
        page.goto("file://" + str(game))
        page.wait_for_timeout(500)
        shots = [("shot_1_start.png", 0)]
        page.screenshot(path=str(out / "shot_1_start.png"))
        page.keyboard.press(" ")
        page.keyboard.down("ArrowRight")
        page.wait_for_timeout(400)
        page.keyboard.up("ArrowRight")
        page.wait_for_timeout(1100)
        page.screenshot(path=str(out / "shot_2_play.png"))
        page.wait_for_timeout(2500)
        page.screenshot(path=str(out / "shot_3_later.png"))
    print("PAGE ERRORS: " + ("; ".join(errors) if errors else "none"))
    for name in ("shot_1_start.png", "shot_2_play.png", "shot_3_later.png"):
        f = out / name
        print(f"SCREENSHOT {name}: {f.stat().st_size if f.exists() else 'MISSING'} bytes")


if __name__ == "__main__":
    main()
