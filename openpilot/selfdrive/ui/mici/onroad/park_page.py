"""The steps of a reverse parking on the device's own screen: what the phone page shows large, for a driver who does not want to look at the phone.

The phone's server (system/mapweb) leads through the parking and keeps what it shows in a file in memory. Nothing is steered from here and nothing can be
pressed here. The page is there from "記住這格" on, beside the road view, and goes away by itself.
"""
import json
import math
import time
from pathlib import Path

import raylib_nb as rl

from openpilot.common.basedir import BASEDIR
from openpilot.common.swaglog import cloudlog
from openpilot.system.mapweb.park_screen import FILE
from openpilot.system.ui.widgets import Widget

READ_EVERY, FRESH, ENDED = 0.1, 2.0, 12.0  # s
STEPS = ("記住格子", "開出去", "方向盤轉正", "按倒回方框", "照畫面倒車", "掛 P")
WORDS = ("openpilot/system/mapweb/park_guide.py", "openpilot/selfdrive/car/park_steer.py", "openpilot/selfdrive/ui/mici/onroad/park_page.py")
# The app's own Chinese font only has the letters of its translations, without 停, 踩 or 車. This one is Noto Sans CJK TC Medium (OFL) with those of WORDS,
# test_park_page.py says when one is missing. It is not in git LFS, so that it always comes along
FONT, FONT_SIZE, FONT_BYTES = "openpilot/selfdrive/assets/fonts/park_page.otf", 56, 10_000
HALF, FRONT, REAR = 0.96, 3.77, -0.95  # m of our car from the rear axle
LEFT = 176  # pixels of the picture

WHITE, MUTED, FAINT = rl.Color(255, 255, 255, 255), rl.Color(176, 186, 196, 255), rl.Color(52, 60, 68, 255)
GREEN, RED, BLUE = rl.Color(72, 220, 130, 255), rl.Color(196, 32, 32, 255), rl.Color(80, 150, 255, 255)


def step_of(guide) -> int | None:
  """Which of STEPS it is now"""
  stage = guide["stage"]
  if stage == "kept":
    return 3 if guide["ready"] else 2 if guide["say"].startswith("方向盤") else 1
  return {"ahead": 4, "back": 4, "done": 5}.get(stage)


def must_stop(guide) -> bool:
  return guide["stage"] in ("ahead", "back") and guide["say"].startswith("停") or guide["stage"] == "end"


def wrap(text, width, measure) -> list[str]:
  """Chinese breaks anywhere, but no line begins with a comma"""
  lines = [""]
  for letter in text:
    if lines[-1] and measure(lines[-1] + letter) > width and letter not in "，。、！":
      lines.append("")
    lines[-1] += letter
  return lines


class Source:
  """What the phone's server says, None when there is no parking"""
  def __init__(self, path=FILE):
    self.path, self.guide, self.looked, self.ended = path, None, -math.inf, None

  def update(self, now):
    if now - self.looked < READ_EVERY:
      return self.guide
    self.looked = now
    try:
      with open(self.path) as f:
        told = json.load(f)
      guide = told["guide"] if 0.0 <= now - told["time"] < FRESH else None
      if guide is not None:
        (guide["stage"], guide["ready"], guide["say"] + guide["hint"], guide["picture"]["space"], guide["picture"]["way"])
    except (OSError, ValueError, KeyError, TypeError):
      guide = None
    if guide is not None and guide["stage"] in ("done", "end"):
      self.ended = self.ended if self.ended is not None else now
      guide = guide if now - self.ended < ENDED else None
    else:
      self.ended = None
    self.guide = guide
    return guide


class ParkPage(Widget):
  def __init__(self):
    super().__init__()
    self.source = Source()
    self._font = None

  def active(self) -> bool:
    """Without its letters the page stays away: the road view is better than an empty one"""
    if self.source.update(time.monotonic()) is None:
      return False
    try:
      self._load()
    except Exception:
      cloudlog.exception("park page font")
      self._font = False
    return bool(self._font)

  def _load(self):
    if self._font is not None:
      return
    letters = set(map(chr, range(32, 127)))
    for path in WORDS:
      letters.update(Path(BASEDIR, path).read_text(encoding="utf-8"))
    codes = sorted(ord(c) for c in letters if c.isprintable())
    path = Path(BASEDIR, FONT)
    if not path.is_file() or path.stat().st_size < FONT_BYTES:
      cloudlog.error("park page: no Chinese font")
      self._font = False
      return
    self._font = rl.load_font_ex(path.as_posix(), FONT_SIZE, codes, len(codes))
    if (count := getattr(self._font, "glyphCount", len(codes))) < len(codes):  # raylib took its own one
      cloudlog.error(f"park page: the font did not load, {count} of {len(codes)}")
      self._font = False
      return
    rl.set_texture_filter(self._font.texture, rl.TextureFilter.TEXTURE_FILTER_BILINEAR)

  # Past the texts of the app: with Chinese as its language it would take its own font, which has only its own letters
  def _width(self, text, size) -> float:
    return rl.measure_text_ex(self._font, text, size, 0).x  # noqa: TID251

  def _text(self, text, x, y, size, color):
    vars(rl).get("_orig_draw_text_ex", rl.draw_text_ex)(self._font, text, rl.Vector2(round(x), round(y)), size, 0, color)

  def _render(self, rect):
    try:
      self._draw(rect)
    except Exception:  # never the whole screen for this
      cloudlog.exception("park page")
      rl.end_scissor_mode()
      self._font = False

  def _draw(self, rect):
    guide = self.source.guide
    stop = guide is not None and must_stop(guide)
    rl.draw_rectangle_rec(rect, RED if stop else rl.Color(10, 14, 18, 255))
    if guide is None or not self._font:
      return
    step = step_of(guide)
    x, width = rect.x + LEFT + 14, rect.width - LEFT - 28
    self._picture(rl.Rectangle(rect.x + 8, rect.y + 8, LEFT - 8, rect.height - 16), guide["picture"])

    gap = 6
    part = (width - gap * (len(STEPS) - 1)) / len(STEPS)
    for i in range(len(STEPS)):
      color = FAINT if step is None or i > step else GREEN if i < step else WHITE
      rl.draw_rectangle_rounded(rl.Rectangle(x + i * (part + gap), rect.y + 14, part, 8), 1.0, 4, color)
    title = f"{step + 1}/{len(STEPS)}  {STEPS[step]}" if step is not None else "結束"
    self._text(title, x, rect.y + 30, 26, WHITE if stop else GREEN if guide["ready"] else MUTED)

    size = 54
    while size > 34 and self._width(guide["say"], size) > width:
      size -= 2
    self._text(guide["say"], x, rect.y + 70 + (54 - size) / 2, size, WHITE)
    for i, line in enumerate(wrap("在手機" + guide["hint"] if guide["ready"] else guide["hint"], width, lambda text: self._width(text, 32))[:2]):
      self._text(line, x, rect.y + 142 + 40 * i, 32, WHITE if stop else MUTED)

  def _picture(self, box, picture):
    """Our car from above with the space beside it, ahead is up, as large as both fit"""
    points = picture["space"]
    lefts, aheads = ([p[i] for p in points] for i in (0, 1))
    left, right = max(*lefts, HALF + 0.3), min(*lefts, -HALF - 0.3)
    top, bottom = max(*aheads, FRONT), min(*aheads, REAR)
    scale = min((box.width - 8) / (left - right), (box.height - 8) / (top - bottom), 24.0)
    middle = (left + right) / 2, (top + bottom) / 2
    def at(to_left, ahead):
      return rl.Vector2(box.x + box.width / 2 - (to_left - middle[0]) * scale, box.y + box.height / 2 - (ahead - middle[1]) * scale)
    rl.begin_scissor_mode(int(box.x), int(box.y), int(box.width), int(box.height))
    corners = [at(*p) for p in points]
    for a, b in zip(corners, corners[1:] + corners[:1], strict=True):
      rl.draw_line_ex(a, b, 4, GREEN)
    way = [at(*p) for p in picture["way"]]
    for a, b in zip(way, way[1:], strict=False):
      rl.draw_line_ex(a, b, 4, BLUE)
    corner = at(HALF, FRONT)
    rl.draw_rectangle_rounded(rl.Rectangle(corner.x, corner.y, 2 * HALF * scale, (FRONT - REAR) * scale), 0.35, 6, WHITE)
    glass = at(HALF * 0.75, 2.4)
    rl.draw_rectangle_rec(rl.Rectangle(glass.x, glass.y, 1.5 * HALF * scale, 0.7 * scale), rl.Color(60, 72, 84, 255))
    rl.end_scissor_mode()

  def close(self):
    if self._font:
      rl.unload_font(self._font)
    self._font = None
