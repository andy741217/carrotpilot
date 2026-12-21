import math
import raylib_nb as rl
from openpilot.selfdrive.controls.radard import RADAR_TO_CAMERA
from openpilot.selfdrive.ui.mici.onroad.radar_pages import arc_points, bev_diamond_offset, bev_inset, lead_source, radar_rows, road_segments, side_speed
from openpilot.system.ui.lib.application import FontWeight, gui_app

COLORS = {"frontRadar": (255, 181, 44), "scc": (116, 178, 255), "corner180": (69, 245, 210),
          "corner235": (208, 150, 255), "corner430": (255, 130, 176)}
GRID = rl.Color(54, 73, 93, 255)
AMBER = rl.Color(255, 184, 60, 255)
BLUE = rl.Color(107, 190, 255, 255)


def fresh(state, name):
  return state.sm.alive[name] and state.sm.valid[name] and state.received_since_started(name)


def draw_radar(state, rect, page, reverse, spas_label=None, samples=None):
  sm = state.sm
  cs = sm["carState"] if fresh(state, "carState") else None
  radar = sm["radarTracks"] if fresh(state, "radarTracks") else None
  if radar is not None and any(getattr(radar.errors, key) for key in ("canError", "radarFault", "wrongConfig", "radarUnavailableTemporary")):
    radar = None
  points = radar_rows(radar) if radar is not None else []
  lead = sm["radarState"].leadOne if fresh(state, "radarState") else None
  source = lead_source(lead)
  zoom = page == 1
  x, y, w, h = map(int, (rect.x, rect.y, rect.width, rect.height))
  cx = x + w // 2
  font = gui_app.font(FontWeight.BOLD)
  rl.draw_rectangle(x, y, w, h, rl.Color(7, 17, 34, 255))

  def text(label, left, top, color=rl.WHITE, size=16):
    rl.draw_text_ex(font, label, rl.Vector2(left, top), size, 0, color)

  def line(a, b, color=GRID):
    rl.draw_line_ex(rl.Vector2(*a), rl.Vector2(*b), 1, color)

  if samples is not None and w >= 185 and h >= 215:
    return draw_bev(rect, cs, points, radar is not None, lead, source, samples, text, line)

  # EV6 nominal body dimensions in metres. The longitudinal reference is the front bumper.
  length, width = 4.695, 1.89
  if zoom:
    sy = (h - 78) / (20 + length)
    sx = min((w - 100) / 22, sy * 2.5)
    origin = y + 29 + 10 * sy
    distances = (1, 3, 5, 10)
  else:
    origin = y + h - 39
    sy, sx = (h - 90) / 80, w / 18
    distances = ()

  def xy(d, lateral):
    return round(cx - lateral * sx), round(origin - d * sy)

  if not zoom:
    if fresh(state, "modelV2"):
      for is_path, start, end in road_segments(sm["modelV2"], RADAR_TO_CAMERA):
        a, b = xy(*start), xy(*end)
        if a == b:
          continue
        color = rl.Color(66, 221, 144, 210) if is_path else rl.Color(224, 234, 248, 190)
        rl.draw_line_ex(rl.Vector2(*a), rl.Vector2(*b), 5 if is_path else 1.5, color)

  for d in distances:
    row = xy(d, 0)[1]
    line((x + 8, row), (x + w - 37, row))
    text(f"{d}m", x + w - 35, row - 7, BLUE, 13)
  if zoom:
    for offset in (-5, -3, -1, 1, 3, 5):
      col = xy(0, offset + math.copysign(width / 2, offset))[0]
      line((col, y + 28), (col, y + h - 49))
    if reverse and cs is not None:
      cp = state.CP
      for path in arc_points(cs.steeringAngleDeg, cp.steerRatio, cp.wheelbase, width):
        projected = [xy(d - 0.9 - cp.wheelbase, lat) for d, lat in path]
        for a, b in zip(projected, projected[1:]):
          line(a, b, AMBER)
    text("REVERSE" if reverse else "NEAR", x + 12, y + 4, AMBER if reverse else rl.WHITE, 20)
    if cs is not None:
      text(f"{abs(cs.vEgo) * 3.6:.0f} km/h", cx - 26, y + 5)
    if spas_label:
      text(spas_label, cx - 83, y + h - 43, BLUE, 14)
    text("NO REAR DATA / CHECK MIRRORS", cx - 107, y + h - 25, AMBER, 14)
  else:
    if cs is not None and math.isfinite(cs.vEgo):
      text(f"{abs(cs.vEgo) * 3.6:.0f} km/h", x + 7, y + 4, size=18)
      if 0 < cs.vCruiseCluster < 255:
        text(f"MAX {cs.vCruiseCluster:.0f}", x + 7, y + 25, BLUE, 14)
    text(source or "NO LEAD", x + w - 91, y + 4)
    if source:
      if math.isfinite(lead.vLead):
        text(f"{max(0, lead.vLead) * 3.6:.0f} km/h", x + w - 145, y + 24, AMBER)
      text(f"{lead.dRel:.0f}m", x + w - 59, y + 24, BLUE)
  body_w = round(width * sx) if zoom else 12
  body_h = round(length * sy) if zoom else 21
  rl.draw_rectangle_rounded(rl.Rectangle(cx - body_w / 2, origin, body_w, body_h), 0.4, 5, rl.WHITE)
  rl.draw_rectangle(cx - body_w // 3, round(origin + body_h * 0.2), body_w * 2 // 3, max(3, body_h // 5), GRID)
  tracks = []
  for p in points:
    kind = str(p.radarSource)
    color = rl.Color(*COLORS.get(kind, (220, 220, 220)), 255)
    tracks.append((p, color))
    px, py = xy(p.dRel, p.yRel)
    if zoom:
      if not -length - 10 <= p.dRel <= 10 or abs(p.yRel) > 10:
        continue
      gap = math.hypot(max(0, p.dRel, -length - p.dRel), max(0, abs(p.yRel) - width / 2))
      color = rl.RED if gap < 0.5 else AMBER if gap < 1.5 else rl.Color(255, 224, 64, 255) if gap < 3 else BLUE
      if math.isfinite(p.yvRel) and math.isfinite(p.vRel) and 0.5 < math.hypot(p.yvRel, p.vRel) < 50:
        scale = min(0.5, 1.3 / math.hypot(p.yvRel, p.vRel))
        line((px, py), xy(p.dRel + p.vRel * scale, p.yRel + p.yvRel * scale), color)
    else:
      px = min(x + w - 8, max(x + 8, px))
      py = min(y + h - 16, max(y + 46, py))
    rl.draw_circle(px, py, 4, color)
  if not zoom and source:
    px, py = xy(lead.dRel, lead.yRel)
    px, py = min(x + w - 9, max(x + 9, px)), min(y + h - 16, max(y + 46, py))
    rl.draw_rectangle_rounded_lines_ex(rl.Rectangle(px - 7, py - 7, 14, 14), 0.4, 4, 2, rl.WHITE)
  if radar is None:
    text("RADAR OFF", x + 8, y + 51, AMBER)
  elif zoom:
    text(f"RAD {len(points)}", x + w - 80, y + 5)
  else:
    text(f"RAD {len(points)}", x + 7, y + h - 16, BLUE, 13)
  for i in range(3):
    rl.draw_circle(cx + (i - 1) * 14, y + h - 6, 3, rl.WHITE if i == page else GRID)
  return tracks


def draw_bev(rect, cs, points, online, lead, source, samples, text, line):
  """Display only. Longitudinal zero is the front bumper, Y positive to the left."""
  x, y, w, h = map(int, (rect.x, rect.y, rect.width, rect.height))
  cx = x + w // 2
  top, bottom = y + 50, y + h - 57
  inset = bev_inset(h)
  origin = bottom - 50 - inset
  sy, sx = (origin - top) / 60, (w - 48) / 18
  muted = rl.Color(158, 182, 205, 255)
  tracks = [(p, rl.Color(*COLORS.get(str(p.radarSource), (220, 220, 220)), 255)) for p in points]

  def xy(d, lat):
    return round(cx - lat * sx), round(origin - d * sy)

  def inside(d, lat):
    return 0 <= d <= 60 and abs(lat) <= 7.5

  speed = f"{abs(cs.vEgo)*3.6:.0f}" if cs is not None and math.isfinite(cs.vEgo) else "--"
  text(f"{speed} km/h", x + 7, y + 4, size=17)
  if cs is not None and 0 < cs.vCruiseCluster < 255:
    text(f"MAX {cs.vCruiseCluster:.0f}", x + 7, y + 24, BLUE, 13)
  text(source or "NO LEAD", x + w - 78, y + 4, muted, 14)
  if source:
    text(f"{lead.dRel:.0f} m", x + w - 78, y + 23, rl.WHITE, 14)
  line((x + 7, top - 8), (x + w - 7, top - 8))
  # Reference grid only, no inferred lane boundaries or off-scale dots.
  for lateral in (-7, -3.5, 0, 3.5, 7):
    col = xy(0, lateral)[0]
    line((col, top), (col, origin))
  for dist in (60, 40, 20, 0):
    row = xy(dist, 0)[1]
    line((x + 24, row), (x + w - 24, row))
    text(str(dist), x + 4, row - 6, muted, 12)

  for point, color in tracks:
    if not inside(point.dRel, point.yRel):
      continue
    px, py = xy(point.dRel, point.yRel)
    if str(point.radarSource).startswith("corner"):
      rl.draw_rectangle_rounded(rl.Rectangle(px - 3, py - 5, 7, 10), 0.55, 4, color)
    else:
      rl.draw_circle(px, py, 4, color)
  if source and online and inside(lead.dRel, lead.yRel):
    px, py = xy(lead.dRel, lead.yRel)
    rl.draw_rectangle_rounded_lines_ex(rl.Rectangle(px - 8, py - 8, 16, 16), 0.5, 5, 2, rl.WHITE)
  if not online:
    text("RADAR OFF", cx - 44, top + 10, AMBER, 16)

  # Symbolic vehicle and factory blind-spot indicators, no synthetic rear positions.
  rl.draw_rectangle_rounded(rl.Rectangle(cx - 8, origin + 3, 16, 24), 0.5, 5, rl.WHITE)
  rl.draw_rectangle(cx - 5, origin + 8, 10, 6, GRID)
  for label, side, active in (("L", -1, cs and cs.leftBlindspot), ("R", 1, cs and cs.rightBlindspot)):
    left = cx + side * 51 - 29
    rl.draw_rectangle_rounded(rl.Rectangle(left, origin + 6, 58, 18), 0.5, 4, AMBER if active else GRID)
    text(label + (" BCW" if cs is not None else " --"), left + 7, origin + 8,
         rl.BLACK if active else muted, 12)
  # Diagnostic percentages only. Keep separate from the metric plot and BCW.
  text(f"EXP L270 {samples[4]}   R288 {samples[5]}", x + 7, origin + 30, muted, 12)
  if inset >= 32:
    # Independent test panel. Assign sides by CAN ID, never publish radar tracks.
    start = origin + 48
    line((x + 7, start), (x + w - 7, start))
    line((cx, start), (cx, bottom - 14))
    for side, group, color in ((-1, samples[6], rl.Color(211, 150, 255, 255)), (1, samples[7], BLUE)):
      label = "--"
      for d, lat in group:
        dx_px, dy_px = bev_diamond_offset(w, inset, d, lat)
        px = cx + side * dx_px
        py = start + dy_px
        for dx in (-4, 4):
          for dy in (-4, 4):
            line((px + dx, py), (px, py + dy), color)
      if group:
        d, lat = min(group)
        label = f"{d:.1f}/{lat:+.1f}"
      text(label, x + 5 if side < 0 else cx + 18, bottom - 13, color, 10)
    text("TEST", cx - 15, bottom - 13, AMBER, 11)
  line((x + 7, bottom), (x + w - 7, bottom))
  text(f"L {side_speed(points, 1)}", x + 7, bottom + 4, BLUE, 13)
  text("Vx m/s", cx - 22, bottom + 4, muted, 12)
  text(f"R {side_speed(points, -1)}", cx + 37, bottom + 4, BLUE, 13)
  if samples[3]:
    text(f"SIDE ENTRY   {samples[3]}", cx - 48, bottom + 22, BLUE, 14)
  else:
    corners = [p for p, _ in tracks if str(p.radarSource).startswith("corner") and inside(p.dRel, p.yRel)]
    counts = f"L {sum(p.yRel > 0 for p in corners)}    R {sum(p.yRel < 0 for p in corners)}" if online else "--"
    text(f"CORNER   {counts}", x + 7, bottom + 23, BLUE, 13)
  for i in range(3):
    rl.draw_circle(cx + (i - 1) * 14, y + h - 7, 3, rl.WHITE if i == 2 else GRID)
  return tracks
