import math
import raylib_nb as rl
from openpilot.selfdrive.controls.radard import RADAR_TO_CAMERA
from openpilot.selfdrive.ui.mici.onroad.radar_pages import BevMap, ECHO_ZONES, SectorCue, arc_points, echo_arcs, lead_source, passing_side, radar_rows, road_segments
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
    model = sm["modelV2"] if fresh(state, "modelV2") else None
    return draw_bev(rect, cs, points, radar is not None, lead, source, samples, text, line, model)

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
  if zoom:
    # Arcs follow the nearest return: closer to the body when nearer. No arc does not mean clear.
    center = rl.Vector2(cx, origin + body_h / 2)
    for gap, bearing in echo_arcs(points, length, width).values():
      color = rl.RED if gap < 0.5 else AMBER if gap < 1.5 else rl.Color(255, 224, 64, 255)
      rx, ry = body_w / 2 + 10 + gap * 22, body_h / 2 + 8 + gap * 16
      arc = [rl.Vector2(center.x - rx * math.sin(bearing + i / 14), center.y - ry * math.cos(bearing + i / 14))
             for i in range(-5, 6)]
      for a, b in zip(arc, arc[1:]):
        rl.draw_line_ex(a, b, 7, color)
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


def draw_bev(rect, cs, points, online, lead, source, samples, text, line, model=None):
  x, y, w, h = map(int, (rect.x, rect.y, rect.width, rect.height))
  view = BevMap(w, h)
  rl.draw_rectangle(x, y, w, h, rl.Color(8, 24, 79, 255))
  orange = rl.Color(*COLORS["frontRadar"], 255)
  cyan = rl.Color(*COLORS["corner180"], 255)

  def xy(d, lat):
    u, v = view.xy(d, lat)
    return x + u, y + v

  def dot(px, py, color):
    rl.draw_circle(px, py, 4, color)

  cx, cy = xy(0, 0)
  speed = f"{abs(cs.vEgo)*3.6:.0f}" if cs is not None and math.isfinite(cs.vEgo) else "--"
  text(f"{speed} km/h", x + 6, y + 4, rl.WHITE, 16)
  status = (source or "NO LEAD") if online else "RADAR OFF"
  if online and source:
    status = f"{'RAD' if source == 'RADAR' else source} {lead.dRel:.0f}m"
  text(status, x + w - 93, y + 5, rl.WHITE if online else AMBER, 13)
  if model is not None:
    for path, start, end in road_segments(model, RADAR_TO_CAMERA, limit=95):
      a, b = xy(*start), xy(*end)
      if a != b:
        color = rl.Color(50, 232, 201, 240) if path else rl.Color(224, 234, 248, 205)
        rl.draw_line_ex(rl.Vector2(*a), rl.Vector2(*b), 4 if path else 1.5, color)

  tracks = [(p, rl.Color(*COLORS.get(str(p.radarSource), (220, 220, 220)), 255)) for p in points]
  for p, _ in tracks:
    if 0 <= p.dRel <= 95 and abs(p.yRel) <= 25:
      dot(*xy(p.dRel, p.yRel), cyan if str(p.radarSource).startswith("corner") else orange)
  if online and source and 0 <= lead.dRel <= 95 and abs(lead.yRel) <= 25:
    px, py = xy(lead.dRel, lead.yRel)
    rl.draw_rectangle_rounded_lines_ex(rl.Rectangle(px - 6, py - 6, 13, 13), 0.4, 5, 1, rl.WHITE)

  # Left BCW cues have two discrete scan zones. Neither is a metric vehicle position.
  for sign, group, color in ((1, samples[6], rl.Color(200, 125, 255, 255)),
                             (-1, samples[7], rl.Color(255, 77, 102, 255))):
    for marker in group:
      if isinstance(marker, SectorCue):
        px, py, label_dy = marker.layout(cx, cy, w, sign)
        if marker.state == "dot":
          dot(px, py, orange)
        else:
          rl.draw_rectangle_rounded_lines_ex(rl.Rectangle(px-6, py-8, 12, 16), 0.45, 5, 2, color)
          if marker.state == "follow":
            # Broken sides distinguish continuation after BCW release.
            rl.draw_rectangle(px-8, py-2, 16, 4, rl.Color(8, 24, 79, 255))
        text(f"~{marker.range_m:.1f}m", px-17, py+label_dy, color if marker.state != "dot" else orange, 12)
        continue
      distance, lateral, bcw = marker
      if distance is None:
        # Fixed edge indicator, outside the position plot. Never extrapolate XY.
        left = x + 3 if sign > 0 else x + w - 26
        rl.draw_rectangle_rounded_lines_ex(rl.Rectangle(left, cy + 12, 23, 16), 0.4, 4, 1, color)
        text("L" if sign > 0 else "R", left + 8, cy + 14, color, 11)
        continue
      px, py = xy(-distance, sign * abs(lateral))
      if bcw:
        rl.draw_rectangle_rounded_lines_ex(rl.Rectangle(px - 4, py - 5, 8, 10), 0.5, 4, 2, color)
      else:
        dot(px, py, orange)
  rl.draw_rectangle_rounded(rl.Rectangle(cx - 5, cy, 11, 16), 0.45, 4, rl.WHITE)
  rl.draw_rectangle(cx - 3, cy + 3, 7, 4, GRID)
  passing = passing_side(points, samples[3]) if online else None
  if passing:
    text(passing + " PASS", x + 3 if passing == "L" else x + w - 43, cy - 5, BLUE, 11)
  return tracks
