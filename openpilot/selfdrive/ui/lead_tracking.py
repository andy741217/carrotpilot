"""Colors for the primary lead based on vision and front radar association."""


def lead_tracking_color(lead, radar_points):
  if not lead.present:
    return None
  vision = lead.modelProb > 0.5
  if not lead.radar:
    return (65, 165, 255) if vision else None
  if any(point.trackId == lead.radarTrackId and str(point.radarSource) == "frontRadar" for point in radar_points):
    if vision:
      return (255, 210, 40)
    if lead.modelProb == 0.0:
      return (255, 65, 65)
  return None
