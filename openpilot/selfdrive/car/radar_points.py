"""Replace the point lists of a RadarData message."""
from opendbc.car import structs


def with_points(radar_data: structs.RadarDataT, points, display_points) -> structs.RadarDataT:
  """A new message holding these points.

  Assigning a list built from a message's own points back to the same message blanks them:
  every kept point then reads trackId 0, dRel 0, a car touching the bumper.
  """
  result = structs.RadarData()
  result.errors = radar_data.errors
  result.points = list(points)
  result.displayPoints = list(display_points)
  return result
