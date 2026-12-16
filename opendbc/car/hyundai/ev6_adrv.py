"""EV6 ADRV instrument cluster frame encoding."""
from opendbc.car.hyundai.hyundaicanfd import hkg_can_fd_checksum

ADRV_CLUSTER_ADDRESS = 0x1EA
ADRV_CLUSTER_LENGTH = 32


def apply_lane_curvature(template: bytes, steering_angle_deg: float) -> bytes:
  """Update only the two EV6 lane-curvature fields and the frame checksum."""
  if len(template) != ADRV_CLUSTER_LENGTH:
    raise ValueError("Expected a 32-byte EV6 ADRV frame")
  payload = bytearray(template)
  checksum = hkg_can_fd_checksum(ADRV_CLUSTER_ADDRESS, None, payload)
  if int.from_bytes(payload[:2], "little") != checksum:
    raise ValueError("Invalid EV6 ADRV template checksum")

  curvature = round(steering_angle_deg / 3)
  magnitude = min(abs(curvature), 15)
  encoded_curvature = magnitude - 1 + 16 if curvature < 0 else magnitude
  payload[26] = (payload[26] & 0xE0) | encoded_curvature
  checksum = hkg_can_fd_checksum(ADRV_CLUSTER_ADDRESS, None, payload)
  payload[:2] = checksum.to_bytes(2, "little")
  return bytes(payload)
