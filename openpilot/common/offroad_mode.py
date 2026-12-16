def parked_for_offroad_mode(sm, now: float) -> bool:
  for service in ("carState", "selfdriveState"):
    if not (sm.alive[service] and sm.valid[service] and 0 <= now - sm.recv_time[service] < 0.5):
      return False

  state = sm["carState"]
  drive = sm["selfdriveState"]
  return (state.canValid and state.standstill and abs(state.vEgo) < 0.1
          and state.gearShifter == "park" and not drive.enabled and not drive.active)
