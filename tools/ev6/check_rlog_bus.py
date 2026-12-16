"""Report EV6 CAN bus counts from a local rlog. Run from the openpilot root."""
import argparse
from collections import Counter

from openpilot.tools.lib.logreader import LogReader


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("rlog")
  args = parser.parse_args()
  names = {0x175: "TCS", 0x1A0: "SCC_CONTROL", 0x1FA: "FR_CMR_02_100ms"}
  counts = Counter()
  set_releases = Counter()
  for event in LogReader(args.rlog):
    kind = event.which()
    if kind == "can":
      counts.update((frame.address, frame.src) for frame in event.can if frame.address in names and frame.src < 64)
    elif kind == "carState":
      state = event.carState
      for button in state.buttonEvents:
        if str(button.type) == "decelCruise" and not button.pressed:
          set_releases[state.cruiseState.available, state.cruiseState.enabled] += 1

  for (address, bus), count in sorted(counts.items()):
    print(f"{names[address]} bus {bus}: {count}")
  for (available, enabled), count in sorted(set_releases.items()):
    print(f"SET release: available={available}, enabled={enabled}, count={count}")


if __name__ == "__main__":
  main()
