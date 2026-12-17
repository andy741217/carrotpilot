#!/usr/bin/env python3
"""Summarize Panda IRQ and CAN health from a local openpilot RLOG."""

import argparse
import json
import sys
from collections import Counter
from pathlib import Path


CAN_FIELDS = (
  "irq0CallRate", "irq1CallRate", "irq2CallRate", "totalErrorCnt",
  "canCoreResetCnt", "totalRxLostCnt", "totalTxLostCnt", "busOffCnt",
)


def panda_samples(events):
  for event in events:
    if event.which() != "pandaStates":
      continue
    for index, state in enumerate(event.pandaStates):
      yield {
        "index": index,
        "time": int(event.logMonoTime) / 1e9,
        "faultStatus": str(state.faultStatus),
        "faults": sorted(str(fault) for fault in state.faults),
        "controlsAllowed": bool(state.controlsAllowed),
        "safetyTxBlocked": int(state.safetyTxBlocked),
        "can": [
          {field: int(getattr(getattr(state, f"canState{bus}"), field)) for field in CAN_FIELDS}
          for bus in range(3)
        ],
      }


def series(values, counter=False, limit=None):
  result = {"first": values[0], "last": values[-1], "min": min(values), "max": max(values)}
  if counter:
    # A decrease can mean a restart or wrap. Do not infer a delta across it.
    result["increments"] = sum(b - a for a, b in zip(values, values[1:]) if b >= a)
    result["decreases"] = sum(b < a for a, b in zip(values, values[1:]))
  if limit is not None:
    result["samples_above_limit"] = sum(value > limit for value in values)
  return result


def summarize(samples, irq_limit=None):
  groups = {}
  for sample in samples:
    groups.setdefault(sample["index"], []).append(sample)
  report = {}
  for index, rows in groups.items():
    buses = []
    for bus in range(len(rows[0]["can"])):
      fields = {}
      for field in CAN_FIELDS:
        values = [row["can"][bus][field] for row in rows]
        is_irq = field.startswith("irq")
        fields[field] = series(values, counter=not is_irq, limit=irq_limit if is_irq else None)
      buses.append(fields)
    report[str(index)] = {
      "samples": len(rows),
      "duration_s": round(rows[-1]["time"] - rows[0]["time"], 3),
      "faultStatus": dict(Counter(row["faultStatus"] for row in rows)),
      "faults": dict(Counter(fault for row in rows for fault in row["faults"])),
      "controlsAllowed": dict(Counter(str(row["controlsAllowed"]) for row in rows)),
      "safetyTxBlocked": series([row["safetyTxBlocked"] for row in rows], counter=True),
      "can": buses,
    }
  return report


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("rlog", type=Path, help="local rlog.zst or rlog.bz2")
  parser.add_argument("--irq-limit", type=int, help="optional firmware IRQ rate threshold for comparison")
  args = parser.parse_args()
  if not args.rlog.is_file():
    parser.error("RLOG must be an existing local file")
  if args.irq_limit is not None and args.irq_limit < 0:
    parser.error("--irq-limit must be nonnegative")

  sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
  from openpilot.tools.lib.logreader import LogReader
  report = summarize(panda_samples(LogReader(str(args.rlog), sources=[])), args.irq_limit)
  if not report:
    parser.exit(1, "No pandaStates messages found.\n")
  print(json.dumps(report, indent=2))


if __name__ == "__main__":
  main()
