import unittest
from types import SimpleNamespace

from irq_fault_report import CAN_FIELDS, panda_samples, series, summarize


class Event(SimpleNamespace):
  def which(self):
    return self.kind


class TestIrqFaultReport(unittest.TestCase):
  def test_counter_reset_is_not_counted_as_an_increment(self):
    result = series([10, 12, 2, 5], counter=True)
    self.assertEqual(result["increments"], 5)
    self.assertEqual(result["decreases"], 1)

  def test_irq_limit_is_strict(self):
    result = series([15999, 16000, 16001], limit=16000)
    self.assertEqual(result["samples_above_limit"], 1)

  def test_panda_states_are_grouped(self):
    can = SimpleNamespace(**{field: 0 for field in CAN_FIELDS})
    state = SimpleNamespace(
      faultStatus="faultTemp", faults=["interruptRateCan2"], controlsAllowed=True,
      safetyTxBlocked=1, canState0=can, canState1=can, canState2=can,
    )
    events = [
      Event(kind="can", logMonoTime=0),
      Event(kind="pandaStates", logMonoTime=1_000_000_000, pandaStates=[state, state]),
      Event(kind="pandaStates", logMonoTime=2_000_000_000, pandaStates=[state, state]),
    ]
    report = summarize(panda_samples(events), irq_limit=16000)
    self.assertEqual(set(report), {"0", "1"})
    self.assertEqual(report["0"]["duration_s"], 1)
    self.assertEqual(report["0"]["faults"], {"interruptRateCan2": 2})
    self.assertEqual(report["1"]["can"][1]["irq0CallRate"]["samples_above_limit"], 0)

  def test_no_panda_states(self):
    self.assertEqual(summarize([]), {})


if __name__ == "__main__":
  unittest.main()
