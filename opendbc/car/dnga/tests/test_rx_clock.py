import unittest
from types import SimpleNamespace

from opendbc.car.dnga.dnga_hybrid_feedback import hybrid_feedback_snapshot
from opendbc.car.dnga.rx_clock import RxClock, TICK_NS


class TestRxClock(unittest.TestCase):
  def test_apply_offset_and_timeout(self):
    cs = SimpleNamespace(rx_clock=RxClock())
    frames = [(a, b"", 1) for a in (0x275, 0x2C9, 0x12A, 0x125, 0x08C)]
    for a, _, _ in frames:
      setattr(cs, f"hybrid_feedback_rx_frame_{a:03x}", 100)
    cs.rx_clock.observe(100, [(TICK_NS, frames)])
    for tx in (0, 99, 100, 600):
      self.assertTrue(hybrid_feedback_snapshot(cs, tx)["fresh"])
    cs.rx_clock.observe(125, [])
    self.assertTrue(hybrid_feedback_snapshot(cs, 0)["fresh"])
    cs.rx_clock.observe(126, [])
    self.assertFalse(hybrid_feedback_snapshot(cs, 0)["fresh"])

  def test_batched_and_wrong_bus(self):
    clock = RxClock()
    clock.observe(42, [(TICK_NS, [(0x275, b"", 1)]), (27 * TICK_NS, [(0x275, b"", 0)])])
    self.assertEqual(clock.age(0x275, 42), 26)
    self.assertGreater(clock.age(0x275, 43), 25)
    clock.observe(43, [(TICK_NS, [(0x275, b"", 1)])])
    self.assertGreater(clock.age(0x275, 42), 25)
