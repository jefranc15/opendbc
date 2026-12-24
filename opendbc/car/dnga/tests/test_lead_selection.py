import unittest

from opendbc.car.dnga.dnga_motion import select_source


class TestLeadSelection(unittest.TestCase):
  def test_speed_constraint_does_not_replace_lead(self):
    for sp in ("cruise", "sccvision", "sccmap", "speedlimitassist"):
      for lead in ("lead0", "lead1"):
        self.assertEqual(select_source(lead, sp), lead)
      self.assertIsNone(select_source("unknown", sp))
      self.assertIsNone(select_source("e2e", sp))

  def test_cruise_constraint(self):
    self.assertEqual(select_source("cruise", "sccvision"), "turn")
    self.assertEqual(select_source("cruise", "sccmap"), "limit")
    self.assertEqual(select_source("cruise", "speedlimitassist"), "limit")
