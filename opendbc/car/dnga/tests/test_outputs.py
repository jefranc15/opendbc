import unittest
from types import SimpleNamespace
from unittest.mock import patch

from opendbc.car import Bus, structs
from opendbc.car.dnga.carcontroller import CarController
from opendbc.car.dnga.values import BrakeState, CAR


class TestOutputs(unittest.TestCase):
  def setUp(self):
    cp = SimpleNamespace(carFingerprint=CAR.TOYOTA_YARIS_CROSS_HEV, openpilotLongitudinalControl=True,
                         lateralParams=SimpleNamespace(torqueBP=[0, 10], torqueV=[255, 255]))
    with patch("opendbc.car.dnga.longitudinal_kinematic_guard.MotionResolver") as resolver:
      self.controller = CarController({Bus.pt: "dnga_hev"}, cp, structs.CarParamsSP())
      resolver.return_value.resolve.return_value = None
    out = structs.CarState()
    out.canValid = True
    self.cs = SimpleNamespace(out=out, cruise_speed=15., lkas_latch=True,
                              stock_fcw=False, stock_aeb=False, stock_adas_frontDepartureHUD=False,
                              stock_lkc_off=False, stock_fcw_off=False)
    self.cc = structs.CarControl()
    self.cc.enabled = self.cc.latActive = True
    self.cc.actuators.torque = 1.
    self.cs.out.vEgo = 12.

  def update(self):
    return self.controller.update(self.cc.as_reader(), structs.CarControlSP(), self.cs, 1_000_000_000)

  def test_steering_history_and_latch(self):
    for i, expected in enumerate((22, 22, 44, 44, 66, 66, 0, 0, 22)):
      self.cs.lkas_latch = i != 6
      out, packets = self.update()
      self.assertEqual(out.torqueOutputCan, expected)
      self.assertAlmostEqual(out.torque, expected / 255)
      steer = [data for addr, data, _ in packets if addr == 0x1D0]
      self.assertEqual(len(steer), int(i % 2 == 0))
      if steer:
        self.assertEqual(int.from_bytes(steer[0][:2], "big", signed=True) >> 5, -expected)
        self.assertEqual(steer[0][1] & 15, i // 2)
        self.assertEqual(bool(steer[0][2] & 32), expected != 0)

  def test_neutral_fallback_modes(self):
    self.cs.out.cruiseState.enabled = True

    cmd = self.controller._neutral_longitudinal_fallback(True, self.cs, False)
    self.assertTrue(cmd.enabled)
    self.assertEqual(cmd.brake_state, BrakeState.READY)
    self.assertEqual(cmd.speed, 12.)
    self.assertFalse(cmd.lead)
    self.assertFalse(cmd.is_accel)
    self.assertFalse(cmd.is_decel)

    self.cs.out.gasPressed = True
    cmd = self.controller._neutral_longitudinal_fallback(True, self.cs, False)
    self.assertTrue(cmd.enabled)
    self.assertFalse(cmd.is_accel)
    self.assertFalse(cmd.is_decel)
    self.cs.out.gasPressed = False

    for field in ("cancel", "brake", "invalid", "disabled"):
      self.cs.out.brakePressed = field == "brake"
      self.cs.out.canValid = field != "invalid"
      cmd = self.controller._neutral_longitudinal_fallback(
        field != "disabled", self.cs, field == "cancel",
      )
      self.assertFalse(cmd.enabled, field)
      self.assertEqual(cmd.brake_state, BrakeState.DISABLED, field)
      self.assertFalse(cmd.is_accel, field)
      self.assertFalse(cmd.is_decel, field)

    self.cs.out.brakePressed = False
    self.cs.out.canValid = True

  def test_replacement_frames_continue_without_motion(self):
    self.cc.longActive = True
    self.cs.out.cruiseState.enabled = True
    counts = {0x273: 0, 0x271: 0, 0x274: 0}
    for _ in range(11):
      out, packets = self.update()
      for addr, _, _ in packets:
        if addr in counts:
          counts[addr] += 1
      self.assertEqual(out.accel, 0.)
      self.assertEqual(out.speed, 0.)
    self.assertEqual(counts, {0x273: 3, 0x271: 3, 0x274: 3})

  def test_fallback_breaks_sent_reference_continuity(self):
    self.cc.longActive = True
    self.cs.out.cruiseState.enabled = True
    self.controller.longitudinal.boundary_target = 9.5
    self.controller.longitudinal.v66_last_sent_reference_mps = 9.5
    self.controller.longitudinal.v66_last_sent_was_braking = True
    recovery = self.controller.longitudinal.v63_recovery_reference_mps
    self.update()
    self.assertIsNone(self.controller.longitudinal.boundary_target)
    self.assertIsNone(self.controller.longitudinal.v66_last_sent_reference_mps)
    self.assertFalse(self.controller.longitudinal.v66_last_sent_was_braking)
    self.assertEqual(self.controller.longitudinal.v63_recovery_reference_mps, recovery)

  def test_final_output(self):
    self.controller.longitudinal.motion = SimpleNamespace(requested=0.4, accel=0.25)
    cmd = SimpleNamespace(enabled=True, is_accel=False)
    target = bytes.fromhex("00000e1000000000")
    brake = bytearray(8)
    brake[1], brake[5] = BrakeState.BRAKING, 192
    self.controller._record_longitudinal_output(cmd, target, brake, 9.)
    self.assertEqual(self.controller.reported_accel, -0.08)
    brake[1], brake[5] = BrakeState.READY, 200
    self.controller._record_longitudinal_output(cmd, target, brake, 9.)
    self.assertEqual(self.controller.reported_accel, 0.)
    cmd.is_accel = True
    self.controller._record_longitudinal_output(cmd, target, brake, 9.)
    self.assertEqual(self.controller.reported_accel, 0.25)
    self.assertEqual(self.controller.reported_speed, 10.)
    self.assertEqual(self.update()[0].accel, 0.)
