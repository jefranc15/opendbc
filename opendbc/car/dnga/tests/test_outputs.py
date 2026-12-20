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
    self.cs = SimpleNamespace(out=out, lkas_latch=True)
    self.cc = structs.CarControl()
    self.cc.enabled = self.cc.latActive = True
    self.cc.actuators.torque = 1.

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
