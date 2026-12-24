import unittest
from types import SimpleNamespace
from unittest.mock import call, patch

from opendbc.car import Bus, structs
from opendbc.car.dnga import longitudinal_v50_legacy as legacy
from opendbc.car.dnga.carcontroller import CarController
from opendbc.car.dnga.dnga_motion import Motion
from opendbc.car.dnga.dngacan import SetDistance, dnga_checksum
from opendbc.car.dnga.values import CAR


class TestPersonality(unittest.TestCase):
  def test_hud_and_low_speed_share_profile(self):
    self.check_profiles(3., moving=False)

  def test_moving_cap_stays_independent_of_bars(self):
    self.check_profiles(10., moving=True)

  def check_profiles(self, speed, moving):
    cp = SimpleNamespace(carFingerprint=CAR.TOYOTA_YARIS_CROSS_HEV, openpilotLongitudinalControl=True,
                         lateralParams=SimpleNamespace(torqueBP=[0, 10], torqueV=[255, 255]))
    with patch("opendbc.car.dnga.longitudinal_kinematic_guard.MotionResolver") as resolver:
      controller = CarController({Bus.pt: "dnga_hev"}, cp, structs.CarParamsSP())
    out = structs.CarState()
    out.canValid = out.cruiseState.enabled = out.cruiseState.available = True
    out.vEgo = out.vEgoRaw = speed
    out.cruiseState.speed = 15.
    cs = SimpleNamespace(out=out, cruise_speed=15., lkas_latch=False, stock_fcw=False, stock_aeb=False,
                         stock_adas_frontDepartureHUD=False, stock_lkc_off=False, stock_fcw_off=False)
    cc = structs.CarControl()
    cc.enabled = cc.longActive = True

    # Start with restored Relaxed, change via UI without a button, then repeat a held setting.
    for bars, expected in ((3, 2), (1, 0), (1, 0), (2, 1), (3, 2), (0, 1), (4, 1), (-1, 1)):
      with self.subTest(bars=bars):
        cc.hudControl.leadDistanceBars = bars
        stamp = (controller.frame + 1) * 10_000_000
        resolver.return_value.resolve.return_value = Motion(
          stamp=stamp, radar_stamp=stamp, source="lead0", speeds=(speed,) * 17, accels=(0.,) * 17, turn_speed=0.,
          has_lead=True, distance=20., relative=0., requested=0., accel=0., urgent="none", fast=False, reason="coast",
          continuation=0., model_stamp=stamp, radar_model_stamp=stamp, plan_accel=0., pid_terms=(), lead_index=0)
        with patch.object(legacy, "distance_profile", wraps=legacy.distance_profile) as profile:
          _, frames = controller.update(cc.as_reader(), structs.CarControlSP(), cs, stamp)
        self.assertEqual(profile.call_args_list, [call(SetDistance.far)] if moving else [call(expected), call(expected)])
        [data] = [data for addr, data, bus in frames if addr == 0x273 and bus == 0]
        self.assertEqual(data[1] >> 6, 2 - expected)
        self.assertEqual(data[-1], dnga_checksum(0x273, data[:-1]))
        controller.frame += 4  # Advance to the next 20 Hz ACC tick.

  def test_unset_bars_are_standard(self):
    self.assertEqual(SetDistance.from_bars(0), SetDistance.normal)
