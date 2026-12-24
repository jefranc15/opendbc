import unittest
from types import SimpleNamespace

from opendbc.car import Bus, structs
from opendbc.car.dnga.carcontroller import CarController
from opendbc.car.dnga.dnga_motion import MotionResolver
from opendbc.car.dnga.values import CAR


class TestMotionSnapshot(unittest.TestCase):
  def setUp(self):
    self.now = 1_000_000_000
    self.cc = structs.CarControl()
    self.cc.enabled = self.cc.longActive = True
    self.cc.actuators.accel = 0.25
    self.out = structs.CarState()
    self.out.canValid = self.out.cruiseState.available = self.out.cruiseState.enabled = True
    self.out.vEgo = self.out.vEgoRaw = 10.
    self.out.cruiseState.speed = 20.
    self.resolver = MotionResolver()
    p = self.cc.init("dngaPlan")
    p.modelMonoTime = p.context.radarModelMonoTime = self.now - 40_000_000
    p.context.radarMonoTime = self.now - 30_000_000
    p.planMonoTime = self.now - 20_000_000
    p.controlMonoTime = self.now - 10_000_000
    p.source = p.context.mpcSource = "lead1"
    p.context.speedSource = "sccVision"
    p.context.turnSpeed = 9.
    p.context.leadValid = True
    p.context.dRel = 12.
    p.speeds = [10.] * 17
    p.accels = [0.25] * 17
    p.allowThrottle = True
    p.requested = p.aTarget = 0.25
    p.pidTerms = [0.125, 0., 0.125]

  def resolve(self):
    return self.resolver.resolve(self.out, self.cc.actuators.accel, self.now, self.cc.as_reader().dngaPlan)

  def test_timing_and_request(self):
    self.assertEqual(self.resolve().lead_index, 1)
    p = self.cc.dngaPlan
    p.controlMonoTime -= 1
    self.assertIsNone(self.resolve())
    p.controlMonoTime += 1
    p.requested = 0.
    self.assertIsNone(self.resolve())
    p.requested = 0.25
    p.context.leadValid = False
    self.assertIsNone(self.resolve())
    p.context.leadValid = True
    self.now += 51_000_000
    self.assertIsNone(self.resolve())

  def test_observed_g8_planner_cadence_is_accepted(self):
    p = self.cc.dngaPlan
    p.context.radarMonoTime = self.now - 180_000_000
    p.context.radarModelMonoTime = self.now - 190_000_000
    p.modelMonoTime = self.now - 120_000_000
    p.planMonoTime = self.now - 20_000_000
    p.controlMonoTime = self.now - 10_000_000
    self.assertIsNotNone(self.resolve())

    p.context.radarMonoTime = self.now - 210_000_000
    p.context.radarModelMonoTime = self.now - 220_000_000
    self.assertIsNone(self.resolve())

  def test_e2e_without_mpc_context_cannot_become_a_turn(self):
    self.cc.dngaPlan.source = "e2e"
    self.cc.dngaPlan.context.mpcSource = ""
    self.assertIsNone(self.resolve())

  def test_blended_stop_does_not_invent_hydraulics(self):
    p = self.cc.dngaPlan
    p.source, p.context.mpcSource, p.context.speedSource = "e2e", "cruise", "cruise"
    p.aTarget, p.shouldStop, p.context.leadValid = -1., True, False
    m = self.resolve()
    self.assertTrue(m.inhibit_drive)
    self.assertEqual((m.accel, m.has_lead), (0., False))

  def test_transition_keeps_frames_and_rejects_stale_snapshot(self):
    cp = SimpleNamespace(carFingerprint=CAR.TOYOTA_YARIS_CROSS_HEV, openpilotLongitudinalControl=True,
                         lateralParams=SimpleNamespace(torqueBP=[0, 10], torqueV=[255, 255]))
    controller = CarController({Bus.pt: "dnga_hev"}, cp, structs.CarParamsSP())
    cs = SimpleNamespace(out=self.out, cruise_speed=20., lkas_latch=False, stock_fcw=False, stock_aeb=False,
                         stock_adas_frontDepartureHUD=False, stock_lkc_off=False, stock_fcw_off=False)
    for i in range(16):
      p = self.cc.dngaPlan
      if i in (5, 10):
        p.source = "e2e" if i == 5 else "lead1"
        p.aTarget = -0.1 if i == 5 else 0.25
        p.modelMonoTime += 50_000_000
        p.context.radarModelMonoTime += 50_000_000
        p.context.radarMonoTime += 50_000_000
        p.planMonoTime += 50_000_000
      if i < 15:
        p.controlMonoTime = self.now
      else:
        self.now += 100_000_000
      out, frames = controller.update(self.cc.as_reader(), structs.CarControlSP(), cs, self.now)
      acc = [data for addr, data, _ in frames if addr == 0x273]
      self.assertEqual(len(acc), int(i in (0, 5, 10, 15)))
      if i == 5:
        self.assertFalse(acc[0][4] & 0x40)
        self.assertEqual(controller.longitudinal.motion.lead_index, 1)
      if i == 15:
        # A transient stale snapshot keeps neutral fallback framing but does
        # not tear down the engaged longitudinal state.
        self.assertTrue(controller.longitudinal.prev_enabled)
        self.assertEqual(controller.longitudinal.motion.lead_index, 1)
        self.assertEqual(out.accel, 0.)
      self.now += 10_000_000
