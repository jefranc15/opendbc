import os

from opendbc.car import get_safety_config, structs
from opendbc.car.dnga.carcontroller import CarController
from opendbc.car.dnga.carstate import CarState
from opendbc.car.dnga.radar_interface import RadarInterface
from opendbc.car.dnga.values import CAR, CarControllerParams
from opendbc.car.interfaces import CarInterfaceBase


class CarInterface(CarInterfaceBase):
  CarState = CarState
  CarController = CarController
  RadarInterface = RadarInterface

  @staticmethod
  def get_pid_accel_limits(CP, CP_SP, current_speed, cruise_speed):
    return CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX

  @staticmethod
  def _get_params(ret, candidate, fingerprint, car_fw, alpha_long, is_release, docs):
    if candidate != CAR.TOYOTA_YARIS_CROSS_HEV:
      raise ValueError(f"Unsupported DNGA car: {candidate}")

    ret.brand = "dnga"
    ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.dnga)]
    ret.transmissionType = structs.CarParams.TransmissionType.automatic
    ret.radarUnavailable = True

    # Preserve the steering geometry/tuning from the tested DragonPilot port.
    ret.steerControlType = structs.CarParams.SteerControlType.torque
    ret.steerLimitTimer = 0.1
    ret.steerActuatorDelay = 0.30
    # V6.0 base steering ratio; live learning may refine this estimate.
    ret.steerRatio = 17.0
    ret.lateralParams.torqueBP = [0, 10, 20, 35]
    ret.lateralParams.torqueV = [255, 255, 255, 255]
    ret.lateralTuning.init("pid")
    ret.lateralTuning.pid.kpBP = [0.0]
    ret.lateralTuning.pid.kpV = [0.32]
    ret.lateralTuning.pid.kiBP = [0.0]
    ret.lateralTuning.pid.kiV = [0.14]
    ret.lateralTuning.pid.kf = 0.000188

    ret.wheelSpeedFactor = 1.653
    ret.enableBsm = True
    ret.minEnableSpeed = -1.0
    ret.stoppingDecelRate = 0.25

    # Proven DNGA longitudinal gains retained from the DragonPilot port.
    ret.longitudinalTuning.kpBP = [0.0, 5.0, 20.0]
    ret.longitudinalTuning.kpV = [2.2, 2.0, 1.8]
    ret.longitudinalTuning.kiBP = [0.0]
    ret.longitudinalTuning.kiV = [0.0]
    ret.longitudinalActuatorDelay = 0.45
    ret.openpilotLongitudinalControl = True
    ret.dashcamOnly = False

    # ACC MAIN/SET/RES state is reconstructed in CarState exactly as on the
    # DragonPilot port, so keep pcmCruise tied to that software cruise state.
    ret.pcmCruise = True

    return ret

  def update(self, can_packets):
    self.CS.update_raw_can(can_packets, self.frame)
    ret, ret_sp = super().update(can_packets)

    # Diagnostic mode reproduces the pre-V11 CarInterface validity decision.
    # It is paired with a controller path that emits neutral replacement frames only.
    if os.getenv("DNGA_PREV11_PASSIVE_DIAG") != "1":
      stamps = ((0x1A0, self.CS.speed_rx_frame), (0x0A1, self.CS.brake_rx_frame),
                (0x277, self.CS.gas_rx_frame_277))
      ret.canValid = bool(ret.canValid and all(self.CS.rx_clock.age(addr, stamp) <= 10 for addr, stamp in stamps))
    self.CS.out = ret
    self.frame += 1
    return ret, ret_sp
