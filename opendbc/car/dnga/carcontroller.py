import json
from math import isfinite

from numpy import clip, interp

from opendbc.can import CANPacker
from opendbc.car import Bus
from opendbc.car.dnga.dngacan import (
  SetDistance,
  create_can_steer_command,
  dnga_create_accel_command,
  dnga_create_brake_command,
  dnga_create_hud,
)
from opendbc.car.dnga.dnga_hybrid_feedback import hybrid_brake_feedback_state, hybrid_feedback_snapshot
from opendbc.car.dnga.longitudinal import (
  LongitudinalController,
  R2_MOVING_MIN_SPEED,
  R2_TARGET_GAP_MAX_KPH,
  V63_RECOVERY_EPS_KPH,
  V63_RECOVERY_STEP_KPH,
  V62_TARGET_HORIZON_S,
)
from opendbc.car.dnga.rx_clock import rx_age
from opendbc.car.dnga.longitudinal_v50_legacy import LongitudinalCommand
from opendbc.car.dnga.stock_release_observer import compare as compare_stock_release
from opendbc.car.dnga.values import BrakeState, CarControllerParams
from opendbc.car.interfaces import CarControllerBase

try:
  from openpilot.common.swaglog import cloudlog
except Exception:
  cloudlog = None


def apply_dnga_steer_torque_limits(apply_torque, apply_torque_last, driver_torque, blinker_on, limits):
  reduced_torque_mult = 10 if blinker_on else 1.5
  driver_max_torque = 255 + driver_torque * reduced_torque_mult
  driver_min_torque = -255 - driver_torque * reduced_torque_mult

  max_steer_allowed = clip(driver_max_torque, 0, 255)
  min_steer_allowed = clip(driver_min_torque, -255, 0)
  apply_torque = clip(apply_torque, min_steer_allowed, max_steer_allowed)

  if apply_torque_last > 0:
    apply_torque = clip(
      apply_torque,
      max(apply_torque_last - limits.STEER_DELTA_DOWN, -limits.STEER_DELTA_UP),
      apply_torque_last + limits.STEER_DELTA_UP,
    )
  else:
    apply_torque = clip(
      apply_torque,
      apply_torque_last - limits.STEER_DELTA_UP,
      min(apply_torque_last + limits.STEER_DELTA_DOWN, limits.STEER_DELTA_UP),
    )
  return int(round(float(apply_torque)))


class CarController(CarControllerBase):
  def __init__(self, dbc_names, CP, CP_SP):
    super().__init__(dbc_names, CP, CP_SP)
    self.last_steer = 0
    self.last_normalized_torque = 0.0
    self.reported_accel = 0.0
    self.reported_speed = 0.0
    self.steer_rate_limited = False
    self.params = CarControllerParams(CP)
    self.packer = CANPacker(dbc_names[Bus.pt])
    self.stockLdw = False
    self.longitudinal = LongitudinalController()
    self.v62_last_log_signature = None
    self.v62_log_error_reported = False
    self.last_candidate = ()

  @staticmethod
  def _neutral_longitudinal_fallback(longitudinal_enabled, CS, pcm_cancel_cmd):
    """Keep the blocked factory camera IDs alive without granting drive authority.

    A temporarily missing/stale planner while the ACC session is otherwise
    healthy keeps READY framing at current speed, with both propulsion/decel
    mode bits clear. Cancel, driver brake, invalid CAN, or disengagement uses
    fully disabled framing. Gas override may preserve the visible ACC session,
    but never asserts IS_ACCEL.
    """
    session_continuity = bool(
      longitudinal_enabled
      and CS.out.cruiseState.enabled
      and CS.out.canValid
      and not pcm_cancel_cmd
      and not CS.out.brakePressed
    )
    if session_continuity:
      return LongitudinalCommand(
        True, False, float(CS.out.vEgo), False, False,
        BrakeState.READY, 0.0, 200,
      )
    return LongitudinalCommand(
      False, False, 0.0, False, False,
      BrakeState.DISABLED, 0.0, 200,
    )

  def _remember_sent_reference(self, command, CS, accel_data):
    """Remember the packed candidate target. This is not an ECU acknowledgement."""
    moving = bool(command.enabled and CS.out.canValid and
                  not CS.out.standstill and isfinite(CS.out.vEgo) and
                  CS.out.vEgo >= R2_MOVING_MIN_SPEED and
                  not getattr(CS.out, "gasPressed", False) and
                  not getattr(CS.out, "brakePressed", False) and
                  not self.longitudinal.sng_armed and
                  not self.longitudinal.stop_hold and
                  self.longitudinal.sng_release_count == 0)
    # Carry the encoded reference across a moving -> low speed transition
    # only for a continuous 0x21 cycle. HOLD and CREEPING stay independent.
    carry = (command.enabled and CS.out.canValid and not CS.out.standstill
             and command.brake_state == BrakeState.BRAKING
             and not (CS.out.gasPressed or CS.out.brakePressed)
             and (moving or self.longitudinal.boundary_target is not None))
    self.longitudinal.boundary_target = (int.from_bytes(bytes(accel_data)[2:4], 'big') / 360.
                                         if carry and len(accel_data) == 8 else None)
    if not moving or len(accel_data) != 8:
      self.longitudinal.v66_last_sent_reference_mps = None
      self.longitudinal.v66_last_sent_was_braking = False
      return
    # ACC_CMD is unsigned big-endian hundredths of a km/h at bytes 2-3.
    sent_speed = int.from_bytes(bytes(accel_data)[2:4], "big") / 360.0
    self.longitudinal.v66_last_sent_reference_mps = sent_speed
    self.longitudinal.v66_last_sent_was_braking = command.brake_state == BrakeState.BRAKING
    self.longitudinal.v62_command_reference_mps = sent_speed
    gap_kph = max(0.0, (float(CS.out.vEgo) - sent_speed) * 3.6)
    self.longitudinal.v62_applied_gap_kph = gap_kph
    if self.longitudinal.v63_recovery_active:
      self.longitudinal.v63_recovery_reference_mps = sent_speed
      self.longitudinal.v62_release_reference_mps = sent_speed
      self.longitudinal.v63_recovery_complete = gap_kph <= V63_RECOVERY_EPS_KPH
      self.longitudinal.r2_gap_kph = gap_kph
    elif command.brake_state == BrakeState.BRAKING and self.longitudinal.r2_moving:
      self.longitudinal.v62_cycle_reference_mps = sent_speed
      self.longitudinal.v62_release_reference_mps = sent_speed
      self.longitudinal.r2_gap_kph = gap_kph

  def _apply_brake_propulsion_interlock(self, command, CS, frame):
    """Final physical-brake acceleration veto for the selected controller.

    0x275 brake request plus 0x08C friction remain a hard physical-braking
    acceleration veto. The controller also checks four raw observations
    during handoff. The limited candidate is for offline evaluation only.
    """
    feedback = hybrid_feedback_snapshot(CS, frame)
    fresh, physical_braking = hybrid_brake_feedback_state(feedback)

    if command.brake_state == BrakeState.HOLD:
      # Preserve the inherited confirmed-standstill HOLD mode bits and target.
      return command

    hydraulic = command.brake_state in (BrakeState.BRAKING, BrakeState.CREEPING)
    release_pump = command.pump < 0.0

    # One controller object retains the historical low-speed SNG logic.
    # Only its authorized moving-brake/release phase owns a below-vEgo
    # 0x273 target. All SNG/CREEPING/low-speed commands keep the original
    # neutral hydraulic target at current speed.
    moving_brake_phase = (
      CS.out.vEgo >= R2_MOVING_MIN_SPEED
      and not CS.out.standstill
      and not self.longitudinal.sng_armed
      and not self.longitudinal.stop_hold
      and self.longitudinal.sng_release_count == 0
      and (self.longitudinal.r2_moving or self.longitudinal.v63_recovery_active or
           frame < self.longitudinal.r2_release_until_frame)
    )

    if physical_braking:
      # Brake-specific 0x275 / 0x08C feedback blocks renewed propulsion.
      self.longitudinal.handoff_pending = True
      self.longitudinal.handoff_ready_counter = 0
      self.longitudinal.kinematic_ready_counter = 0

    # Disabled commands already carry the base controller's explicit disabled
    # framing. Do not replace their target with vEgo in the release interlock.
    if not command.enabled:
      return command

    if hydraulic:
      command.is_accel = False
      command.is_decel = True
      if not moving_brake_phase:
        # Preserve prior SNG and legacy hydraulic CAN behavior.
        command.speed = float(CS.out.vEgo)
        self.longitudinal.speed_offset = 0.0
    elif release_pump:
      command.is_accel = False
      if moving_brake_phase and self.longitudinal.v63_recovery_active:
        # The moving V6.3 pump tail is an actuator-release phase.  Preserve its
        # bounded target recovery and keep both 0x273 mode bits neutral.
        command.is_decel = False
      else:
        # Preserve historical low-speed/SNG release behavior.
        command.is_decel = True
        command.speed = float(CS.out.vEgo)
        self.longitudinal.speed_offset = 0.0
    elif not fresh or physical_braking or self.longitudinal.handoff_pending:
      # After 0x271 releases, neutralize both 0x273 mode bits until the
      # inherited HEV handoff and brake-feedback gates allow propulsion.
      command.is_accel = False
      command.is_decel = False
      if not (moving_brake_phase and self.longitudinal.v63_recovery_active):
        command.speed = float(CS.out.vEgo)
      self.longitudinal.speed_offset = 0.0

    # A neutral post-brake reference must not chase an unexplained rise beyond
    # SET. Apply this after the mode interlock so READY preparation and the
    # pump tail share the same boundary. Keep the existing 10.7 km/h maximum
    # reference gap if SET changes suddenly while a cycle is in progress.
    if (moving_brake_phase and not hydraulic and
        self.longitudinal.v63_recovery_active and self.longitudinal.handoff_pending and
        CS.out.canValid and isfinite(CS.out.cruiseState.speed) and
        CS.out.cruiseState.speed > 0.0 and isfinite(CS.out.vEgo) and
        CS.out.vEgo > CS.out.cruiseState.speed):
      floor = max(0.0, CS.out.vEgo - R2_TARGET_GAP_MAX_KPH / 3.6)
      command.speed = min(command.speed, max(CS.out.cruiseState.speed, floor))
      command.is_accel = False
      command.is_decel = False

    previous = getattr(self.longitudinal, 'boundary_target', None)
    if (previous is not None and command.brake_state == BrakeState.BRAKING
        and not CS.out.standstill and not (CS.out.gasPressed or CS.out.brakePressed)):
      floor = max(0., CS.out.vEgo - R2_TARGET_GAP_MAX_KPH / 3.6)
      command.speed = max(floor, min(command.speed, previous + V63_RECOVERY_STEP_KPH / 3.6))
    return command

  def _record_longitudinal_output(self, command, accel_data, brake_data, v_ego):
    # DNGA encodes a speed target and a brake index, not a measured acceleration.
    # Report the selected propulsion request only when the final candidate allows it.
    self.reported_speed = int.from_bytes(accel_data[2:4], "big") / 360.0 if command.enabled else 0.0
    self.reported_accel = 0.0
    if not command.enabled:
      return
    if brake_data[1] in (BrakeState.BRAKING, BrakeState.CREEPING, BrakeState.HOLD):
      self.reported_accel = min(0.0, (brake_data[5] - 200) / 100.0)
    elif command.is_accel and self.reported_speed > v_ego and self.longitudinal.motion is not None:
      self.reported_accel = max(0.0, min(self.longitudinal.motion.requested, self.longitudinal.motion.accel))

  def update(self, CC, CC_SP, CS, now_nanos):
    del CC_SP
    clock = getattr(CS, "rx_clock", None)
    if clock is not None:
      # Replay supplies the first event time in a potentially multi-event batch.
      clock.now_ns = max(clock.latest_ns, now_nanos)

    enabled = bool(CC.enabled)
    lat_active = bool(CC.latActive)
    long_active = bool(CC.longActive)
    actuators = CC.actuators
    pcm_cancel_cmd = bool(CC.cruiseControl.cancel)
    hud_control = CC.hudControl

    can_sends = []

    # Advance both the limiter and its history only on actual steering slots.
    if self.frame % CarControllerParams.STEER_STEP == 0:
      limit = max(1.0, float(interp(CS.out.vEgo, self.params.STEER_BP, self.params.STEER_LIM_TORQ)))
      requested = int(round(actuators.torque * limit))
      steer_req = (lat_active or self.stockLdw) and CS.lkas_latch and CS.out.canValid
      torque = apply_dnga_steer_torque_limits(
        requested, self.last_steer, CS.out.steeringTorqueEps, CS.out.leftBlinker != CS.out.rightBlinker, self.params
      ) if steer_req else 0
      can_sends.append(create_can_steer_command(
        self.packer, torque, steer_req, self.frame // CarControllerParams.STEER_STEP % 16,
      ))
      self.last_steer = torque
      self.last_normalized_torque = torque / limit
      self.steer_rate_limited = bool(steer_req and requested != torque and not CS.out.steeringPressed)

    longitudinal_enabled = (
      enabled and self.CP.openpilotLongitudinalControl
      and (long_active or CS.out.gasPressed)
    )
    # Use the same personality snapshot for the cluster and low-speed policy.
    set_distance = SetDistance.from_bars(hud_control.leadDistanceBars)
    command = self.longitudinal.update(
      longitudinal_enabled, CS, self.frame, actuators.accel,
      pcm_cancel_cmd, hud_control.leadVisible,
      active=(long_active or CS.out.gasPressed), now_nanos=now_nanos, set_distance=set_distance,
      snapshot=CC.dngaPlan,
    )

    neutral_fallback = False
    if command is None and self.frame % CarControllerParams.ACC_STEP == 0:
      neutral_fallback = True
      command = self._neutral_longitudinal_fallback(
        longitudinal_enabled, CS, pcm_cancel_cmd,
      )

    if command is not None:
      before_interlock = (
        bool(command.enabled), bool(command.is_accel), bool(command.is_decel),
        int(command.brake_state), float(command.pump), int(command.magnitude),
        float(command.speed),
      )
      command = self._apply_brake_propulsion_interlock(command, CS, self.frame)

      motion = getattr(self.longitudinal, "motion", None)
      if (not neutral_fallback and motion is not None and motion.inhibit_drive
          and command.brake_state == BrakeState.READY and command.is_accel):
        command.is_accel = False
        command.speed = min(command.speed, float(CS.out.vEgo))
        self.longitudinal.speed_offset = min(0., self.longitudinal.speed_offset)

      accel_can = dnga_create_accel_command(
        self.packer, CS.cruise_speed, CS.out.cruiseState.available,
        command.enabled, command.lead, command.speed,
        command.is_accel, command.is_decel, set_distance,
      )
      brake_can = dnga_create_brake_command(
        self.packer, command.brake_state, command.pump, command.magnitude,
        self.frame // CarControllerParams.ACC_STEP % 8,
      )
      hud_can = dnga_create_hud(
        self.packer, CS.out.cruiseState.available and CS.lkas_latch, enabled,
        hud_control.leftLaneVisible, hud_control.rightLaneVisible, self.stockLdw,
        CS.stock_fcw, CS.stock_aeb, CS.stock_adas_frontDepartureHUD,
        CS.stock_lkc_off, CS.stock_fcw_off,
      )
      can_sends.extend((accel_can, brake_can, hud_can))

      # Current opendbc tuples are (address, data, bus), not DP 0.8.13's layout.
      # A fallback is continuity framing only. Never feed it into the braking
      # target/recovery history or report it as an applied actuator request.
      if neutral_fallback:
        # Break target continuity without disturbing the separate bounded
        # recovery observation. A rejected command must never become the
        # reference for the next accepted braking/propulsion cycle.
        self.longitudinal.boundary_target = None
        self.longitudinal.v66_last_sent_reference_mps = None
        self.longitudinal.v66_last_sent_was_braking = False
        self.reported_speed = 0.0
        self.reported_accel = 0.0
      else:
        self._remember_sent_reference(command, CS, accel_can[1])
        self._record_longitudinal_output(command, accel_can[1], brake_can[1], CS.out.vEgo)

      signature = (
        getattr(self.longitudinal, "v62_phase", None), int(command.brake_state),
        round(float(command.pump), 2), bool(command.is_accel), bool(command.is_decel),
      )
      log_due = self.frame % 20 == 0 or signature != self.v62_last_log_signature
      self.v62_last_log_signature = signature
      if log_due and cloudlog is not None:
        try:
          motion = getattr(self.longitudinal, "motion", None)
          feedback = hybrid_feedback_snapshot(CS, self.frame)
          brake_feedback = hybrid_brake_feedback_state(feedback)
          rpm_age = rx_age(CS, 0x037, getattr(CS, "engine_rpm_rx_frame_037", -1000000), self.frame)
          gas_age = rx_age(CS, 0x277, getattr(CS, "gas_rx_frame_277", -1000000), self.frame)
          rpm = getattr(CS, "engine_rpm_raw_037", None) if 0 <= rpm_age <= 25 else None
          diagnostic = compare_stock_release(
            clock.frame if clock is not None else self.frame, getattr(CS, "v61_camera_brake", None),
            getattr(CS, "v61_camera_acc", None), command, brake_feedback,
            float(CS.out.vEgo), rpm, clock=clock,
          )
          op_brake_active = bool(
            command.enabled and command.brake_state in (BrakeState.BRAKING, BrakeState.CREEPING, BrakeState.HOLD)
          )
          op_brake_strength = (
            max(0.0, (200 - (int(command.magnitude) & 0xFF)) / 100.0)
            if command.brake_state in (BrakeState.BRAKING, BrakeState.CREEPING, BrakeState.HOLD) else 0.0
          )
          brake_feedback_fresh, physical_braking = brake_feedback
          torque_values = (
            int(feedback.get("torque_request", 0)),
            int(feedback.get("torque_actual", 0)),
            int(feedback.get("torque_12a", 0)),
            int(feedback.get("torque_125", 0)),
          )
          torque_positive_count = sum(value > 0 for value in torque_values)
          hev_brake_word_nonneg = int(feedback.get("brake_request", 0)) >= 0
          diagnostic.update({
            "diagnostic_schema": 9,
            "op_brake_active": op_brake_active,
            "op_brake_strength": round(float(op_brake_strength), 3),
            "hev_brake_word_nonneg": bool(hev_brake_word_nonneg),
            "hev_brake_word_clear": bool(
              feedback.get("fresh", False) and hev_brake_word_nonneg and feedback.get("brakes_clear", False)
            ),
            "hev_torque_positive_count": int(torque_positive_count),
            "hev_positive_torque_while_op_braking": bool(
              op_brake_active and feedback.get("fresh", False) and torque_positive_count > 0
            ),
            "hev_brake_clear_while_op_braking": bool(
              op_brake_active and brake_feedback_fresh and not physical_braking
            ),
            "planner_source": getattr(motion, "planner_source", None),
            "drive_inhibited": getattr(motion, "inhibit_drive", False),
            "candidate": "v11.0-sunnypilot",
            "before_interlock": before_interlock,
            "can_candidates_generated": bool(can_sends),
            "can_candidate_count": len(can_sends),
            "neutral_fallback": neutral_fallback,
            "motion_source": getattr(motion, "source", None),
            "speed_source": getattr(motion, "speed_source", None),
            "motion_reason": getattr(motion, "reason", None),
            "motion_mps2": getattr(motion, "accel", None),
            "plan_stamp": getattr(motion, "stamp", None),
            "radar_stamp": getattr(motion, "radar_stamp", None),
            "plan_model_stamp": getattr(motion, "model_stamp", None),
            "radar_model_stamp": getattr(motion, "radar_model_stamp", None),
            "plan_near_mps2": getattr(motion, "plan_accel", None),
            "pid_p_i_feedforward": getattr(motion, "pid_terms", ()),
            "observed_lead_index": getattr(motion, "lead_index", -1),
            "matched_lead": bool(getattr(motion, "has_lead", False)),
            "lead_distance_m": getattr(motion, "distance", None),
            "lead_relative_mps": getattr(motion, "relative", None),
            "set_speed_mps": float(CS.out.cruiseState.speed),
            "encoded_target_kph": int.from_bytes(bytes(accel_can[1])[2:4], "big") / 100.0,
            "restart_state": getattr(self.longitudinal, "restart_state", None),
            "restart_independent_samples": getattr(self.longitudinal, "restart_count", 0),
            "restart_limited": bool(getattr(self.longitudinal, "restart_limited", False)),
            "entry_confirmations": getattr(self.longitudinal, "r2_normal_reentry_counter", 0),
            "actuator_accel_request_mps2": float(actuators.accel),
            "a_ego_mps2": float(CS.out.aEgo),
            "r2_phase": getattr(self.longitudinal, "r2_authority", None),
            "v62_phase": getattr(self.longitudinal, "v62_phase", None),
            "v62_reference_reason": getattr(self.longitudinal, "v62_reference_reason", None),
            "v62_target_horizon_s": V62_TARGET_HORIZON_S,
            "v62_command_reference_mps": getattr(self.longitudinal, "v62_command_reference_mps", None),
            "v62_release_reference_mps": getattr(self.longitudinal, "v62_release_reference_mps", None),
            "v62_applied_gap_kph": getattr(self.longitudinal, "v62_applied_gap_kph", None),
            "handoff_pending": bool(getattr(self.longitudinal, "handoff_pending", False)),
            "v63_recovery_active": bool(getattr(self.longitudinal, "v63_recovery_active", False)),
            "v63_recovery_complete": bool(getattr(self.longitudinal, "v63_recovery_complete", False)),
            "v66_urgent_reason": getattr(self.longitudinal, "v66_urgent_reason", None),
            "v66_fast_preview": bool(getattr(self.longitudinal, "v66_fast_preview", False)),
            "hybrid_feedback": feedback,
            "rpm_age_frames": rpm_age,
            "gas_age_frames": gas_age,
            "gas_fresh": 0 <= gas_age <= 25,
            "driver_brake_pressed": bool(CS.out.brakePressed),
            "driver_gas_pressed": bool(CS.out.gasPressed),
            "candidate_0x273_hex": bytes(accel_can[1]).hex(),
            "candidate_0x271_hex": bytes(brake_can[1]).hex(),
          })
          cloudlog.info("DNGA_V11_CANDIDATE %s",
                        json.dumps(diagnostic, sort_keys=True, separators=(",", ":")))
        except Exception as exc:
          if not self.v62_log_error_reported:
            self.v62_log_error_reported = True
            try:
              cloudlog.warning("DNGA_V11_DIAGNOSTIC_ERROR %r", exc)
            except Exception:
              pass

    elif (not longitudinal_enabled or not long_active or not self.longitudinal.prev_enabled
          or pcm_cancel_cmd or CS.out.gasPressed or CS.out.brakePressed or not CS.out.canValid
          or self.frame % CarControllerParams.ACC_STEP == 0):
      self.reported_speed = self.reported_accel = 0.0

    if command is None and self.frame % CarControllerParams.ACC_STEP == 0:
      # Keep the camera replacement frames alive with neutral values.
      can_sends.append(dnga_create_accel_command(
        self.packer, CS.cruise_speed, CS.out.cruiseState.available,
        False, False, 0.0, False, False, set_distance,
      ))
      can_sends.append(dnga_create_brake_command(
        self.packer, BrakeState.DISABLED, 0.0, 200,
        self.frame // CarControllerParams.ACC_STEP % 8,
      ))
      can_sends.append(dnga_create_hud(
        self.packer, CS.out.cruiseState.available and CS.lkas_latch, enabled,
        hud_control.leftLaneVisible, hud_control.rightLaneVisible, self.stockLdw,
        CS.stock_fcw, CS.stock_aeb, CS.stock_adas_frontDepartureHUD,
        CS.stock_lkc_off, CS.stock_fcw_off,
      ))

    self.last_candidate = tuple(can_sends)
    new_actuators = actuators.as_builder()
    # Preserve openpilot's torque convention. The DNGA wire field has opposite sign.
    new_actuators.torque = self.last_normalized_torque
    new_actuators.torqueOutputCan = self.last_steer
    new_actuators.accel = self.reported_accel
    new_actuators.speed = self.reported_speed

    self.frame += 1
    return new_actuators, can_sends
