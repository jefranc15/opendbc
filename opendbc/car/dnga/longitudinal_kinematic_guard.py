"""DNGA longitudinal input checks and brake-to-drive handoff.

The v11 moving path evaluates an offline limited restart. Historical
regression cases and low-speed operation retain the original all-clear gate.
"""

from dataclasses import replace

from numpy import clip, interp
from opendbc.car.dnga.dnga_hybrid_feedback import (
  hybrid_brake_feedback_state,
  hybrid_propulsion_feedback_state, stable_residual, residual_values,
)
from opendbc.car.dnga.longitudinal_op_only import LongitudinalController as OpenpilotOnlyLongitudinalController
from opendbc.car.dnga.values import BrakeState, CarControllerParams, LongitudinalParams as P
from opendbc.car.dnga.dnga_motion import MAX_PLAN_WATCHDOG_FRAMES, MotionResolver


# V5.0 normal moving brake -> coast policy.
COAST_HANDOFF_MIN_SPEED = 10.0  # m/s; keep low-speed/SNG behavior conservative
COAST_HANDOFF_PID_ACCEL = 0.10  # downstream PID says braking is already excessive
COAST_HANDOFF_AEGO_MAX = -0.05  # car must still be measurably decelerating
COAST_HANDOFF_CONFIRM_COUNT = 4  # ~0.20 s at the 20 Hz DNGA ACC update rate
COAST_HANDOFF_BRAKE_BP = [10.0, 15.0, 25.0, 35.0]
COAST_HANDOFF_BRAKE_V = [0.18, 0.22, 0.26, 0.28]
COAST_REENTRY_FRAMES = 40  # 0.40 s normal re-entry hysteresis; urgent/stop paths bypass it

# Post-brake propulsion may arm only once the release surge/remaining decel is calm.
KINEMATIC_READY_AEGO_MIN = -0.20
KINEMATIC_READY_AEGO_MAX = 0.15
KINEMATIC_SURGE_AEGO = 0.25
KINEMATIC_READY_COUNT = 3  # ~0.15 s at the 20 Hz DNGA ACC update rate
# Experimental offline comparison. Require twice the observation window
# and a narrower acceleration band for the positive residual hypothesis.
LIMITED_READY_COUNT = 2 * KINEMATIC_READY_COUNT
LIMITED_ENTRY_AEGO_MAX = 0.05


class LongitudinalController(OpenpilotOnlyLongitudinalController):
  def __init__(self):
    super().__init__()
    self.motion_resolver = MotionResolver()
    self.kinematic_ready_counter = 0
    self.kinematic_last_a_ego = 0.0
    self.coast_release_counter = 0
    self.v63_propulsion_feedback_fresh = False
    self.v63_propulsion_feedback_clear = False
    self.v63_propulsion_feedback_positive = False

  def _update_near_set_coast(self, CS, plan, lead_state, apply_accel):
    # Never synthesize a negative 0x273 target near the cruise setpoint.
    self.near_set_coast_active = False
    self.near_set_coast_counter = 0
    return False

  @staticmethod
  def _hybrid_brake_state(session):
    # Only 0x275 brake request and 0x08C friction have control authority.
    return hybrid_brake_feedback_state(session.feedback)

  @staticmethod
  def _coast_handoff_brake_limit(v_ego):
    return float(interp(v_ego, COAST_HANDOFF_BRAKE_BP, COAST_HANDOFF_BRAKE_V))

  def _start_staged_release(self, frame):
    """Release normal moving hydraulic braking directly into neutral coast.

    The inherited SNG release still emits its own brief READY/-0.4 sequence via
    brake.sng_release. What is removed here is the extra normal moving
    release_pump tail that V4.3.10 showed could keep RPM climbing for ~0.8 s.
    """
    self.handoff_pending = True
    self.handoff_ready_counter = 0
    self.kinematic_ready_counter = 0
    self.release_pump_until_frame = frame
    self.release_lead_until_frame = max(
      self.release_lead_until_frame, frame + P.RELEASE_LEAD_HOLD_FRAMES
    )
    self.speed_offset = 0.0

  def _clear_hydraulic(self, frame, reentry=True):
    super()._clear_hydraulic(frame, reentry=reentry)
    self.coast_release_counter = 0
    if reentry:
      # Prevent the V4.3.9-style brake-off/brake-on chatter. The base urgent,
      # stopped-lead and guard entry paths explicitly bypass this deadline.
      self.brake_reentry_frame = max(
        self.brake_reentry_frame, frame + COAST_REENTRY_FRAMES
      )

  def _update_hydraulic(self, CS, frame, session, apply_accel, plan, lead_state):
    """Let sustained positive PID demand hand normal moving braking to coast.

    V4.3.10 suppressed positive PID while the planner was still negative. That
    stopped chatter, but the logs showed it could hold 0x271 for many seconds
    after the car was already slowing enough, with RPM building throughout.

    V5.0 admits a bounded coast handoff only at >=10 m/s, only with a trusted
    lead and fresh plan, only while the car is still decelerating, and never in
    urgent/emergency/SNG/hold contexts. The original plan remains authoritative
    everywhere else and immediately after this call.
    """
    emergency_closing = (
      lead_state.relevant
      and lead_state.status
      and (lead_state.closing_speed >= P.EMERGENCY_CLOSING_SPEED)
      and (lead_state.ttc <= P.EMERGENCY_TTC)
      and (plan.brake >= P.EMERGENCY_PLANNER_BRAKE)
    )
    urgent_closing = (
      (
        lead_state.urgent
        and (
          plan.brake >= P.URGENT_PLANNER_DECEL
          or (
            lead_state.closing_speed >= P.URGENT_CLOSING_SPEED
            and lead_state.ttc <= P.URGENT_TTC
          )
        )
      )
      or emergency_closing
    )

    coast_release_candidate = (
      self.brake_active
      and (not self.curve_brake_active)
      and session.allowed
      and (CS.out.vEgo >= COAST_HANDOFF_MIN_SPEED)
      and plan.fresh
      and lead_state.relevant
      and lead_state.status
      and (not urgent_closing)
      and (not self.urgent_brake)
      and (not self.sng_armed)
      and (not self.stop_hold)
      and (apply_accel >= COAST_HANDOFF_PID_ACCEL)
      and (CS.out.aEgo <= COAST_HANDOFF_AEGO_MAX)
      and (plan.brake <= self._coast_handoff_brake_limit(float(CS.out.vEgo)))
    )

    if coast_release_candidate:
      self.coast_release_counter = min(
        self.coast_release_counter + 1, COAST_HANDOFF_CONFIRM_COUNT
      )
    else:
      self.coast_release_counter = 0

    hydraulic_plan = plan
    if self.coast_release_counter >= COAST_HANDOFF_CONFIRM_COUNT:
      # Present only the hydraulic sub-state with a release-level plan so the
      # inherited rate-limited release machinery ramps 0x271 down smoothly.
      # _update_propulsion later receives the untouched original plan.
      hydraulic_plan = replace(
        plan,
        accel=max(float(plan.accel), -0.04),
        brake=min(float(plan.brake), max(0.0, P.PLANNER_RELEASE - 0.01)),
        lead_lookahead_brake=0.0,
      )

    return super()._update_hydraulic(
      CS, frame, session, apply_accel, hydraulic_plan, lead_state
    )

  def _update_handoff_feedback(self, session, propulsion, brake, CS=None, frame=None):
    """Gate propulsion after real braking until the HEV and chassis are calm."""
    brake_feedback_fresh, physical_braking = self._hybrid_brake_state(session)
    propulsion_feedback_fresh, propulsion_feedback_clear, propulsion_feedback_positive = (
      hybrid_propulsion_feedback_state(session.feedback)
    )
    self.v63_propulsion_feedback_fresh = propulsion_feedback_fresh
    self.v63_propulsion_feedback_clear = propulsion_feedback_clear
    self.v63_propulsion_feedback_positive = propulsion_feedback_positive
    release_active = brake.hydraulic or brake.sng_release or brake.release_pump
    unexpected_surge = (
      self.kinematic_last_a_ego >= KINEMATIC_SURGE_AEGO
      and not propulsion.positive_agreement
    )

    if CS is not None and self.motion is not None:
      if not self.in_sng:
        return self._moving_handoff(CS, frame, session, propulsion, release_active,
                                    physical_braking, unexpected_surge)
      if self.restart_limited:
        self.handoff_pending = True
        self.speed_offset = 0.
      self.restart_limited = self.restart_hold = False
      self.restart_state, self.restart_count = 'low_speed', 0
      self.restart_sample = self.restart_anchor = None

    # Mild negative planner demand is COAST, not a brake event. Only commanded
    # 0x271/release activity, physical brake feedback, or an unexplained surge
    # arms the brake-to-propulsion handoff.
    if (release_active or physical_braking or unexpected_surge or
        (self.handoff_pending and propulsion_feedback_positive)):
      self.handoff_pending = True
      self.handoff_ready_counter = 0
      self.kinematic_ready_counter = 0

    if not session.enabled:
      self.handoff_pending = False
      self.handoff_ready_counter = 0
      self.kinematic_ready_counter = 0
      propulsion.ramp_ready = True
      return

    # No fixed normal-moving dwell: once 0x271 is gone, acceleration can return
    # promptly if physical braking is fresh/clear and vehicle acceleration has
    # settled. The lower bound also prevents acceleration while still strongly
    # decelerating; the upper bound blocks the V4.3.10 release surge.
    ready_candidate = (
      self.handoff_pending
      and not release_active
      and brake_feedback_fresh
      and not physical_braking
      and propulsion_feedback_fresh
      and propulsion_feedback_clear
      and propulsion.positive_agreement
      and self.speed_offset >= -P.SPEED_OFFSET_EPS
      and (
        KINEMATIC_READY_AEGO_MIN
        <= self.kinematic_last_a_ego
        <= KINEMATIC_READY_AEGO_MAX
      )
    )
    if ready_candidate:
      self.kinematic_ready_counter = min(
        self.kinematic_ready_counter + 1, KINEMATIC_READY_COUNT
      )
    elif self.handoff_pending:
      self.kinematic_ready_counter = 0

    if self.handoff_pending and self.kinematic_ready_counter >= KINEMATIC_READY_COUNT:
      self.handoff_pending = False
      self.handoff_ready_counter = 0
      self.kinematic_ready_counter = 0

    propulsion.ramp_ready = not self.handoff_pending

  def _moving_handoff(self, CS, frame, session, propulsion, releasing, physical, surge):
    """Offline candidate only. Keep the all-clear rule for ordinary drive.

    Compare three independent observations. Never grant a restart by timeout.
    A stable, low positive residual can qualify only for the restricted
    candidate, only after neutral recovery and while OP requests propulsion.
    Any loss of eligibility puts the handoff back into neutral.
    """
    snapshot = session.feedback
    was_limited = self.restart_limited
    if releasing:
      self.restart_spent = False
    self.restart_limited = False
    self.restart_hold = False
    self.kinematic_ready_counter = self.handoff_ready_counter = 0
    waiting = self.handoff_pending or was_limited or releasing or physical or surge
    mode = 'idle'
    out = CS.out
    if not session.allowed:
      mode = 'override'
    elif releasing or physical:
      mode = 'braking' if releasing else 'physical_brake'
    elif surge:
      mode = 'surge'
    elif waiting:
      if not snapshot['fresh'] or not snapshot['consistent']:
        mode = 'invalid_feedback'
      elif not propulsion.positive_agreement or self.motion.accel < P.ACCEL_ENTRY:
        mode = 'no_drive_demand'
      elif not KINEMATIC_READY_AEGO_MIN <= out.aEgo <= KINEMATIC_READY_AEGO_MAX:
        mode = 'unsettled'
      elif self.speed_offset < -P.SPEED_OFFSET_EPS or (self.v63_recovery_active and
                                                        not self.v63_recovery_complete):
        mode = 'recovering'
      elif snapshot['propulsion_clear']:
        mode = 'clear'
      elif ((was_limited or (self.v63_recovery_active and not self.restart_spent))
            and self._limited_restart_eligible(CS, frame, snapshot, propulsion, was_limited)):
        mode = 'limited'
      else:
        mode = 'positive_veto'

    self.handoff_pending = bool(waiting and session.enabled)
    if mode != self.restart_state or mode not in ('clear', 'limited'):
      self.restart_count = 0
      self.restart_sample = self.restart_anchor = None
    self.restart_state = mode
    if mode in ('clear', 'limited'):
      required = LIMITED_READY_COUNT if mode == 'limited' else KINEMATIC_READY_COUNT
      sample = (self.motion.stamp, self.motion.radar_stamp, self.motion.model_stamp) + tuple(
        frame - snapshot['ages'][key] for key in ('275', '2c9', '12a', '125', '08c'))
      independent = self.restart_sample is None or all(a > b for a, b in zip(sample, self.restart_sample))
      if independent:
        self.restart_sample = sample
        if mode == 'limited' and self.restart_anchor is None:
          self.restart_anchor = residual_values(snapshot)
        self.restart_count = min(required, self.restart_count + 1)
      # A held, still-fresh plan cannot advance a ramp. Do not toggle
      # drive mode just because the plan and CAN clocks differ by a tick.
      if self.restart_count >= required:
        self.restart_hold = was_limited and not independent
        self.handoff_pending = False
        self.restart_limited = mode == 'limited'
        if self.restart_limited:
          # If eligibility is lost, require fully clear feedback or an
          # entirely new brake/release cycle. Never pulse on repeated retries.
          self.restart_spent = True
    if self.handoff_pending:
      self.speed_offset = 0.
      if was_limited and not releasing and session.allowed:
        self.v63_recovery_active = True
        self.v63_recovery_complete = False
        self.v63_recovery_reference_mps = min(out.vEgo, out.cruiseState.speed)
    propulsion.ramp_ready = not self.handoff_pending

  def _limited_restart_eligible(self, CS, frame, snapshot, propulsion, continuing):
    out = CS.out
    if (out.standstill or out.vEgo < P.LOW_SPEED_MAX
        or out.aEgo > (KINEMATIC_READY_AEGO_MAX if continuing else LIMITED_ENTRY_AEGO_MAX)
        or max(snapshot['ages'].values()) > CarControllerParams.ACC_STEP
        or frame - min(self.plan_frame, self.radar_frame) > CarControllerParams.ACC_STEP
        or abs(out.vEgoRaw - out.vEgo) > P.CRUISE_DECEL_MARGIN
        or max(out.vEgo, out.vEgoRaw) + P.LOW_SPEED_OFFSET_CAP >= out.cruiseState.speed
        or frame < self.overshoot_block_until_frame or propulsion.engagement_guard
        or self.motion.reason != 'tracking_drive' or self.motion.urgent != 'none'
        or self.motion.fast or self.motion.relative < 0.
        or min(self.motion.accels[:P.LEAD_LOOKAHEAD_COUNT]) < 0.
        or self.motion.speeds[12] <= out.vEgo
        or snapshot['brake_request'] != 0 or snapshot['friction'] != 0):
      return False
    return stable_residual(snapshot, self.restart_anchor)

  def _update_speed_offset(self, CS, frame, session, propulsion, plan, brake):
    """Keep 0x273 neutral for coast/brake; only positive propulsion gets offset."""
    if not session.allowed:
      self.speed_offset = 0.0
      if not session.enabled:
        self.handoff_pending = False
        self.handoff_ready_counter = 0
        self.kinematic_ready_counter = 0
      return

    brake_feedback_fresh, physical_braking = self._hybrid_brake_state(session)

    # Do not accumulate a positive speed offset while braking. The moving
    # reference is applied later by the HEV command builder.
    if brake.hydraulic or brake.release_pump or brake.sng_release:
      self.speed_offset = 0.0
      self.handoff_pending = True
      self.handoff_ready_counter = 0
      self.kinematic_ready_counter = 0
      return

    # If the HEV is still physically braking after 0x271 releases, remain
    # neutral and wait. Do not deepen the speed target or arm propulsion.
    if brake_feedback_fresh and physical_braking:
      self.speed_offset = 0.0
      self.handoff_pending = True
      self.handoff_ready_counter = 0
      self.kinematic_ready_counter = 0
      return

    # Mild planner deceleration is a true coast state: no hydraulic brake and
    # no deliberate negative ACC_CMD offset.
    if propulsion.accel <= -P.DECEL_DEADBAND:
      self.speed_offset = 0.0
      return

    # After a real brake event, stay neutral until the handoff gate clears.
    if self.handoff_pending:
      self.speed_offset = 0.0
      return

    # Positive propulsion keeps the existing bounded/ramped V4.3 behavior.
    return super()._update_speed_offset(CS, frame, session, propulsion, plan, brake)

  def _build_command(self, CS, frame, session, plan, lead_state, brake, propulsion):
    command = super()._build_command(CS, frame, session, plan, lead_state, brake, propulsion)

    if not session.enabled or session.gas_override or brake.state == BrakeState.HOLD:
      return command

    brake_feedback_fresh, physical_braking = self._hybrid_brake_state(session)

    # Actual commanded braking (and the explicit low-speed SNG release) keeps
    # DECEL framing, but ACC_CMD is neutral during moving hydraulic braking.
    if brake.hydraulic or brake.sng_release or brake.release_pump:
      command.speed = 0.0 if brake.sng_release else float(CS.out.vEgo)
      command.is_accel = False
      command.is_decel = True
      return command

    # Physical brake/regen can linger after 0x271 has released. The accel veto
    # remains hard, but use neutral framing to let the HEV unwind instead of
    # perpetuating regen/engine braking through IS_DECEL.
    if brake_feedback_fresh and physical_braking:
      command.speed = float(CS.out.vEgo)
      command.is_accel = False
      command.is_decel = False
      return command

    # Mild slowing and post-brake handoff are true coast: both mode bits zero.
    if propulsion.accel <= -P.DECEL_DEADBAND or self.handoff_pending:
      command.speed = float(CS.out.vEgo)
      command.is_accel = False
      command.is_decel = False
      return command

    return command

  def update(self, enabled, CS, frame, accel, pcm_cancel_cmd, lead, active=False, motion=None, now_nanos=0, *, set_distance: int, snapshot=None):
    """Evaluate one fresh controls snapshot; never reuse a prior motion request.

    Only ACC slots need a longitudinal decision. Judging snapshot validity on
    every 100 Hz control frame made a single stale planner/radar sample reset
    lead trust, SNG/HOLD, and the brake ramp. Missing/stale snapshots now skip
    only that ACC slot (the caller emits neutral framing) without tearing down
    engagement-local state; real session exits still reset at the next ACC slot.
    """
    if frame % CarControllerParams.ACC_STEP:
      return None
    if motion is None:
      motion = self.motion_resolver.resolve(CS.out, accel, now_nanos, snapshot)
    out = CS.out
    session_permitted = (enabled and active and out.canValid and out.cruiseState.enabled
                         and not (pcm_cancel_cmd or out.brakePressed))
    if not session_permitted:
      if self.prev_enabled:
        self._reset(frame, 0.)
      self.prev_enabled = False
      return None
    if (motion is None or motion.requested != accel
        or motion.stamp < self.last_plan_stamp or motion.radar_stamp < self.last_radar_stamp):
      # Transient missing/stale/mismatched planner snapshot. Do not reuse a
      # prior request (return None), but preserve the held longitudinal state.
      return None
    self.kinematic_last_a_ego = float(out.aEgo)
    if not self.prev_enabled:
      self._reset(frame, self.kinematic_last_a_ego)
      self.block_brake_until_frame = frame + 50
      self.low_speed_guard_until_frame = frame + P.LOW_SPEED_ENGAGEMENT_GUARD_FRAMES
    self.prev_enabled = True

    self.new_plan = motion.stamp > self.last_plan_stamp
    self.new_radar = motion.radar_stamp > self.last_radar_stamp
    self.motion = motion
    if self.new_plan:
      self.last_plan_stamp, self.plan_frame = motion.stamp, frame
    if self.new_radar:
      self.last_radar_stamp, self.radar_frame = motion.radar_stamp, frame
    if frame - min(self.plan_frame, self.radar_frame) > MAX_PLAN_WATCHDOG_FRAMES:
      self._reset(frame, 0.)
      self.prev_enabled = False
      return None
    self.plan_source, self.plan_has_lead = motion.source, motion.has_lead
    self.plan_turn_speed, self.plan_speeds = motion.turn_speed, motion.speeds
    self.plan_accel, self.plan_accel_next = motion.accels[:2]
    self.plan_lead_accel = min(motion.accels[:P.LEAD_LOOKAHEAD_COUNT])
    self.plan_curve_accel = min(motion.accels[:P.CURVE_LOOKAHEAD_COUNT])
    # Only the already selected observation is retained for stop guard / SNG.
    self.lead0_status = motion.has_lead and motion.source != 'lead1'
    self.lead1_status = motion.has_lead and motion.source == 'lead1'
    self.lead0_drel = self.lead1_drel = motion.distance
    self.lead0_vrel = self.lead1_vrel = motion.relative
    apply_accel = clip(accel, -3.0, 1.5)
    plan = self._get_plan(frame, apply_accel)
    if motion.inhibit_drive:
      # Suppress the inherited low-speed drive and HOLD resume paths too.
      apply_accel = min(0., apply_accel)
      plan = replace(plan, accel=min(0., plan.accel))
    lead_state = self._update_lead(CS, frame, motion.has_lead, plan)
    session = self._update_session(enabled, CS, frame, pcm_cancel_cmd, set_distance)
    brake = self._update_hydraulic(CS, frame, session, apply_accel, plan, lead_state)
    self._encode_brake(CS, session.enabled, brake)
    command = self._update_propulsion(CS, frame, session, apply_accel, plan, lead_state, brake)
    if out.gasPressed:
      # Let inherited low-speed state observe the override, never propose
      # a command or carry a target through the driver's intervention.
      self.boundary_target = self.v66_last_sent_reference_mps = None
      self.v66_last_sent_was_braking = False
      return None
    return command
