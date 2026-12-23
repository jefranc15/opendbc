"""Resolve one atomic DNGA plan attached to the current carControl request."""
from dataclasses import dataclass
from math import isfinite
import time

from opendbc.car.dnga.values import LongitudinalParams as P

# The LG G8 planner/radar cadence is jittery: each longitudinalPlan is reused
# across several 100 Hz control frames while its captured radar context ages.
# Observed age at control time: radar p99 ~106 ms / max ~150 ms, model max
# ~109 ms, radarModel max ~165 ms. The original 100/100/150 ms bounds rejected
# ~3.8% of control frames, which reset the longitudinal state every few hundred
# milliseconds. Keep hard upper bounds, but allow the observed cadence.
MAX_CONTROL_AGE_NS = 50_000_000
MAX_RADAR_AGE_NS = 200_000_000
MAX_MODEL_AGE_NS = 150_000_000
MAX_RADAR_MODEL_AGE_NS = 200_000_000
MAX_MODEL_RADAR_MODEL_SKEW_NS = 150_000_000
MAX_PLAN_WATCHDOG_FRAMES = 20


@dataclass(frozen=True)
class Motion:
  stamp: int
  radar_stamp: int
  source: str
  speeds: tuple
  accels: tuple
  turn_speed: float
  has_lead: bool
  distance: float
  relative: float
  requested: float
  accel: float
  urgent: str
  fast: bool
  reason: str
  continuation: float
  model_stamp: int
  radar_model_stamp: int
  plan_accel: float
  pid_terms: tuple
  lead_index: int
  speed_source: str = "cruise"
  planner_source: str = "cruise"
  inhibit_drive: bool = False


def select_source(mpc_source, speed_source):
  """Only cruise may be refined by SP. A speed restriction never selects a lead."""
  if mpc_source in ("lead0", "lead1"):
    return mpc_source
  if mpc_source != "cruise":
    return None
  return {"cruise": "cruise", "sccvision": "turn", "sccmap": "limit", "speedlimitassist": "limit"}.get(speed_source)


class MotionResolver:
  def __init__(self):
    self.last_control_stamp = 0

  def resolve(self, car, requested, now_ns=0, plan=None):
    if plan is None:
      return None
    try:
      now_ns = int(now_ns or time.monotonic_ns())
      ctx = plan.context
      control_stamp, stamp = int(plan.controlMonoTime), int(plan.planMonoTime)
      radar_stamp, radar_model_stamp = int(ctx.radarMonoTime), int(ctx.radarModelMonoTime)
      model_stamp = int(plan.modelMonoTime)
      if not (0 < radar_model_stamp <= radar_stamp <= stamp <= control_stamp <= now_ns
              and 0 < model_stamp <= stamp and control_stamp >= self.last_control_stamp):
        return None
      if (now_ns - control_stamp > MAX_CONTROL_AGE_NS
          or now_ns - radar_stamp > MAX_RADAR_AGE_NS
          or now_ns - model_stamp > MAX_MODEL_AGE_NS
          or now_ns - radar_model_stamp > MAX_RADAR_MODEL_AGE_NS
          or abs(model_stamp - radar_model_stamp) > MAX_MODEL_RADAR_MODEL_SKEW_NS
          or plan.requested != requested):
        return None
      self.last_control_stamp = control_stamp

      mpc_source, sp_source = str(ctx.mpcSource), str(ctx.speedSource).lower()
      planner_source = str(plan.source)
      if (planner_source not in (mpc_source, "e2e")
          or sp_source not in ("cruise", "sccvision", "sccmap", "speedlimitassist")):
        return None
      source = select_source(mpc_source, sp_source)
      if source is None:
        return None
      turn = float(ctx.turnSpeed)
      if turn < 0 or not isfinite(plan.aTarget):
        return None

      speeds, accels = tuple(plan.speeds), tuple(plan.accels)
      if len(speeds) != 17 or len(accels) != 17 or min(speeds) < -0.001:
        return None

      v = float(car.vEgo)
      target = float(car.cruiseState.speed)
      stationary_noise = bool(car.standstill and 0 <= car.vEgoRaw < 0.01 and v >= -0.1)
      values = speeds + accels + (v, target, turn, float(requested), float(car.aEgo), float(car.vEgoRaw))
      if (not car.canValid or (v < 0 and not stationary_noise) or target <= 0 or not all(map(isfinite, values))):
        return None
      speeds = tuple(max(0.0, float(x)) for x in speeds)
      accels = tuple(float(x) for x in accels)

      present = bool(ctx.leadValid)
      if mpc_source in ("lead0", "lead1") and not present:
        return None
      distance, relative = (float(ctx.dRel), float(ctx.vRel)) if present else (0.0, 0.0)
      if present and not (isfinite(distance) and distance > 0 and isfinite(relative)):
        return None
      matched = present
      force_slow = bool(plan.forceDecel)
      terms = tuple(plan.pidTerms)
      pid_terms = terms if (len(terms) == 3 and all(map(isfinite, terms))
                            and abs(sum(terms) - float(requested)) <= 1e-4) else ()
      # A blended restriction can veto drive, never authorize new model-only
      # hydraulic entry. The 17-point trajectory still comes from MPC.
      inhibit_drive = bool(force_slow or plan.shouldStop or not plan.allowThrottle
                           or (planner_source == "e2e" and plan.aTarget <= 0.0))

      closing = max(0.0, -relative)
      ttc = distance / closing if closing > 0.1 else 999.0
      near = 0.7 * accels[0] + 0.3 * accels[1]
      brake = max(0.0, -near)
      preview = min(P.LEAD_LOOKAHEAD_TARGET_CAP,
                    max(0.0, -min(accels[:P.LEAD_LOOKAHEAD_COUNT]) * P.LEAD_LOOKAHEAD_WEIGHT))
      rapid = closing >= P.URGENT_CLOSING_SPEED and ttc <= P.URGENT_TTC
      critical = closing >= P.DECEL_GOVERNOR_CRITICAL_CLOSING and ttc <= P.DECEL_GOVERNOR_CRITICAL_TTC
      emergency = (closing >= P.EMERGENCY_CLOSING_SPEED and ttc <= P.EMERGENCY_TTC
                   and brake >= P.EMERGENCY_PLANNER_BRAKE)
      fast = (closing >= P.URGENT_CLOSING_SPEED and ttc <= P.LEAD_LOOKAHEAD_MAX_TTC
              and preview > P.DECEL_DEADBAND)
      cause = "none"
      if present and emergency:
        cause = "emergency"
      elif present and critical:
        cause = "critical"
      elif present and rapid:
        cause = "rapid_closing"
      elif ((matched and brake >= P.URGENT_PLANNER_DECEL)
            or (brake >= P.URGENT_HARD_DECEL and requested < -0.05)):
        cause = "strong_plan"

      curve = source in ("turn", "turnlimit")
      context = (matched or curve or source == "limit" or force_slow
                 or (source == "cruise" and v > target + P.CRUISE_DECEL_MARGIN))
      planned = brake
      if matched and closing >= P.LEAD_LOOKAHEAD_MIN_CLOSING and ttc <= P.LEAD_LOOKAHEAD_MAX_TTC:
        planned = max(planned, preview)
      if curve:
        planned = max(planned, min(P.CURVE_MAX_DECEL,
                      -min(accels[:P.CURVE_LOOKAHEAD_COUNT]) * P.CURVE_LOOKAHEAD_WEIGHT))

      trend = (speeds[0] - speeds[12]) / (10.0 * (12.0 / 32.0) ** 2)
      closing_plan = (matched and source in ("cruise", "lead0", "lead1")
                      and closing >= P.STOP_LEAD_MIN_CLOSING
                      and brake > P.DECEL_DEADBAND and speeds[0] > speeds[7] > speeds[12]
                      and trend >= P.PLANNER_RELEASE and car.aEgo > P.DECEL_GOVERNOR_START
                      and (ttc <= P.LEAD_LOOKAHEAD_MAX_TTC
                           or (speeds[-1] < v and
                               (source != "cruise" or closing >= P.LEAD_LOOKAHEAD_MIN_CLOSING))))

      feedforward = pid_terms[2] if len(pid_terms) == 3 else 0.0
      falling = (matched and source in ("lead0", "lead1", "cruise")
                 and closing >= P.LEAD_LOOKAHEAD_MIN_CLOSING
                 and car.aEgo > P.DECEL_GOVERNOR_START
                 and isfinite(feedforward) and feedforward < -P.DECEL_DEADBAND
                 and max(accels[7:13]) < -P.DECEL_DEADBAND
                 and speeds[7] > speeds[12] > speeds[-1] and speeds[-1] < v)
      anticipated = (falling and source in ("lead0", "lead1")
                     and feedforward <= -P.PLANNER_RELEASE and car.aEgo > feedforward)

      accel, reason = 0.0, "coast"
      if (cause != "none" or fast) and (context or present):
        accel = -max(brake, preview if present and (fast or rapid or critical or emergency) else planned)
        reason = cause if cause != "none" else "fast_preview"
      elif context and requested < -P.DECEL_DEADBAND and planned > P.DECEL_DEADBAND:
        accel = max(float(requested), -planned)
        reason = "tracking_brake"
      elif closing_plan:
        accel, reason = -min(P.LEAD_LOOKAHEAD_TARGET_CAP, max(brake, trend)), "closing_plan"
      elif falling and requested < -P.DECEL_DEADBAND:
        accel, reason = -min(-float(requested), -feedforward, preview), "tracking_approach"
      elif anticipated:
        accel, reason = -min(-feedforward, preview), "planned_approach"
      elif (requested > 0.0 and near >= P.ACCEL_ENTRY and v < target
            and not falling and not inhibit_drive):
        accel, reason = float(requested), "tracking_drive"

      continuation = brake if context and brake >= P.PLANNER_RELEASE else 0.0
      return Motion(stamp, radar_stamp, source, speeds, accels, turn, bool(matched), distance,
                    relative, float(requested), float(accel), cause, bool(fast), reason,
                    continuation, model_stamp, radar_model_stamp, float(near),
                    tuple(pid_terms), (1 if source == "lead1" else 0) if present else -1, sp_source, planner_source, inhibit_drive)
    except (ArithmeticError, AttributeError, IndexError, KeyError, TypeError, ValueError):
      return None
