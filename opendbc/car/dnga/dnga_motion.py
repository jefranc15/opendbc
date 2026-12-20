"""DNGA V11 motion resolver for current sunnypilot.

This adapter keeps V11 policy inside the vehicle port. It consumes current
sunnypilot planner/radar/model messages and translates longitudinalPlanSP
smart-cruise sources into V11 source names. It never transmits CAN.
"""
from dataclasses import dataclass
from math import isfinite
import time

from opendbc.car.dnga.values import LongitudinalParams as P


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


def select_source(mpc_source, speed_source):
  """Only cruise may be refined by SP. A speed restriction never selects a lead."""
  if mpc_source in ("lead0", "lead1"):
    return mpc_source
  if mpc_source != "cruise":
    return None
  return {"cruise": "cruise", "sccvision": "turn", "sccmap": "limit", "speedlimitassist": "limit"}.get(speed_source)


def _source_name(value):
  try:
    value = str(value).strip().lower()
  except Exception:
    return ""
  return value.rsplit(".", 1)[-1]


class MotionResolver:
  def __init__(self):
    try:
      from cereal import messaging
      self.sm = messaging.SubMaster([
        "longitudinalPlan", "longitudinalPlanSP", "radarState", "modelV2", "controlsState",
      ])
    except Exception:
      self.sm = None

  def resolve(self, car, requested, now_ns=0):
    if self.sm is None:
      return None
    try:
      self.sm.update(0)
      sm = self.sm
      core = ["longitudinalPlan", "radarState", "modelV2"]
      if not sm.all_checks(service_list=core):
        return None

      now_ns = int(now_ns or time.monotonic_ns())
      plan, radar = sm["longitudinalPlan"], sm["radarState"]
      stamp = int(sm.logMonoTime["longitudinalPlan"])
      radar_stamp = int(sm.logMonoTime["radarState"])
      model_stamp = int(sm.logMonoTime["modelV2"])
      if any(t <= 0 or not 0 <= now_ns - t <= 100_000_000 for t in (stamp, radar_stamp, model_stamp)):
        return None
      if abs(stamp - radar_stamp) > 100_000_000:
        return None
      if not 0 < int(plan.modelMonoTime) <= stamp or now_ns - int(plan.modelMonoTime) > 150_000_000:
        return None
      if not 0 < int(radar.mdMonoTime) <= radar_stamp or now_ns - int(radar.mdMonoTime) > 150_000_000:
        return None
      if abs(int(plan.modelMonoTime) - int(radar.mdMonoTime)) > 100_000_000:
        return None

      mpc_source = _source_name(plan.longitudinalPlanSource)
      sp_source = "cruise"
      turn = 0.0

      # New sunnypilot moved vision/map/SLA selection into longitudinalPlanSP.
      sp_stamp = int(sm.logMonoTime.get("longitudinalPlanSP", 0))
      sp_ok = (
        bool(sm.seen.get("longitudinalPlanSP", False))
        and bool(sm.valid.get("longitudinalPlanSP", False))
        and sp_stamp > 0 and 0 <= now_ns - sp_stamp <= 150_000_000
      )
      if sp_ok:
        sp = sm["longitudinalPlanSP"]
        sp_source = _source_name(sp.longitudinalPlanSource)
        if sp_source == "sccvision":
          turn = float(sp.smartCruiseControl.vision.vTarget)

      source = select_source(mpc_source, sp_source)
      if source is None:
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

      lead = radar.leadTwo if source == "lead1" else radar.leadOne
      present = bool(lead.status)
      if source in ("lead0", "lead1") and not present:
        return None
      if present and not (isfinite(lead.dRel) and lead.dRel > 0 and isfinite(lead.vRel)):
        return None
      distance, relative = (float(lead.dRel), float(lead.vRel)) if present else (0.0, 0.0)
      matched = present and (bool(plan.hasLead) or source in ("lead0", "lead1"))

      # Current controlsState exposes the exact LongControl P/I/feedforward
      # components. Admit them only when they refer to this plan and reproduce
      # this same actuator request; otherwise V11's extra feedforward path stays off.
      pid_terms = ()
      force_slow = False
      controls_stamp = int(sm.logMonoTime.get("controlsState", 0))
      controls_ok = (
        bool(sm.seen.get("controlsState", False))
        and bool(sm.valid.get("controlsState", False))
        and controls_stamp > 0 and 0 <= now_ns - controls_stamp <= 50_000_000
      )
      if controls_ok:
        controls = sm["controlsState"]
        force_slow = bool(controls.forceDecel)
        terms = (float(controls.upAccelCmd), float(controls.uiAccelCmd), float(controls.ufAccelCmd))
        if (all(map(isfinite, terms))
            and int(controls.longitudinalPlanMonoTime) == stamp
            and abs(sum(terms) - float(requested)) <= 1e-4):
          pid_terms = terms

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
            and not falling and not force_slow and not (plan.hasLead and not present)
            and not (source in ("lead0", "lead1") and not matched)):
        accel, reason = float(requested), "tracking_drive"

      continuation = brake if context and brake >= P.PLANNER_RELEASE else 0.0
      return Motion(stamp, radar_stamp, source, speeds, accels, turn, bool(matched), distance,
                    relative, float(requested), float(accel), cause, bool(fast), reason,
                    continuation, int(plan.modelMonoTime), int(radar.mdMonoTime), float(near),
                    tuple(pid_terms), (1 if source == "lead1" else 0) if present else -1, sp_source)
    except (ArithmeticError, AttributeError, IndexError, KeyError, TypeError, ValueError):
      return None
