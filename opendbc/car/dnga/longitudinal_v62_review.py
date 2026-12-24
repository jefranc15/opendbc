"""Offline, dimensionless reference model. No vehicle commands or CAN I/O."""
from math import isfinite
from typing import NamedTuple, Optional


class ReviewResult(NamedTuple):
  reference: Optional[float]
  reason: str


def review_reference(phase, planner_reference, previous_reference=None,
                     release_complete=False, feedback_valid=False,
                     enabled=True, override=False):
  """Evaluate a synthetic trajectory in normalized [0, 1] units only.

  The supplied reference is not vehicle speed, torque, or a CAN target.
  Release recovery is an abstract test condition, not a physical ECU gate.
  """
  if not enabled or override:
    return ReviewResult(None, 'disabled')
  if phase not in ('READY', 'BRAKING', 'RELEASE'):
    raise ValueError('unknown synthetic phase')
  for value in (planner_reference, previous_reference):
    if value is not None and (not isfinite(value) or not 0.0 <= value <= 1.0):
      raise ValueError('expected normalized synthetic reference')
  if planner_reference is None:
    return ReviewResult(None, 'missing_reference')
  if phase == 'READY':
    return ReviewResult(planner_reference, 'prepare_reference')
  if phase == 'BRAKING':
    return ReviewResult(planner_reference, 'track_reference_independently')
  if release_complete and feedback_valid:
    return ReviewResult(planner_reference, 'evaluate_recovery')
  if previous_reference is None:
    return ReviewResult(None, 'missing_release_reference')
  return ReviewResult(previous_reference, 'await_release_evidence')
