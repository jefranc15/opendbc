"""Offline reference evaluation in m/s; never creates a CAN or actuator command."""
from math import isfinite
from typing import NamedTuple, Optional


class ReplayResult(NamedTuple):
  reference_mps: Optional[float]
  recorded_error_mps: Optional[float]
  reason: str


def evaluate_reference(phase, speeds_mps, sample_index, recorded_target_mps,
                       previous_reference_mps=None, *, enabled=True,
                       override=False, plan_fresh=True, release_complete=False,
                       feedback_valid=False):
  """Evaluate a recorded planner point, not a validated speed command.

  sample_index is an explicit replay input, not a calibrated lookahead.
  Completion and feedback flags are supplied by the test fixture; this module
  does not determine physical release or authorize propulsion.
  """
  if not enabled or override:
    return ReplayResult(None, None, 'disabled')
  if phase not in ('READY', 'BRAKING', 'RELEASE'):
    raise ValueError('unknown replay phase')
  if not plan_fresh or speeds_mps is None or not len(speeds_mps):
    return ReplayResult(None, None, 'missing_or_stale_plan')
  if not isinstance(sample_index, int) or not 0 <= sample_index < len(speeds_mps):
    raise ValueError('invalid recorded planner index')
  for value in tuple(speeds_mps) + (recorded_target_mps,):
    if not isfinite(value) or value < 0:
      raise ValueError('expected finite nonnegative speed in m/s')
  if previous_reference_mps is not None and (not isfinite(previous_reference_mps) or previous_reference_mps < 0):
    raise ValueError('invalid previous reference')
  if phase == 'RELEASE' and not (release_complete and feedback_valid):
    reference = previous_reference_mps
    reason = 'release_evidence_pending'
  else:
    reference = float(speeds_mps[sample_index])
    reason = {'READY': 'recorded_plan_entry', 'BRAKING': 'recorded_plan_independent_of_magnitude',
              'RELEASE': 'recorded_plan_after_release'}[phase]
  error = None if reference is None else recorded_target_mps - reference
  return ReplayResult(reference, error, reason)
