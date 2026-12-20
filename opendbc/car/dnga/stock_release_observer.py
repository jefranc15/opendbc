"""Read-only runtime stock/OP comparison. Never returns actuator commands."""
from math import isfinite


def recent(sample, frame, max_age=15, *, clock=None, address=None):
  if sample is None:
    return None
  received, decoded = sample
  age = clock.age(address, received) if clock is not None else frame - received
  if decoded is None or not 0 <= age <= max_age:
    return None
  return decoded


def compare(frame, camera_brake, camera_acc, command, feedback, v_ego, rpm, *, clock=None):
  brake = recent(camera_brake, frame, clock=clock, address=0x271)
  acc = recent(camera_acc, frame, clock=clock, address=0x273)
  op = (bool(command.enabled), bool(command.is_accel), bool(command.is_decel),
        int(command.brake_state), float(command.pump), int(command.magnitude),
        float(command.speed))
  # Both mode bits may be valid during HOLD: record them without inferring a fault.
  mode_diff = None if acc is None else (tuple(map(bool, (acc[0], acc[2], acc[3]))) != op[:3])
  return {'frame': frame, 'camera_brake': brake, 'camera_acc': acc,
          'op': op, 'mode_diff': mode_diff, 'feedback_fresh': bool(feedback[0]),
          'brake_proxy_active': bool(feedback[1]) if feedback[0] else None,
          'v_ego': v_ego if isfinite(v_ego) else None,
          'rpm': rpm if rpm is not None and isfinite(rpm) else None}
