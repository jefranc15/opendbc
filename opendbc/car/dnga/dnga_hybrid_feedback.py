"""DNGA hybrid/brake feedback decoding.

The engineering meaning of the raw torque-related fields is not yet
Techstream-validated, so 0x275 torque request, 0x2C9, 0x12A, and 0x125 are
used to constrain handoff. The offline candidate evaluates a separate
bounded restart for coherent positive readings. The separately observed brake-specific fields
(0x275 brake request and 0x08C friction) may be used only as a physical-braking
veto during brake-to-propulsion handoff. They never size hydraulic braking or
shape the 0x273 target.
"""

from opendbc.car.dnga.rx_clock import rx_age

HYBRID_FEEDBACK_MAX_AGE_FRAMES = 25  # 0.25 s at the 100 Hz car loop
HYBRID_TORQUE_RELEASE_MIN_RAW = -100  # legacy telemetry range
HYBRID_TORQUE_RELEASE_MIN_11BIT = -8
HYBRID_TORQUE_RELEASE_MAX_RAW = 1000
HYBRID_TORQUE_RELEASE_MAX_11BIT = 82
HYBRID_BRAKE_REQUEST_CLEAR_MIN = -100  # 0x275 word 0; active is ~-500..
HYBRID_FRICTION_CLEAR_MAX = 0  # 0x08C byte 2 stock handoff value
# V6.3 uses the four unvalidated torque-related fields only as a conservative
# post-brake propulsion veto.  C7 observed 0x275/0x125 clear first after Cancel,
# followed by 0x12A/0x2C9 about 0.3 s later.  Zero is therefore the only
# evidence-backed neutral boundary shared by all four fields.  These limits do
# not size braking, request torque, or claim that any field is wheel torque.
HYBRID_PROPULSION_CLEAR_MAX_RAW = 0
HYBRID_PROPULSION_CLEAR_MAX_11BIT = 0
HYBRID_ACTUAL_12A_MAX_ERROR = 400  # feedback plausibility
HYBRID_12A_125_MAX_ERROR = 100


def signed_value(raw, bits):
  sign = 1 << (bits - 1)
  return raw - (1 << bits) if raw & sign else raw


def toyota_checksum_valid(addr, dat):
  """Validate Toyota's last-byte additive checksum for any 11-bit ID."""
  dat = bytes(dat)
  if len(dat) < 2:
    return False
  expected = ((addr & 0xFF) + ((addr >> 8) & 0xFF) + len(dat) + sum(dat[:-1])) & 0xFF
  return dat[-1] == expected


def decode_hybrid_feedback_frame(addr, dat):
  """Return a validated field dictionary, or None for malformed data."""
  dat = bytes(dat)
  expected_lengths = {
    0x08C: 8,
    0x125: 7,
    0x12A: 7,
    0x275: 8,
    0x2C9: 8,
  }
  if addr not in expected_lengths or len(dat) != expected_lengths[addr]:
    return None
  if not toyota_checksum_valid(addr, dat):
    return None

  if addr == 0x275:
    return {
      "hybrid_brake_request_raw_275": signed_value(int.from_bytes(dat[0:2], "big"), 16),
      "hybrid_torque_request_raw_275": signed_value(int.from_bytes(dat[2:4], "big"), 16),
    }
  if addr == 0x2C9:
    return {
      "hybrid_torque_actual_raw_2c9": signed_value(int.from_bytes(dat[5:7], "big"), 16),
    }
  if addr == 0x12A:
    return {
      "hybrid_torque_raw_12a": signed_value(int.from_bytes(dat[2:4], "big") & 0x7FF, 11),
    }
  if addr == 0x125:
    return {
      "hybrid_torque_raw_125": signed_value(int.from_bytes(dat[3:5], "big") & 0x7FF, 11),
    }
  return {"hybrid_friction_raw_08c": dat[2]}


def initialize_hybrid_feedback_state(car_state):
  """Initialize the dynamic CarState attributes consumed by the observer."""
  car_state.hybrid_brake_request_raw_275 = 0
  car_state.hybrid_torque_request_raw_275 = 0
  car_state.hybrid_torque_actual_raw_2c9 = 0
  car_state.hybrid_torque_raw_12a = 0
  car_state.hybrid_torque_raw_125 = 0
  car_state.hybrid_friction_raw_08c = 0
  car_state.hybrid_feedback_rx_frame_275 = -1000000
  car_state.hybrid_feedback_rx_frame_2c9 = -1000000
  car_state.hybrid_feedback_rx_frame_12a = -1000000
  car_state.hybrid_feedback_rx_frame_125 = -1000000
  car_state.hybrid_feedback_rx_frame_08c = -1000000


def apply_hybrid_feedback_frame(car_state, frame, addr, dat):
  """Decode one bus-1 frame into CarState and stamp its 100 Hz frame age."""
  decoded = decode_hybrid_feedback_frame(addr, dat)
  if decoded is None:
    # An invalid new observation immediately revokes the previous one.
    if addr in (0x275, 0x2C9, 0x12A, 0x125, 0x08C):
      setattr(car_state, "hybrid_feedback_rx_frame_{:03x}".format(addr), -1000000)
    return False
  for field, value in decoded.items():
    setattr(car_state, field, value)
  setattr(car_state, "hybrid_feedback_rx_frame_{:03x}".format(addr), int(frame))
  return True


def hybrid_feedback_snapshot(car_state, frame):
  """Return the validated raw observations plus freshness/plausibility metadata."""
  frame = int(frame)
  ages = {}
  fresh = True
  for suffix in ("275", "2c9", "12a", "125", "08c"):
    rx_frame = int(getattr(car_state, "hybrid_feedback_rx_frame_{}".format(suffix), -1000000))
    age = rx_age(car_state, int(suffix, 16), rx_frame, frame)
    ages[suffix] = age
    fresh = fresh and 0 <= age <= HYBRID_FEEDBACK_MAX_AGE_FRAMES

  brake_request = int(getattr(car_state, "hybrid_brake_request_raw_275", 0))
  torque_request = int(getattr(car_state, "hybrid_torque_request_raw_275", 0))
  torque_actual = int(getattr(car_state, "hybrid_torque_actual_raw_2c9", 0))
  torque_12a = int(getattr(car_state, "hybrid_torque_raw_12a", 0))
  torque_125 = int(getattr(car_state, "hybrid_torque_raw_125", 0))
  friction = int(getattr(car_state, "hybrid_friction_raw_08c", 0))

  # These relationships remain useful for logging/plausibility analysis only.
  actual_12a_error = abs((torque_actual * 6 - torque_12a * 73) / 6.0)
  duplicate_error = abs(torque_12a - torque_125)
  consistent = actual_12a_error <= HYBRID_ACTUAL_12A_MAX_ERROR and duplicate_error <= HYBRID_12A_125_MAX_ERROR
  brakes_clear = brake_request >= HYBRID_BRAKE_REQUEST_CLEAR_MIN and friction <= HYBRID_FRICTION_CLEAR_MAX
  torque_ramp_ready = (
    HYBRID_TORQUE_RELEASE_MIN_RAW <= torque_request <= HYBRID_TORQUE_RELEASE_MAX_RAW
    and HYBRID_TORQUE_RELEASE_MIN_RAW <= torque_actual <= HYBRID_TORQUE_RELEASE_MAX_RAW
    and HYBRID_TORQUE_RELEASE_MIN_11BIT <= torque_12a <= HYBRID_TORQUE_RELEASE_MAX_11BIT
    and HYBRID_TORQUE_RELEASE_MIN_11BIT <= torque_125 <= HYBRID_TORQUE_RELEASE_MAX_11BIT
  )
  propulsion_clear = (
    torque_request <= HYBRID_PROPULSION_CLEAR_MAX_RAW
    and torque_actual <= HYBRID_PROPULSION_CLEAR_MAX_RAW
    and torque_12a <= HYBRID_PROPULSION_CLEAR_MAX_11BIT
    and torque_125 <= HYBRID_PROPULSION_CLEAR_MAX_11BIT
  )

  return {
    "ages": ages,
    "fresh": bool(fresh),
    "consistent": bool(consistent),
    "brakes_clear": bool(brakes_clear),
    "torque_ramp_ready": bool(torque_ramp_ready),
    "propulsion_clear": bool(propulsion_clear),
    "brake_request": brake_request,
    "torque_request": torque_request,
    "torque_actual": torque_actual,
    "torque_12a": torque_12a,
    "torque_125": torque_125,
    "friction": friction,
    "actual_12a_error": actual_12a_error,
    "duplicate_error": duplicate_error,
  }


def hybrid_brake_feedback_state(snapshot):
  """Return (fresh, active) using only the two brake-specific observations.

  0x275 word 0 covers the hybrid brake/regen request while 0x08C covers
  friction-brake activity. Raw torque fields intentionally do not participate.
  """
  ages = snapshot.get("ages", {})
  age_275 = int(ages.get("275", 1000000))
  age_08c = int(ages.get("08c", 1000000))
  fresh = (
    0 <= age_275 <= HYBRID_FEEDBACK_MAX_AGE_FRAMES
    and 0 <= age_08c <= HYBRID_FEEDBACK_MAX_AGE_FRAMES
  )
  active = bool(
    fresh
    and (
      int(snapshot.get("brake_request", 0)) < HYBRID_BRAKE_REQUEST_CLEAR_MIN
      or int(snapshot.get("friction", 0)) > HYBRID_FRICTION_CLEAR_MAX
    )
  )
  return bool(fresh), active


def hybrid_propulsion_feedback_state(snapshot):
  """Return (fresh, clear, positive) for the four veto-only observations.

  The raw fields are not engineering-unit torque measurements.  This helper is
  intentionally one-sided: it can delay a brake-to-propulsion handoff, but it
  cannot create braking or propulsion authority.
  """
  ages = snapshot.get("ages", {})
  fresh = all(
    0 <= int(ages.get(suffix, 1000000)) <= HYBRID_FEEDBACK_MAX_AGE_FRAMES
    for suffix in ("275", "2c9", "12a", "125")
  )
  values = (
    int(snapshot.get("torque_request", 0)),
    int(snapshot.get("torque_actual", 0)),
    int(snapshot.get("torque_12a", 0)),
    int(snapshot.get("torque_125", 0)),
  )
  clear = bool(fresh and snapshot.get("propulsion_clear", False))
  positive = bool(fresh and any(value > 0 for value in values))
  return bool(fresh), clear, positive



def residual_values(snapshot):
  return tuple(snapshot[k] for k in ('torque_request', 'torque_actual', 'torque_12a', 'torque_125'))


def stable_residual(snapshot, anchor):
  """Experimental classification in raw counts, never a calibrated torque.

  Require four positive, mutually consistent channels. Limit disagreement
  and total drift from the first qualifying observation to one tenth of the
  existing telemetry band. A moving baseline could disguise a steady rise.
  """
  if not snapshot['fresh'] or not snapshot['consistent'] or not snapshot['torque_ramp_ready']:
    return False
  q, actual, a12, a125 = values = residual_values(snapshot)
  raw = HYBRID_TORQUE_RELEASE_MAX_RAW // 10
  small = HYBRID_TORQUE_RELEASE_MAX_11BIT // 10
  if (min(values) <= 0 or abs(q - actual) > raw or abs(a12 - a125) > small
      or snapshot['actual_12a_error'] > raw):
    return False
  # Also reject rapid growth from a small initial value. The paired
  # signals are quantized at roughly 12:1 in these recordings.
  return anchor is None or all(abs(v - base) <= min(limit, max(quantum, base / 4.))
                               for v, base, limit, quantum in
                               zip(values, anchor, (raw, raw, small, small), (12, 12, 1, 1)))
