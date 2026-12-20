"""DNGA raw CAN observation ages. Command scheduling has a separate clock."""

TICK_NS = 10_000_000
INVALID_AGE = 1_000_000
OBSERVED = frozenset(((0, 0x1A0), (0, 0x0A1), (1, 0x277), (1, 0x037),
                      (1, 0x08C), (1, 0x125), (1, 0x12A), (1, 0x275), (1, 0x2C9),
                      (2, 0x271), (2, 0x273)))


class RxClock:
  def __init__(self):
    self.frame = -1
    self.latest_ns = 0
    self.now_ns = 0
    self.stamps: dict[int, int] = {}

  def observe(self, frame, packets):
    self.frame = frame
    for ns, messages in packets:
      if ns <= 0 or ns < self.latest_ns:
        self.stamps.clear()
        continue
      self.latest_ns = ns
      for address, _, bus in messages:
        if (bus, address) in OBSERVED:
          self.stamps[address] = ns
    self.now_ns = self.latest_ns

  def age(self, address, received_frame):
    # A drained batch counts once, but each packet keeps its own logMonoTime.
    frames = self.frame - received_frame
    stamp = self.stamps.get(address)
    if stamp is None or frames < 0 or self.now_ns < stamp:
      return INVALID_AGE
    elapsed = self.now_ns - stamp
    return max(frames, (elapsed + TICK_NS - 1) // TICK_NS)


def rx_age(cs, address, received_frame, frame):
  clock = getattr(cs, "rx_clock", None)
  if clock is None:  # Older isolated replay fixtures have only frame stamps.
    return frame - received_frame
  return clock.age(address, received_frame)
