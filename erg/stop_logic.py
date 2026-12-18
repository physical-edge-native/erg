"""The leg firmware's stop logic, one leg at a time (Issue #128; docs/design/2026-12-02-safety-states.md, "Stop
conditions" and "Every leg stops on its own").

Each leg decides on its own, from what it receives in one control period, whether to go to damping. A leg in damping
sets a stop flag in its message to its neighbours, and a leg that receives the flag damps too, so a stop seen by one
leg spreads around the ring of four. The logic is kept free of the simulator so that the firmware can do the same
operations; `spread` runs four of them over Dyne's seeded virtual network (erg/links.py).

The conditions that involve messages are here: the operator's stop, the body button's loop, the operator's "alive"
message, and the neighbours' messages; and the battery's voltage, read from the leg's own servos (#171). The other
servo and IMU conditions act on the same `damping` state.
"""

from dataclasses import dataclass, field

import numpy as np

ALIVE_TIMEOUT = 15  # control periods (0.3 s) without the operator's "alive" message
NEIGHBOUR_TIMEOUT = 5  # control periods (0.1 s) without a message from one neighbour
BUTTON_PERIODS = 2  # control periods in a row with the body button's loop open (contact bounce)
# The battery under load (#171): below this at the servos for LOW_VOLTAGE_PERIODS in a row, the leg damps. 3.5 V per
# cell; the base controller's walk at 0.25 m/s falls below it in simulation (erg-private docs/2026-12-05-order-list.md).
LOW_VOLTAGE = 10.5  # V
LOW_VOLTAGE_PERIODS = 10  # control periods (0.2 s): the short dips of the trot's current peaks do not count


@dataclass
class Received:
    """What one leg received in one control period."""

    operator_stop: bool = False
    alive: bool = True  # the operator's "alive" message arrived in this period
    button_open: bool = False  # the body button's loop, read on a pin
    voltage: float | None = None  # the lowest supply voltage the leg's servos reported in this period (V); None: no read
    # neighbour leg -> (its stop flag, its values), for the messages delivered in this period
    neighbours: dict = field(default_factory=dict)


@dataclass
class LegStop:
    """The stop state of one leg. `neighbours`: the legs it receives from."""

    neighbours: tuple
    damping: bool = False
    reason: str = ""
    since_alive: int = 0
    button_count: int = 0
    low_count: int = 0
    missing: dict = field(default_factory=dict)

    def __post_init__(self):
        self.missing = {n: 0 for n in self.neighbours}

    def _stop(self, reason: str) -> None:
        if not self.damping:
            self.damping, self.reason = True, reason

    def step(self, r: Received) -> bool:
        """Update with one control period's inputs; returns the stop flag to send (True while damping)."""
        if r.operator_stop:
            self._stop("operator")
        self.button_count = self.button_count + 1 if r.button_open else 0
        if self.button_count >= BUTTON_PERIODS:
            self._stop("button")
        low = r.voltage is not None and r.voltage < LOW_VOLTAGE
        self.low_count = self.low_count + 1 if low else 0
        if self.low_count >= LOW_VOLTAGE_PERIODS:
            self._stop("low voltage")
        self.since_alive = 0 if r.alive else self.since_alive + 1
        if self.since_alive >= ALIVE_TIMEOUT:
            self._stop("alive timeout")
        for n in self.neighbours:
            if n in r.neighbours:
                self.missing[n] = 0
                flag, values = r.neighbours[n]
                if flag:
                    self._stop(f"stop flag from leg {n}")
                if not np.all(np.isfinite(np.asarray(values, dtype=np.float64))):
                    self._stop(f"invalid message from leg {n}")
            else:
                self.missing[n] += 1
                if self.missing[n] >= NEIGHBOUR_TIMEOUT:
                    self._stop(f"no message from leg {n}")
        return self.damping

    def reset(self, r: Received) -> bool:
        """The operator's "reset": leave damping only if the button is closed, "alive" arrives, the operator's stop
        is not held, the voltage is not low and no neighbour is missing or flagging. Returns whether damping was left."""
        ok = (not r.button_open and r.alive and not r.operator_stop
              and (r.voltage is None or r.voltage >= LOW_VOLTAGE)
              and all(n in r.neighbours and not r.neighbours[n][0] for n in self.neighbours))
        if ok:
            self.damping, self.reason, self.since_alive, self.button_count, self.low_count = False, "", 0, 0, 0
            self.missing = {n: 0 for n in self.neighbours}
        return ok


def spread(network, steps: int, inputs=None, values=None) -> list[list[bool]]:
    """Run the four legs' stop logic for `steps` control periods over `network` (an erg.links.Network). Each period,
    each leg updates from what was delivered to it, then sends its flag; a message sent in period k is read in period
    max(delivery, k + 1). `inputs(k, leg)` gives that leg's operator, alive and button inputs as a Received (default:
    none of them); `values(k, leg)` the values it sends (default zeros). Returns the damping state per period and leg."""
    legs = [LegStop(tuple(n for n in range(4) if leg in network.targets(n))) for leg in range(4)]
    inbox: dict[int, dict] = {}
    out = []
    for k in range(steps):
        delivered = inbox.pop(k, {})
        flags = []
        for leg in range(4):
            r = inputs(k, leg) if inputs else Received()
            r.neighbours = dict(delivered.get(leg, {}))
            flags.append(legs[leg].step(r))
        out.append(flags)
        for src, dst, at in network.step(k):
            if at is None:
                continue
            v = values(k, src) if values else np.zeros(13)
            inbox.setdefault(max(at, k + 1), {}).setdefault(dst, {})[src] = (flags[src], v)
    return out
