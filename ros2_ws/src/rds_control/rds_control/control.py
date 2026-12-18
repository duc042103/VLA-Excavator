"""Logical command mapping. No PWM, valve or motor output."""
from dataclasses import dataclass
from math import isfinite

CHANNELS = ('slew', 'boom', 'arm', 'tool', 'left_track', 'right_track')
ZERO = (0.0,) * 6


@dataclass(frozen=True)
class Intent:
    values: tuple = ZERO
    enabled: bool = False
    strike: bool = False
    stamp_ns: int = 0


class Gate:
    def __init__(self, attachment, source, axes, signs, deadman, strike_button,
                 deadband, timeout_ms):
        if attachment not in ('bucket', 'breaker') or source not in ('joy', 'delta'):
            raise ValueError('Unknown tool or command source')
        if len(axes) != 6 or len(set(axes)) != 6 or min(axes) < 0:
            raise ValueError('Expected six distinct axis indices')
        if len(signs) != 6 or not set(signs).issubset({-1, 1}):
            raise ValueError('Expected six axis signs')
        if min(deadman, strike_button) < 0 or deadman == strike_button:
            raise ValueError('Deadman and strike must be distinct buttons')
        if not 0 <= deadband < 1 or not 0 < timeout_ms <= 1000:
            raise ValueError('Invalid deadband or sample timeout')
        self.attachment, self.source = attachment, source
        self.axes, self.signs = axes, signs
        self.deadman, self.strike_button = deadman, strike_button
        self.deadband, self.timeout = deadband, timeout_ms * 1_000_000
        self.current, self.received, self.last_stamp = Intent(), 0, 0

    def accept(self, msg, now, steady):
        self.current = Intent()
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        if stamp <= self.last_stamp or not 0 <= now - stamp < self.timeout:
            return
        self.last_stamp = stamp
        if self.source == 'delta':
            # Offline TERA replay only. The original message has no hammer channel.
            raw = (msg.mslewcmd, msg.mboomcmd, msg.marmcmd, msg.mbucketcmd,
                   msg.mlefttravelcmd, msg.mrighttravelcmd)
            if msg.menableautonav != 1.0:
                return
            strike = False
        else:
            try:
                if msg.buttons[self.deadman] != 1:
                    return
                strike = (self.attachment == 'breaker'
                          and msg.buttons[self.strike_button] == 1)
                raw = tuple(msg.axes[i] for i in self.axes)
            except IndexError:
                return
        if not all(isfinite(v) and abs(v) <= 1.0 for v in raw):
            return
        def scale(v):
            if abs(v) <= self.deadband:
                return 0.0
            return (v - (self.deadband if v > 0 else -self.deadband)) / (1 - self.deadband)
        values = tuple(scale(v) * sign for v, sign in zip(raw, self.signs))
        self.current, self.received = Intent(values, True, strike, stamp), steady

    def sample(self, now, steady):
        if not (0 <= steady - self.received < self.timeout
                and 0 <= now - self.current.stamp_ns < self.timeout):
            self.current = Intent()
        return self.current
