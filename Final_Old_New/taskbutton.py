"""Debounced course start and two-second stop-latch reset."""

from time import ticks_ms, ticks_diff
from pyb import disable_irq, enable_irq


class TaskButton:
    POLL = 0
    DEBOUNCE = 1

    def __init__(self, pin, start_event, active_level, stop_latch,
                 bump_reader, debounce_ms=20, reset_hold_ms=2000):
        self.pin = pin
        self.start_event = start_event
        self.active_level = active_level
        self.stop_latch = stop_latch
        self.bump_reader = bump_reader
        self.debounce_ms = debounce_ms
        self.reset_hold_ms = reset_hold_ms
        self.stable_level = self.pin.value()
        self.candidate_level = self.stable_level
        self.candidate_start = ticks_ms()
        self.armed = self.stable_level != self.active_level
        self.hold_start = None
        self.state = self.POLL

    def run(self):
        while True:
            now = ticks_ms()
            level = self.pin.value()
            if level != self.candidate_level:
                self.candidate_level = level
                self.candidate_start = now

            settled = ticks_diff(now, self.candidate_start) >= self.debounce_ms
            self.state = self.POLL if settled else self.DEBOUNCE
            if settled and self.stable_level != self.candidate_level:
                self.stable_level = self.candidate_level
                if self.stable_level != self.active_level:
                    self.armed = True
                    self.hold_start = None
                elif self.armed and not self.stop_latch.value:
                    self.start_event.value = True
                    self.armed = False

            if self.stop_latch.value:
                self.start_event.value = False
                if (self.armed and settled
                        and self.stable_level == self.active_level
                        and level == self.active_level
                        and self.bump_reader.contacts_released()):
                    if self.hold_start is None:
                        self.hold_start = now
                    elif ticks_diff(now, self.hold_start) >= self.reset_hold_ms:
                        # Check physical contacts and clear atomically with the ISR.
                        irq_state = disable_irq()
                        try:
                            if self.bump_reader.contacts_released():
                                self.stop_latch.value = False
                                self.armed = False
                        finally:
                            enable_irq(irq_state)
                        self.hold_start = None
                else:
                    self.hold_start = None
            else:
                self.hold_start = None

            yield self.state
