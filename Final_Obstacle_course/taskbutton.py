"""button w/ debounce and share"""

from time import ticks_ms, ticks_diff


class TaskButton:
    POLL = 0
    DEBOUNCE = 1

    def __init__(self, pin, start_event, active_level, estop_latch, bump_reader, stop_latch, debounce_ms=20, reset_hold_ms=2000, course_status=None):
        self.pin = pin
        self.start_event = start_event  # Share(False, bool)
        self.active_level = active_level
        self.debounce_ms = debounce_ms
        self.estop_latch = estop_latch
        self.bump_reader = bump_reader
        self.course_status = course_status
        self.stop_latch = stop_latch
        self.reset_hold_ms = reset_hold_ms
        self.hold_start = None
        self.reset_done = False
        self.state = self.POLL

        # dont use button at startup uneless released and pulled again
        self.stable_level = self.pin.value() if hasattr(self.pin, "value") else self.pin()
        self.armed = self.stable_level != self.active_level
        self.candidate_level = self.stable_level
        self.candidate_start = ticks_ms()

    def run(self):
        """Schedule frequently (for example, every 5 ms); never block."""
        while True:
            level = self.pin.value() if hasattr(self.pin, "value") else self.pin() #0 or 1
            now = ticks_ms()
            if self.state == self.POLL:
                if level != self.stable_level:
                    self.candidate_level = level #save candidate reading
                    self.candidate_start = now #save candidate appearance time
                    self.state = self.DEBOUNCE
            elif self.state == self.DEBOUNCE:
                if level != self.candidate_level: #if the level changed durring debounce
                    #update candiate
                    self.candidate_level = level
                    self.candidate_start = now #restart the timer
                elif ticks_diff(now, self.candidate_start) >= self.debounce_ms: #has it stayed steady long enough
                    if self.candidate_level != self.stable_level:#return input to origonal level if stil bouncing 
                        self.stable_level = self.candidate_level
                        if self.stable_level != self.active_level:
                            self.armed = True
                            self.hold_start = None
                            self.reset_done = False
                        elif self.armed:
                            if self.estop_latch.value:
                                self.hold_start = now
                            else:
                                if self.course_status is not None and self.course_status.value not in ("IDLE", "FINISHED", "FAULT", "State"):
                                    self.stop_latch.set(True)
                                    self.start_event.set(False)
                                else:
                                    self.start_event.set(True)
                    self.state = self.POLL
            if self.estop_latch.value:
                self.start_event.set(False)
                if (
                    self.armed
                    and self.stable_level == self.active_level
                    and level == self.active_level
                    and self.bump_reader.contacts_released()#are the bump inputs released phsyically
                ):
                    if self.hold_start is None:
                        self.hold_start = now
                    if not self.reset_done and ticks_diff(now, self.hold_start) >= self.reset_hold_ms:
                        # reset keeps course stopped- requires release before starting
                        self.stop_latch.set(True)
                        self.start_event.set(False)
                        if self.bump_reader.reset_if_released():
                            self.reset_done = True
                            self.armed = False
                            self.hold_start = None
                        else:
                            self.hold_start = None
                else:
                    # ** Both bumps must remain released throughout the reset hold.
                    self.hold_start = None

            yield self.state