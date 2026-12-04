"""Debounce a button and increment a shared counter once per press."""

from time import ticks_ms, ticks_diff


class TaskButton:
    POLL = 0
    DEBOUNCE = 1

    def __init__(self, pin, start_event, active_level, debounce_ms=20):
        self.pin = pin
        self.start_event = start_event  # Share(0, int): press counter.
        self.active_level = active_level
        self.debounce_ms = debounce_ms
        self.state = self.POLL

        # dont use button at startup uneless released and pulled again
        self.stable_level = self.pin.value()
        self.candidate_level = self.stable_level
        self.candidate_start = ticks_ms()

    def run(self):
        """Schedule frequently (for example, every 5 ms); never block."""
        while True:
            level = self.pin.value() #0 or 1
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
                        if self.stable_level == self.active_level:#incriment if the button is pressed and consistent
                            self.start_event.value += 1
                    self.state = self.POLL
            yield self.state