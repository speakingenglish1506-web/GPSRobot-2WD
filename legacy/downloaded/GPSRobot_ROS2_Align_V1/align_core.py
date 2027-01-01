"""Pure ENU heading alignment state machine. Diagnostic only."""
import math

class Align:
    def __init__(self):
        self.reset()
    def reset(self):
        self.mode = 'ALIGN'
        self.stable = 0
    def step(self, error, speed, valid=True):
        # ENU: positive yaw/omega = counterclockwise (left).
        if not valid or not all(map(math.isfinite, (error, speed))):
            self.reset()
            return 0., 'WAIT_DATA'
        error = math.atan2(math.sin(error), math.cos(error))
        if self.mode == 'TRACK' and abs(error) > math.radians(35):
            self.reset()
        if self.mode == 'TRACK':
            return 0., 'TRACK'
        if abs(speed) > .03:
            self.stable = 0
            return 0., 'WAIT_STOP'
        if abs(error) <= math.radians(5):
            self.stable += 1
            if self.stable >= 5:
                self.mode = 'TRACK'
                return 0., 'TRACK'
            return 0., 'ALIGN_SETTLE'
        self.stable = 0
        return max(-.5, min(.5, 1.2 * error)), 'ALIGN'
