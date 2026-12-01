"""Local, bounded cues shared by the rail-off rehearsal and neutral bench.

LEDs are instructions, never proof of torque, position, load or relay state.
Only flashing green is a lower cue; frozen/unknown indications mean support.
"""

import math
import sys

LED_COUNT = 6
BLUE = (0, 0, 64)
GREEN = (0, 64, 0)
AMBER = (64, 28, 0)
RED = (64, 0, 0)


def frame(phase, elapsed_s, remaining_s=None):
    if not math.isfinite(elapsed_s) or elapsed_s < 0:
        raise ValueError("invalid cue clock")
    color = {"supported": BLUE, "lower": GREEN, "raise": AMBER, "stopped": RED}[phase]
    if phase == "stopped":
        return bytes(color * LED_COUNT)
    count = LED_COUNT
    if remaining_s is not None:
        if not math.isfinite(remaining_s) or remaining_s < 0:
            raise ValueError("invalid cue countdown")
        duration = 10 if phase == "lower" else 20
        count = max(1, min(LED_COUNT, math.ceil(LED_COUNT * remaining_s / duration)))
    on = int(elapsed_s * 4) % 2 == 0  # 2 Hz; loss of updates cannot keep flashing.
    return bytes(value for i in range(LED_COUNT)
                 for value in (color if on and i < count else (0, 0, 0)))


class LocalCues:
    def __init__(self, session, fd, stream=None):
        self.session, self.fd = session, fd
        self.stream = sys.stderr if stream is None else stream
        self.last_frame = None
        self.last_text = None

    def verify(self, firmware_override=False):
        if self.session.ask(self.fd, 0x19) != bytes((1, LED_COUNT)):
            raise RuntimeError("local cues require exactly six RGB LEDs")
        if firmware_override and self.session.ask(self.fd, 0x1E) != bytes((1, LED_COUNT, 1)):
            raise RuntimeError("local cues require firmware neutral shutdown-red override")

    def update(self, phase, elapsed_s, remaining_s=None):
        payload = frame(phase, elapsed_s, remaining_s)
        if payload != self.last_frame:
            if self.session.ask(self.fd, 0x1A, payload) != b"":
                raise RuntimeError("invalid LED cue ACK")
            self.last_frame = payload
        seconds = None if remaining_s is None else math.ceil(remaining_s)
        text_key = (phase, seconds)
        if text_key != self.last_text:
            text = {"supported": "BLUE: KEEP SUPPORTED — centring, do not lower",
                    "lower": "FLASHING GREEN: LOWER GENTLY — keep catch underneath",
                    "raise": "FLASHING AMBER: RAISE / SUPPORT NOW — enter raised here when supported",
                    "stopped": "RED: STOP — keep supported; LEDs do not prove power is off"}[phase]
            if seconds is not None:
                text += f" ({seconds} seconds left in this phase)"
            print(text, file=self.stream, flush=True)
            self.last_text = text_key
