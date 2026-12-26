"""Manual identity on the bridge's exclusive console connection."""
from pathlib import Path

ROOT = Path('/run/ugv02')


class ManualInput:
    def __init__(self, gate):
        self.gate = gate
        self.owner = None
        self.command_age_ms = None

    def attach(self, owner, resume):
        if not isinstance(owner, str) or len(owner) != 32 or type(resume) is not bool:
            raise ValueError('Invalid controller identity')
        self.owner = owner
        if self.gate.manual:
            self.gate.attach(owner, resume)

    def drop(self):
        if self.gate.manual:
            self.gate.pause('Link closed')
        self.owner = None
        self.command_age_ms = None

    def select(self, manual):
        # Called only after the supervisor has braked, observed new wheel
        # feedback and drained the previous Nav2 action.
        if self.gate.manual != manual:
            self.command_age_ms = None
            self.gate.manual = manual
            if manual and self.owner:
                self.gate.attach(self.owner, False)
