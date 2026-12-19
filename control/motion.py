"""Both simulated rails move as a pair. No serial connections."""
from abc import ABC, abstractmethod
from time import monotonic


class Motion(ABC):
    @abstractmethod
    def command(self, target: str): ...

    @abstractmethod
    def acknowledged(self) -> bool: ...

    @abstractmethod
    def halt(self): ...


class SimulatedMotion(Motion):
    def __init__(self, fault=False, delay=.3):
        self.fault, self.delay = fault, delay
        self.positions = ("unknown", "unknown")
        self.target = None

    def command(self, target):
        if self.target or target not in ("home", "run"):
            raise RuntimeError("Invalid motion request")
        self.target = target
        self.deadline = monotonic() + self.delay

    def acknowledged(self):
        if self.target is None:
            raise RuntimeError("No pending motion")
        if monotonic() < self.deadline:
            return False
        if self.fault and self.target == "run":
            raise RuntimeError("Simulated rail fault")
        self.positions = (self.target, self.target)
        self.target = None
        return True

    def halt(self):
        self.target = None
        self.positions = ("halted", "halted")
