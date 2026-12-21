"""Mindive runtime interface. Device integrations are observation-only."""
from contextlib import nullcontext
from dataclasses import dataclass
from typing import Callable


@dataclass(frozen=True)
class Profile:
    key: str
    label: str
    kind: str = 'simulation'
    operations: tuple[str, ...] = ()
    stream: bool = False

    def __post_init__(self):
        if self.kind not in ('simulation','device'):
            raise ValueError('Unknown backend kind')
        if self.kind == 'device' and self.operations:
            raise ValueError('Device adapters are read-only')

    def allows(self, op):
        return self.kind == 'simulation' and op in self.operations


SIM_OPS = ('reset','run','pause','step','jog','stick','velocity')
DEMO = Profile('demo','Mindive Demo',operations=SIM_OPS+('action',))
ROBODOJO = Profile('robodojo','RoboDojo / Isaac Sim',operations=SIM_OPS+('action','studio'),stream=True)
MUJOCO = Profile('mujoco','MuJoCo / X5',operations=SIM_OPS+('studio',))
ROS2 = Profile('ros2','ROS 2 · 只读',kind='device')


@dataclass
class Simulation:
    advance: Callable
    reset: Callable
    capture: Callable
    jog: Callable
    completed: Callable | None = None
    feedback: Callable | None = None
    dt: float = .04
    route_context: Callable = nullcontext
    route_factory: Callable | None = None


class NoRoute:
    busy = paused = False

    def info(self):
        return None
