"""Newton OEM control for the published six-axis V4 arm. Use with assets/arm.usda."""

from dataclasses import dataclass

import numpy as np
from newton.actuators import ActuatorControlBase, OutputSpace


class ERobSixV4(ActuatorControlBase):
    """Six revolute outputs share one coupled servo/structure step."""

    SHARED_PARAMS = {"output_space"}

    @dataclass
    class State(ActuatorControlBase.State):
        memory: tuple | None = None
        tick: int = 0
        signals: np.ndarray | None = None
        flex: np.ndarray | None = None

        def reset(self, mask=None):
            if mask is not None:
                values = mask.numpy()
                if not values.any():
                    return
                if not values.all():
                    raise ValueError("The six mechanically coupled drives reset together")
            self.memory = self.signals = self.flex = None
            self.tick = 0

        def assign(self, src):
            self.tick = src.tick
            self.memory = None if src.memory is None else tuple(a.copy() for a in src.memory)
            self.signals = None if src.signals is None else src.signals.copy()
            self.flex = None if src.flex is None else src.flex.copy()

    @classmethod
    def resolve_arguments(cls, args):
        return dict(
            output_space=OutputSpace.EFFORT,
            axis_number=float(args["axis_number"]),
            origin_count=float(args["origin_count"]),
        )

    def __init__(self, axis_number, origin_count, *, output_space=OutputSpace.EFFORT):
        self.output_space = output_space
        self.axes = axis_number.numpy().copy()
        self.origin = origin_count.numpy().astype(float) * (2 * np.pi / 524288)

    def finalize(self, device, num_actuators, requires_grad=False):
        if (
            not device.is_cpu
            or requires_grad
            or num_actuators != 6
            or not np.array_equal(self.axes, np.arange(1, 7))
        ):
            raise ValueError("Use one complete CPU articulation in J1 to J6 order without autograd")
        self._views = {}
        self.plant = None

    def is_stateful(self):
        return True

    def is_graphable(self):
        return False

    def state(self, num_actuators, device):
        return self.State()

    def _view(self, a):
        v = self._views.get(a.ptr)
        if v is None:
            v = self._views[a.ptr] = a.numpy()
        return v

    def compute(
        self,
        positions,
        velocities,
        target_pos,
        target_vel,
        feedforward,
        pos_indices,
        vel_indices,
        target_pos_indices,
        target_vel_indices,
        output,
        state,
        dt,
        device=None,
        *,
        custom_inputs=None,
    ):
        if abs(dt - 50e-6) > 1e-11:
            raise ValueError("The six-axis servo step is 50 us")
        q, v = self._view(positions), self._view(velocities)
        if state.tick == 0:
            from .coupled import CoupledTick

            if q.size != 6 or any(
                not np.array_equal(self._view(ix), np.arange(6))
                for ix in (pos_indices, vel_indices, target_pos_indices, target_vel_indices)
            ):
                raise ValueError("Expected J1 to J6 as the only six joints in the scene")
            if np.any(v):
                raise ValueError("Initialise the assembly at rest")
            self.plant = CoupledTick(q + self.origin)
        self._view(output)[:] = self.plant.advance(
            q + self.origin, v, self._view(target_pos) + self.origin, self._view(target_vel), state
        )

    def update_state(self, current_state, next_state):
        plant = self.plant
        if next_state.memory is None:
            next_state.memory = tuple(a.copy() for a in plant.dynamic)
            next_state.signals = np.empty((6, 6))
            next_state.flex = np.empty_like(plant.x)
        else:
            for dest, src in zip(next_state.memory, plant.dynamic):
                dest[:] = src
        next_state.tick = current_state.tick + 1
        # Load encoder [rad], motor encoder [rotor rad], Iq [A], shaft [Nm], substep peak [Nm].
        for row, field in enumerate((9, 8, 4, 0, 2)):
            next_state.signals[row] = plant.sample[field][0]
        next_state.signals[5] = plant.speed
        next_state.flex[:] = plant.history[4][0]
