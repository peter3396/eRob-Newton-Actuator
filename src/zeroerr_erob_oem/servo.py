"""CPU single-axis Newton control. One 50 us exchange per servo tick, with two internal mechanical substeps."""

from __future__ import annotations

import math
from dataclasses import dataclass, replace

import numpy as np
from newton.actuators import ActuatorControlBase, OutputSpace


class ERob110V6(ActuatorControlBase):
    """Output-side effort for an isolated revolute joint. Newton owns q and qd."""

    SHARED_PARAMS = {"output_space"}

    @dataclass
    class State(ActuatorControlBase.State):
        memory: object = None
        iq: float = 0.0

        def reset(self, mask=None):
            if mask is None or bool(mask.numpy()[0]):
                self.memory = None
                self.iq = 0.0

        def assign(self, src):
            self.memory = None if src.memory is None else src.memory.clone()
            self.iq = src.iq

    @classmethod
    def resolve_arguments(cls, args):
        sign = float(args.get("drive_sign", 1.0))
        if abs(sign) != 1.0:
            raise ValueError("Direction must be +1 or -1")
        inertia = float(args.get("axis_inertia", 0.0))
        gravity_cos = float(args.get("gravity_cos", 0.0))
        gravity_sin = float(args.get("gravity_sin", 0.0))
        if not all(map(math.isfinite, (inertia, gravity_cos, gravity_sin))) or inertia <= 0.0:
            raise ValueError("Author the scene with its positive output inertia and gravity coefficients")
        return dict(
            output_space=OutputSpace.EFFORT,
            drive_sign=sign,
            axis_inertia=inertia,
            gravity_cos=gravity_cos,
            gravity_sin=gravity_sin,
        )

    def __init__(
        self, drive_sign, axis_inertia, gravity_cos, gravity_sin, *, output_space=OutputSpace.EFFORT
    ):
        self.output_space = output_space
        self.sign = float(drive_sign.numpy()[0])
        self.j = float(axis_inertia.numpy()[0])
        g0 = float(gravity_cos.numpy()[0])
        g90 = float(gravity_sin.numpy()[0])
        self.peak = math.hypot(g0, g90)
        self.phase = self.sign * math.atan2(g0, g90)

    def finalize(self, device, num_actuators, requires_grad=False):
        if not device.is_cpu or num_actuators != 1 or requires_grad:
            raise ValueError("This prototype handles one CPU actuator without autograd")
        self._ref = np.zeros(1)
        self._time = np.zeros(1)
        self._bias = np.zeros(1)
        self._noise_block = -1
        self._rng = np.random.default_rng(0)
        self._views = {}
        from .engine.runtime import two_inertia as twin
        from .parameters import _controller_vector_for_runtime as vector, make_parameters, load_parameter_set

        self.tw = twin
        key = "erob110_120_v6"
        params = make_parameters(key)
        self.j_refl = float(params.phys.Jm * params.phys.Nkin**2)
        # The scene already includes the physical output hub. This projected
        # mass is the predictor's entire load, including any attached bodies.
        params.phys.Jl = self.j
        self.rt = twin.prepare_runtime(
            vector(load_parameter_set(key).controller, params, 1), params, 1, capture_fields=("alpha_l",)
        )
        if self.rt.sample_rate_hz != 20000.0 or int(self.rt.flags[7]) != 2 or params.phys.TauG != 0.0:
            raise ValueError("Expected the published 20/40 kHz fixed-base model")

    def is_stateful(self):
        return True

    def is_graphable(self):
        return False

    def state(self, num_actuators, device):
        return self.State()

    def _numpy(self, array):
        a = self._views.get(array.ptr)
        if a is None:
            a = self._views[array.ptr] = array.numpy()
        return a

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
        if abs(dt - 0.00005) > 1e-11:
            raise ValueError("Use 50 us actuator and Newton steps for this control")
        q = self.sign * float(self._numpy(positions)[self._numpy(pos_indices).item()])
        v = self.sign * float(self._numpy(velocities)[self._numpy(vel_indices).item()])
        target = self.sign * float(self._numpy(target_pos)[self._numpy(target_pos_indices).item()])
        # The public bench uses relative load angles and starts at rest.
        prev = state.memory
        if prev is None:
            if abs(q) + abs(v) > 1e-8:
                raise ValueError("Initialise at rest with q = 0 relative to the starting pose")
            k = 0
            work = None
        else:
            k = prev.sample_index
            # Runtime clones the full state on entry. Isolate the two feedback writes here.
            work = replace(prev, values=prev.values.copy())
            work.values[self.tw.S_THETA_L] = q
            work.values[self.tw.S_OMEGA_L] = v
        # Use the same stochastic encoder process after resets and single-tick state copies.
        block, i = divmod(k, 32768)
        if block < self._noise_block:
            self._noise_block = -1
            self._rng = np.random.default_rng(0)
        while self._noise_block < block:
            self._noise = self._rng.standard_normal((32768, 2))
            self._noise_block += 1
        self._time[0] = k * dt
        self._ref[0] = target
        bias = self.peak * math.sin(q + self.phase)
        self._bias[0] = bias
        result = self.rt.run(
            self._ref, self._time, runtime_state=work, noise_pair=self._noise[i : i + 1], tau_ext_l=self._bias
        )
        # Fixed housing, one output DOF. Recover the mean actuator effort from
        # J * delta(v) / dt = tau_port - gravity. Only Newton commits the output motion.
        # The two implicit 25 us steps include friction and compliant gear impulses.
        effort = self.j * float(result.histories["alpha_l"][0]) + bias
        self._numpy(output)[0] = self.sign * effort
        self._next = result.final_state
        self._iq = float(result.histories["iq"][0])

    def update_state(self, current_state, next_state):
        next_state.memory = self._next
        next_state.iq = self._iq
