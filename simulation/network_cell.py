"""Multi-rate cell scheduler. Typed packets are immutable across tasks."""

from collections import deque
from dataclasses import dataclass, replace
from threading import Event, RLock, Thread
from time import monotonic

import numpy as np

from control.motion import CT
from control.supervision import CENTERS, IPC, ORDER, PLC, TERMINAL, Inputs, Request
from control.thermal import LOCAL, Recipe, spread
from models.thermal import PLANT, simulate


@dataclass(frozen=True)
class Setup:
    recipe: Recipe
    initial: tuple = (65.0, 70.0)
    mode: str = "Auto"
    order: str = ORDER[0]
    controller: str = LOCAL
    timeout: int = 1800
    manual_xy: tuple = CENTERS[0]
    manual_u: float = 0.5
    acceleration: int = 60
    source: str = "Step 4"
    motion: str = CT


class Cycle:
    def __init__(self, setup, inputs=None):
        self.setup = setup
        self.plc = PLC(setup)
        self.ipc = IPC(setup.motion)
        self.io = inputs or Inputs()
        self.tick = 0
        self.x = np.array(setup.initial, dtype=float)
        self.air = setup.recipe.ambient
        self.energy = 0.0
        self.exposure = np.zeros(2)
        self.rows = []
        self.up, self.down = deque(), deque()
        self.sent = None
        self.live = False
        self.lock = RLock()
        self.cancel = Event()
        self.record()

    @property
    def state(self):
        return self.plc.state

    @property
    def reason(self):
        return self.plc.reason

    @property
    def r(self):
        return self.plc.r

    @property
    def visits(self):
        return self.plc.visits

    @property
    def events(self):
        return self.plc.events

    @property
    def pending(self):
        return self.plc.pending

    @property
    def version(self):
        return self.plc.version

    @property
    def solver(self):
        return self.ipc.solver

    @property
    def forecasts(self):
        return self.ipc.plans

    @property
    def bench(self):
        return self.ipc.bench

    @property
    def u(self):
        return self.ipc.u

    @property
    def permit(self):
        return self.ipc.enabled

    def complete(self):
        return self.plc.complete(self.x)

    def signals(self, inputs):
        with self.lock:
            if (inputs.part, inputs.fixture, inputs.fault) != (
                self.io.part,
                self.io.fixture,
                self.io.fault,
            ):
                self.events.append(
                    {
                        "time_s": self.tick / 100,
                        "state": "I/O",
                        "reason": str(inputs),
                        "version": self.version,
                    }
                )
            stamp = self.io.stamp if inputs.fault == "Stale process inputs" else self.tick
            self.io = replace(inputs, stamp=stamp)

    def request(self, msg):
        with self.lock:
            self.plc.request(self.tick, msg, self.io)

    def start(self):
        self.request(Request("start"))
        self._step()
        self.record()

    def tune(self, recipe, manual_u, air):
        self.request(Request("tune", recipe, manual_u, air))

    def stop(self):
        with self.lock:
            self.request(Request("stop"))
            self.ipc.inhibit()
            self.cancel.set()
            self.record()

    def restore(self):
        """Operator shortcut for this simulator only. Never restart motion."""
        with self.lock:
            if self.state not in TERMINAL | {"WAIT"}:
                self.stop()
            self.signals(Inputs())
            if self.state == "FAULT":
                self.request(Request("ack"))
            self.request(Request("reset"))
            # A restored input set seeds a new simulation whose clock starts at zero.
            self.io = Inputs()

    def monitor(self):
        p, i, t = self.plc, self.ipc, self.tick
        return {
            "cycle": p.id,
            "command": len(p.visits),
            "accepted": i.visit,
            "in_position": p.at_target(p.feedback),
            "process_age_ms": (t - self.io.stamp) * 10,
            "reached": bool(
                p.feedback and p.feedback.visit == len(p.visits) and p.feedback.reached
            ),
            "feedback_valid": bool(
                p.feedback
                and p.feedback.valid
                and t - p.feedback.stamp < self.io.watchdog
            ),
            "motion_controller": self.setup.motion,
            "cooling_controller": self.setup.controller
            if self.setup.mode == "Auto"
            else "Manual",
            "ack_version": i.version,
            "scans": p.scans,
            "motion_ticks": i.cycles,
            "heartbeats": i.beats,
            "mpc_jobs": i.solves,
            "plc_age_ms": (t - (i.cmd.stamp if i.cmd else 0)) * 10,
            "ipc_age_ms": (t - (p.feedback.stamp if p.feedback else 0)) * 10,
            "delay_ms": self.io.delay * 10,
            "watchdog_ms": self.io.watchdog * 10,
            "S6": self.io.part,
            "S7": self.io.fixture,
            "inputs_valid": self.io.fresh(t),
            "sensor_age_ms": (t - i.sampled) * 10,
            "motion_enable": self.state == "POSITION",
            "cooling_enable": self.state == "COOL",
            "drive": i.drive,
            "torque1": float(i.torque[0]),
            "torque2": float(i.torque[1]),
            "fan_run": i.u > 0,
            "link": self.io.fault,
            "request": p.answer,
            "alarm": i.fault or (p.reason if p.state == "FAULT" else ""),
        }

    def record(self):
        s = self.bench.history[-1]
        self.rows.append(
            {
                "time_s": self.tick / 100,
                "state": self.state,
                "visit": len(self.visits),
                "S3": self.x[0],
                "S4": self.x[1],
                "S5": self.air,
                "gap_C": abs(self.x[0] - self.x[1]),
                "x_m": s.nozzle[0],
                "y_m": s.nozzle[1],
                "q1_error": s.ref[0] - s.state[0],
                "q2_error": s.ref[1] - s.state[1],
                "permit": self.permit,
                "applied_u": self.u,
                "Wh": self.energy,
                "solver": self.solver,
                "version": self.version,
                **self.monitor(),
            }
        )

    @staticmethod
    def receive(mailbox, t):
        packet = None
        while mailbox and mailbox[0][0] <= t:
            packet = mailbox.popleft()[1]
        return packet

    def _step(self):
        t = self.tick
        p, i = self.plc, self.ipc
        io = self.io
        if t:
            self.exposure += spread(tuple(self.bench.history[-1].nozzle)) * i.u
            self.energy += 200 * i.u**3 / 360000
            if t % 100 == 0:
                self.x = simulate(
                    self.x,
                    [self.air] * 2,
                    np.tile(self.exposure / 100, (2, 1)),
                    PLANT,
                    self.r.capacity,
                )[1]
                self.exposure.fill(0)
        offline = io.fault == "IPC offline"
        if not offline and t % 100 == 0 and io.fault != "Stale temperatures":
            i.sampled = t
        if t % 5 == 0:
            if io.fault != "Stale process inputs":
                self.io = io = replace(io, stamp=t)
            if not offline:
                status = i.feedback(
                    t, self.x, self.air, io.fault != "Stale temperatures"
                )
                if io.fault == "Wrong settled pose" and status.settled:
                    status = replace(status, pose=(status.pose[0] + 0.30, status.pose[1]))
                if io.fault != "Drop IPC status":
                    self.up.append((t + io.delay, status))
            self.sent = p.scan(t, io, self.receive(self.up, t))
            self.air = p.r.ambient
            if io.fault != "Drop PLC commands":
                self.down.append((t + io.delay, self.sent))
        if offline:
            i.inhibit("IPC task failed", offline=True)
        elif p.state in TERMINAL:
            i.inhibit()
        else:
            try:
                i.step(t, self.receive(self.down, t), self.x, self.air, io, self.live)
            except Exception as exc:
                i.inhibit(str(exc))
                i.solver = "Rejected"
                if t == 0 and isinstance(exc, ValueError) and "reach" in str(exc):
                    raise

    def advance(self):
        """Batch up to a thermal second when settled. Every 10 ms check still runs."""
        if self.state in TERMINAL or self.state == "WAIT":
            return
        for _ in range(1 if self.state == "POSITION" or self.live else 100):
            before = self.state
            u = self.u
            feedback = (self.ipc.drive, self.permit, self.ipc.visit, self.ipc.fault)
            self.tick += 1
            self._step()
            if (
                self.tick % 100 == 0
                or self.state != before
                or u != self.u
                or feedback
                != (self.ipc.drive, self.permit, self.ipc.visit, self.ipc.fault)
                or (self.state == "POSITION" and self.tick % 5 == 0)
            ):
                self.record()
            if self.state != before:
                break

    def launch(self):
        self.live = True
        self.start()
        Thread(target=self._clock, daemon=True).start()

    def _clock(self):
        due = monotonic()
        while self.state not in TERMINAL and not self.cancel.is_set():
            with self.lock:
                if self.state in TERMINAL:
                    break
                travel = self.state == "POSITION"
                self.advance()
                if travel != (self.state == "POSITION"):
                    due = monotonic()
                # Pace pending jobs at 1x so acceleration cannot starve the worker.
                rate = 1 if travel or self.ipc.future else self.setup.acceleration
            due += 0.01 / rate
            if due > monotonic():
                self.cancel.wait(due - monotonic())
