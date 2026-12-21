"""Virtual supervisory link. All timestamps use integer 10 ms ticks."""

from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, replace
from itertools import count
from time import monotonic

import numpy as np

from control.motion import CT, PD, Task
from control.thermal import FIXED, LOCAL, Recipe, solve
from simulation.cell import ZONES, fan
from simulation.motion import Bench

ORDER = ("Zone 1 first", "Zone 2 first", "Hotter zone first")
COOLING = (LOCAL, FIXED, "Thermostat", "Full fan")
TERMINAL = {"COMPLETE", "STOPPED", "FAULT"}
CENTERS = list(ZONES.values())
FAULTS = (
    "Healthy",
    "Drop PLC commands",
    "Drop IPC status",
    "Stale temperatures",
    "Invalid permit",
    "Late MPC result",
    "Wrong MPC ID",
    "IPC offline",
    "Invalid process inputs",
    "Stale process inputs",
    "Wrong settled pose",
)
IDS = count(1)
WORKER = ThreadPoolExecutor(max_workers=3, thread_name_prefix="thermal-qp")


@dataclass(frozen=True)
class Inputs:
    part: bool = True
    fixture: bool = True
    fault: str = "Healthy"
    delay: int = 0
    watchdog: int = 50
    stamp: int = 0

    @property
    def valid(self):
        return self.fault != "Invalid process inputs"

    def fresh(self, t):
        return self.valid and 0 <= t - self.stamp < self.watchdog


@dataclass(frozen=True)
class Request:
    action: str
    recipe: Recipe | None = None
    manual: float = 0.0
    ambient: float = 22.0


@dataclass(frozen=True)
class Command:
    cycle: int
    visit: int
    version: int
    seq: int
    stamp: int
    mode: str
    pose: tuple
    zone: int | None
    motion: bool
    cooling: bool
    stop: bool
    valid: bool
    recipe: Recipe
    manual: float
    controller: str


@dataclass(frozen=True)
class Feedback:
    cycle: int
    visit: int
    version: int
    seq: int
    stamp: int
    sampled: int
    valid: bool
    ready: bool
    settled: bool
    reached: bool
    pose: tuple
    temps: tuple
    fan: float
    torque: tuple
    drive: str
    solver: str
    fault: str


@dataclass(frozen=True)
class Job:
    tag: tuple
    x: tuple
    last: float
    pose: tuple
    air: float
    recipe: Recipe
    zone: int
    controller: str


def optimise(job):
    start = monotonic()
    r = replace(
        job.recipe, weights=(job.recipe.weights[0], 0.0, *job.recipe.weights[2:])
    )
    commands, pred = solve(
        np.array(job.x),
        job.last,
        [(job.pose, job.air, True)] * r.horizon,
        r,
        job.controller,
        active_zone=job.zone,
    )
    return job.tag, float(commands[0]), pred.tolist(), monotonic() - start


class PLC:
    def __init__(self, setup):
        self.setup = setup
        self.id = next(IDS)
        self.scans = 0
        self.events = []
        self.visits = []
        self.version = 1
        self.r = setup.recipe
        self.manual = fan(setup.manual_u)
        self.pending = None
        self.zone = None
        self.answer = "Awaiting start"
        self.feedback = None
        self.next_update = 0
        self.transition(0, "WAIT", "Ready")

    def transition(self, t, state, reason):
        self.state, self.reason = state, reason
        self.events.append(
            {
                "time_s": t / 100,
                "state": state,
                "reason": reason,
                "version": self.version,
                "visit": len(self.visits),
                "zone": self.zone + 1 if self.zone is not None else None,
                "motion_enable": state == "POSITION",
                "cooling_enable": state == "COOL",
            }
        )

    def visit(self, t, i):
        self.zone = i
        xy = self.setup.manual_xy if i is None else CENTERS[i]
        self.visits.append((t / 100, list(xy)))
        self.transition(
            t,
            "POSITION",
            f"Visit {len(self.visits)} · "
            + ("Manual target" if i is None else f"Zone {i + 1}"),
        )

    def complete(self, x):
        return max(x) <= self.r.target and abs(x[0] - x[1]) <= self.r.gap

    def request(self, t, msg, io):
        if msg.action == "stop":
            if self.state not in TERMINAL:
                self.transition(t, "STOPPED", "Operator stop · fan off and pose frozen")
        elif msg.action == "tune":
            r = msg.recipe
            if (
                self.state not in {"POSITION", "COOL"}
                or not np.isfinite(
                    [r.target, r.gap, r.ramp, *r.weights, msg.ambient]
                ).all()
                or not 2 <= r.horizon <= 100
                or not 0 < r.ramp <= 1
                or min(r.weights) < 0
                or r.gap < 0
            ):
                raise ValueError("PLC rejected settings")
            self.pending = (r, fan(msg.manual), msg.ambient)
        elif msg.action in ("start", "ack", "reset"):
            if (
                not io.fresh(t)
                or not io.part
                or not io.fixture
                or io.fault == "IPC offline"
                or io.delay >= io.watchdog
            ):
                self.answer = (
                    "Rejected · restore S6, S7, valid inputs and communications"
                )
                raise ValueError(self.answer)
            if msg.action == "ack":
                if self.state != "FAULT" or io.fault != "Healthy":
                    raise ValueError("Clear the fault before acknowledgement")
                self.transition(t, "STOPPED", "Fault acknowledged · reset required")
            elif msg.action == "reset":
                if self.state == "FAULT":
                    raise ValueError("Acknowledge the fault first")
            else:
                if self.state != "WAIT":
                    raise ValueError("Reset before starting another cycle")
                x = self.setup.initial
                if self.setup.mode == "Manual":
                    self.visit(t, None)
                elif self.complete(x):
                    self.transition(
                        t, "COMPLETE", "Initial temperatures meet both criteria"
                    )
                else:
                    self.visit(
                        t,
                        int(np.argmax(x))
                        if self.setup.order == ORDER[2]
                        else ORDER.index(self.setup.order),
                    )
        else:
            raise ValueError("Unknown operator request")
        self.answer = f"Accepted · {msg.action}"

    def at_target(self, f):
        return bool(
            self.visits and f and f.cycle == self.id and f.visit == len(self.visits)
            and f.settled and np.shape(f.pose) == (2,)
            and np.linalg.norm(np.subtract(f.pose, self.visits[-1][1])) <= 0.001
        )

    def scan(self, t, io, status):
        self.scans += 1
        if status is not None and (not self.feedback or status.seq > self.feedback.seq):
            self.feedback = status
        f = self.feedback
        if self.state not in TERMINAL:
            if io.valid and not io.fresh(t):
                self.transition(t, "FAULT", "Stale S6/S7 process inputs")
            elif not (io.valid and io.part and io.fixture):
                self.transition(t, "FAULT", "S6/S7 process interlock lost")
            elif t - (f.stamp if f else 0) >= io.watchdog:
                self.transition(t, "FAULT", "IPC heartbeat expired")
            elif f and (f.fault or not f.valid or not f.ready):
                self.transition(t, "FAULT", f.fault or "Invalid IPC feedback")
            elif t >= self.setup.timeout * 100:
                self.transition(t, "FAULT", "Cycle timeout")
            elif (
                f
                and f.cycle == self.id
                and f.visit == len(self.visits)
                and f.version == self.version
            ):
                x = f.temps[:2]
                if f.settled and not self.at_target(f):
                    self.transition(t, "FAULT", "Settled nozzle outside 1 mm tolerance")
                elif self.state == "POSITION" and f.settled:
                    self.transition(
                        t,
                        "COOL",
                        "Manual cooling"
                        if self.zone is None
                        else f"Cooling Zone {self.zone + 1}",
                    )
                    self.next_update = t
                if self.state == "COOL" and not f.settled:
                    self.transition(t, "FAULT", "Position lost")
                elif self.zone is not None and (
                    (self.state == "COOL" and f.reached) or self.state == "VERIFY"
                ):
                    if self.state != "VERIFY":
                        self.transition(t, "VERIFY", "Check both zones and final gap")
                    if self.complete(x):
                        self.transition(
                            t, "COMPLETE", "Both temperatures and gap within limits"
                        )
                    elif max(x) <= self.r.target:
                        self.reason = "Fan off · equalising the remaining gap"
                    else:
                        self.visit(t, int(np.argmax(x)))
                if self.state == "COOL" and t >= self.next_update:
                    self.next_update = t + 1000
                    if self.pending:
                        self.r, self.manual, air = self.pending
                        self.r = replace(self.r, ambient=air)
                        self.pending = None
                        self.version += 1
                        self.transition(
                            t,
                            "COOL",
                            f"Recipe v{self.version} · {self.r} · manual {self.manual}",
                        )
        pose = tuple(self.visits[-1][1]) if self.visits else CENTERS[0]
        return Command(
            self.id,
            len(self.visits),
            self.version,
            self.scans,
            t,
            self.setup.mode,
            pose,
            self.zone,
            self.state == "POSITION",
            self.state == "COOL",
            self.state in TERMINAL,
            io.fault != "Invalid permit",
            self.r,
            self.manual,
            self.setup.controller,
        )


class IPC:
    def __init__(self, motion=CT):
        if motion not in (CT, PD):
            raise ValueError("Choose a closed-loop motion controller")
        self.bench = Bench(Task(), motion)
        self.thermostat_on = False
        self.cycles = self.beats = 0
        self.cmd = None
        self.u = 0.0
        self.torque = (0.0, 0.0)
        self.solver = "Idle"
        self.drive = "Ready"
        self.fault = ""
        self.next_control = 0
        self.future = None
        self.plans = {}
        self.solves = 0
        self.last_ms = None
        self.visit = 0
        self.version = 0
        self.sampled = 0
        self.enabled = False

    def inhibit(self, reason="", offline=False):
        self.u = 0.0
        self.enabled = False
        self.torque = (0.0, 0.0)
        self.drive = "Zero outputs" if offline else "Hold"
        if self.future:
            self.future.cancel()
            self.future = None
        if reason:
            self.fault = reason

    def feedback(self, t, x, air, valid):
        self.beats += 1
        c = self.cmd
        i = c.zone if c else None
        return Feedback(
            c.cycle if c else 0,
            self.visit,
            self.version,
            self.beats,
            t,
            self.sampled,
            valid,
            not self.fault,
            self.bench.status == "Settled",
            bool(i is not None and x[i] <= c.recipe.target),
            tuple(self.bench.history[-1].nozzle),
            (*x, air),
            self.u,
            self.torque,
            self.drive,
            self.solver,
            self.fault,
        )

    def accept(self, t, result):
        tag, request, pred, latency = result
        self.last_ms = latency * 1000
        c = self.cmd
        if tag != (c.cycle, c.visit, c.version, self.issued) or not self.enabled:
            raise ValueError("Stale MPC result ID")
        if latency > 2 or t - self.issued >= 200:
            raise ValueError("MPC deadline missed")
        if (
            not np.isfinite(pred).all()
            or not np.isfinite(request)
            or abs(request - self.u) > c.recipe.ramp + 0.0001
        ):
            raise ValueError("Invalid MPC result")
        self.plans[self.issued / 100] = pred
        self.apply(request)
        self.solver = f"Solved · {self.last_ms:.1f} ms"

    def apply(self, request):
        ramp = self.cmd.recipe.ramp
        self.u = fan(np.clip(request, max(0.0, self.u - ramp), min(1.0, self.u + ramp)))

    def step(self, t, command, x, air, io, async_mode):
        self.cycles += 1
        if command and (not self.cmd or command.seq > self.cmd.seq):
            self.cmd = command
        c = self.cmd
        if t - (c.stamp if c else 0) >= io.watchdog:
            self.inhibit("PLC heartbeat expired")
        if not c or self.fault:
            return
        if not c.valid or io.fault == "Stale temperatures" or t - self.sampled > 100:
            self.inhibit(
                "Invalid PLC permit" if not c.valid else "Stale temperature input"
            )
            return
        if c.stop or not (c.motion or c.cooling):
            self.inhibit()
            return
        b = self.bench
        if c.visit != self.visit:
            if not c.motion:
                raise ValueError("Unapproved move")
            self.inhibit()
            self.thermostat_on = False
            b.move(c.pose)
            self.visit = c.visit
            self.next_control = t
        self.version = c.version
        if c.motion:
            self.inhibit()
            self.solver = "Travel inhibited"
            if b.status != "Settled":
                self.drive = "Positioning"
                b.step()
                self.torque = tuple(b.history[-2].applied)
                if b.fault:
                    self.inhibit(b.fault)
            return
        if b.status != "Settled":
            raise ValueError("Position not confirmed")
        self.enabled = True
        self.drive = "In position"
        if self.future:
            if t - self.issued >= 200:
                raise ValueError("MPC deadline missed")
            if self.future.done():
                result = self.future.result()
                self.future = None
                self.accept(t, result)
        if t < self.next_control:
            return
        self.next_control = t + 1000
        if c.mode == "Manual" or c.controller == "Full fan":
            self.solver = "Manual" if c.mode == "Manual" else "Full fan"
            self.apply(c.manual if c.mode == "Manual" else 1.0)
            return
        if c.controller == "Thermostat":
            if x[c.zone] > c.recipe.target + 0.5:
                self.thermostat_on = True
            elif x[c.zone] <= c.recipe.target:
                self.thermostat_on = False
            self.apply(0.8 if self.thermostat_on else 0.0)
            self.solver = "Thermostat on" if self.thermostat_on else "Thermostat off"
            return
        if c.controller not in (FIXED, LOCAL):
            raise ValueError("Unknown cooling controller")
        self.solves += 1
        self.issued = t
        if io.fault == "Late MPC result":
            raise ValueError("MPC deadline missed · injected")
        tag = (c.cycle, c.visit, c.version, t)
        if io.fault == "Wrong MPC ID":
            tag = (c.cycle, c.visit - 1, c.version, t)
        job = Job(
            tag,
            tuple(x),
            self.u,
            tuple(b.history[-1].nozzle),
            air,
            c.recipe,
            c.zone,
            c.controller,
        )
        if async_mode:
            self.solver = "Solving"
            self.future = WORKER.submit(optimise, job)
        else:
            self.accept(t, optimise(job))
