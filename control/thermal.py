"""Absolute-state affine prediction and condensed single-input thermal QP."""

from dataclasses import dataclass
from functools import lru_cache

import numpy as np
import osqp
from scipy.linalg import expm
from scipy.sparse import csc_matrix

from models.thermal import AREA, CAPACITY, SIGMA
from simulation.cell import ZONES

CENTRES = np.array(list(ZONES.values()))
MID = tuple(CENTRES.mean(axis=0))
FIXED = "Fixed MPC"
LOCAL = "Successive MPC"


@dataclass(frozen=True)
class Recipe:
    params: tuple
    capacity: tuple = CAPACITY
    target: float = 35.0
    gap: float = 3.0
    horizon: int = 60
    ramp: float = 0.15
    weights: tuple = (1.0, 0.5, 0.05, 0.2)
    nominal: tuple = (65.0, 70.0)
    nominal_u: float = 0.5
    ambient: float = 22.0


@lru_cache(128)
def spread(p):
    return np.exp(-np.sum((CENTRES - p) ** 2, axis=1) / (2 * SIGMA**2))


def continuous(x, u, p, ta, r):
    k, h, d = r.params
    slope = d * spread(p)
    loss = np.array(AREA) * (h + slope * u)
    a = (np.array([[-k, k], [k, -k]]) - np.diag(loss)) / np.array(r.capacity)[:, None]
    b = -np.array(AREA) * slope * (np.array(x) - ta) / r.capacity
    return a, b, loss * ta / r.capacity - b * u


@lru_cache(2048)
def discrete(x, u, p, ta, r):
    a, b, c = continuous(x, u, p, ta, r)
    h = np.zeros((4, 4))
    h[:2] = np.column_stack((a, b, c))
    e = expm(10 * h)
    return e[:2, :2], e[:2, 2], e[:2, 3]


def solve(x, last, forecast, r, mode, *, active_zone=None):
    n = r.horizon
    qt, qu, re, rd = r.weights
    enabled = np.array([item[2] for item in forecast], dtype=bool)
    # Stack absolute predictions as free response + gain @ commands.
    gain = np.zeros((n, 2, n))
    free = np.empty((n, 2))
    state = x
    for j, (p, ta, permit) in enumerate(forecast):
        if mode == LOCAL:
            # Re-anchor to current measurement and hold last enabled command
            # as the operating point along the supplied visit schedule.
            a, b, g = discrete(tuple(x), last if permit else 0.0, tuple(p), ta, r)
        else:
            a, b, g = discrete(r.nominal, r.nominal_u, MID, r.ambient, r)
        state = a @ state + g
        free[j] = state
        if j:
            gain[j] = a @ gain[j - 1]
        gain[j, :, j] = b
    eye = np.eye(n)
    diff = eye - np.eye(n, k=-1)
    previous = eye[0] * last
    gap = gain[:, 0] - gain[:, 1]
    mat = gain.reshape(2 * n, n)
    # Step 6 can track only the visited surface while retaining coupled predictions.
    tracking = mat if active_zone is None else gain[:, active_zone]
    errors = free.ravel() if active_zone is None else free[:, active_zone]
    hess = (
        (qt * (tracking.T @ tracking) + qu * (gap.T @ gap)) / 100
        + re * eye
        + rd * (diff.T @ diff)
    )
    grad = (
        qt * (tracking.T @ (errors - r.target))
        + qu * (gap.T @ (free[:, 0] - free[:, 1]))
    ) / 100 - rd * (diff.T @ previous)
    limit = np.where(enabled, r.ramp, 2.0)
    lower = np.zeros(n)
    # Sequential cooling requires airflow on the current hot visit. Constrain
    # only the applied move, leaving later moves free to anticipate shutoff.
    if active_zone is not None and enabled[0] and x[active_zone] > r.target:
        lower[0] = min(0.15, last + r.ramp)
    qp = osqp.OSQP()
    qp.setup(
        P=csc_matrix(hess),
        q=grad,
        A=csc_matrix(np.vstack((eye, diff))),
        l=np.r_[lower, previous - limit],
        u=np.r_[enabled.astype(float), previous + limit],
        verbose=False,
        eps_abs=1e-6,
        eps_rel=1e-6,
        max_iter=10000,
        time_limit=1.0,
    )
    answer = qp.solve(raise_error=False)
    if answer.info.status != "solved":
        raise ValueError(answer.info.status)
    commands = answer.x
    if (
        commands is None
        or not np.isfinite(commands).all()
        or np.any(commands < -1e-4)
        or np.any(commands > enabled.astype(float) + 1e-4)
        or np.any(abs(diff @ commands - previous) > limit + 1e-4)
    ):
        raise ValueError("Invalid QP trajectory")
    return commands, free + (mat @ commands).reshape(n, 2)
