"""One-second forward Euler with left-endpoint input holds."""

import numpy as np

PLANT = (6.0, 8.0, 52.0)
AREA = (0.12, 0.16)
CAPACITY = (2500, 3500)
SIGMA = 0.25


def simulate(initial, ambient, weights, params, capacity=CAPACITY):
    k, h0, increment = params
    a, b = ((h0 + increment * weights) * AREA).T
    c1, c2 = capacity
    x, y = initial
    out = np.empty((len(ambient), 2))
    for i, t in enumerate(ambient):
        out[i] = x, y
        q = k * (y - x)
        x, y = x + (q - a[i] * (x - t)) / c1, y + (-q - b[i] * (y - t)) / c2
    return out



