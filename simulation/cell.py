import numpy as np
ZONES = {"Zone 1": (0.50, 0.20), "Zone 2": (0.55, -0.20)}
# World centres and full dimensions, metres. PVC surface defines z=0.
BOXES = {
    "Fixture": ((0.525, 0, -0.065), (0.39, 0.70, 0.07)),
    "PVC": ((0.525, 0, -0.015), (0.32, 0.62, 0.03)),
    "Frame": ((0, 0, -0.05), (0.22, 0.74, 0.10)),
    "Blower": ((-0.19, 0.25, 0.10), (0.18, 0.18, 0.20)),
}
def fan(value):
    if not 0 <= value <= 1:
        raise ValueError("VFD request outside [0, 1]")
    return float(value)



