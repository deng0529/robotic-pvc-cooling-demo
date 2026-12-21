import json
from pathlib import Path

import numpy as np
from scipy.signal import cont2discrete

ROOT = Path(__file__).resolve().parents[1]
DEFAULT = json.loads((ROOT / "configs/robot-v1.json").read_text())


class Robot:
    def __init__(self, config=DEFAULT):
        for key, low, high in [
            ("L_m", .1, 2), ("mass_kg", .1, 20), ("com_m", 0, 2),
            ("I_kg_m2", .005, 2), ("friction_Nm_s_rad", 0, 2),
            ("limit_deg", 1, 180), ("initial_deg", -180, 180),
            ("speed_rad_s", .01, 10), ("dt_s", .001, .01)
        ]:
            v = np.asarray(config[key])
            if v.shape != np.shape(DEFAULT[key]) or not np.all((low <= v) & (v <= high)):
                raise ValueError(f"{key} must be in [{low}, {high}]")
        if np.any(np.greater(config["com_m"], config["L_m"])):
            raise ValueError("Centre of mass exceeds link length")
        self.limits = np.radians(config["limit_deg"])
        self.rest = np.r_[np.radians(config["initial_deg"]), 0., 0.]
        if np.any(abs(self.rest[:2]) > self.limits):
            raise ValueError("Initial pose exceeds angle limits")
        self.config = config
        self.dt = config["dt_s"]
        self.bounds = np.r_[self.limits, np.repeat(config["speed_rad_s"], 2)]
        self.L = np.array(config["L_m"])
        m1, m2 = config["mass_kg"]
        r1, r2 = config["com_m"]
        i1, i2 = config["I_kg_m2"]
        self.d = i2 + m2*r2**2
        self.a = i1 + m1*r1**2 + m2*self.L[0]**2 + self.d
        self.b = m2*self.L[0]*r2
        self.F = np.diag(config["friction_Nm_s_rad"])
        self.A = np.zeros((4, 4))
        self.A[:2, 2:] = np.eye(2)
        self.B = np.zeros((4, 2))
        self.B[2:] = np.linalg.solve(self.mass(self.rest), np.eye(2))
        self.A[2:, 2:] = -self.B[2:] @ self.F
        self.C, self.D = np.eye(2, 4), np.zeros((2, 2))
        self.Ad, self.Bd = cont2discrete((self.A, self.B, self.C, self.D), self.dt, method="zoh")[:2]

    def geometry(self, x):
        theta = np.cumsum(x[:2])
        links = self.L[:, None] * np.column_stack((np.cos(theta), np.sin(theta)))
        return np.cumsum(links, axis=0)  # elbow and nozzle, fixed height

    def jacobian(self, x):
        e, p = self.geometry(x)
        return np.array([[0, -1], [1, 0]]) @ np.column_stack((p, p-e))

    def mass(self, x):
        h = self.b*np.cos(x[1])
        return np.array([[self.a+2*h, self.d+h], [self.d+h, self.d]])

    def dynamics(self, x, torque):
        u, v = x[2:]
        c = self.b*np.sin(x[1])*np.array([-2*u*v-v*v, u*u])
        acc = np.linalg.solve(self.mass(x), torque-c-self.F@x[2:])
        return np.concatenate((x[2:], acc))

    def advance(self, x, torque):
        f, h = self.dynamics, self.dt
        k1 = f(x, torque)
        k2 = f(x+h*k1/2, torque)
        k3 = f(x+h*k2/2, torque)
        k4 = f(x+h*k3, torque)
        return x+h*(k1+2*k2+2*k3+k4)/6

