"""Record the integrated scheduler without tying its clocks to rendering."""
from control.motion import PD, CT
from control.thermal import FIXED, LOCAL, Recipe
from simulation.network_cell import Cycle, Setup, TERMINAL
from simulation.cell import BOXES, ZONES

ARMS = [PD, CT]
MODES = {"Fixed Linear MPC": FIXED, "Successive-Linearisation MPC": LOCAL,
         "Thermostat": "Thermostat"}
# Original reference_fit(): fit(generate())["parameters"]
RECIPE = Recipe((5.9187613228214655, 8.094983968903703, 51.82406075735791),
                weights=(1., 0., .05, .2))


def simulate(arm, cooling, timeout=1800, run=True):
    cell = Cycle(Setup(RECIPE, motion=arm, controller=MODES[cooling], timeout=timeout))
    robot = cell.bench.robot
    paths, frames = {}, []
    elapsed = 0
    if run:
        cell.start()
    while True:
        b = cell.bench
        visit = len(cell.visits)
        if visit not in paths:
            paths[visit] = [robot.geometry(v)[1].tolist() for v in b.path[::4]]
            paths[visit].append(robot.geometry(b.path[-1])[1].tolist())
        zone = cell.plc.zone
        active = zone is not None and cell.state not in TERMINAL
        frames.append(dict(key=visit, at=round(elapsed), time=cell.tick/100,
                           target=list(cell.visits[-1][1]) if visit else None,
                           q=b.x[:2].tolist(), xy=b.history[-1].nozzle.tolist(),
                           temp=cell.x.tolist(), u=cell.u, permit=bool(cell.permit),
                           state=cell.state + (f" · Zone {zone+1}" if active else "")))
        if not run or cell.state in TERMINAL or cell.state == "WAIT":
            break
        tick, moving = cell.tick, cell.state == "POSITION"
        while True:
            cell.advance()
            if not moving or cell.state != "POSITION" or cell.tick-tick >= 5:
                break
        elapsed += (cell.tick-tick)*10 / (1 if moving else 80)
    result = {"Arm": arm, "Cooling": cooling,
              "Outcome": "Complete" if cell.state == "COMPLETE" else "Incomplete",
              "Time (s)": cell.tick/100, "Est. Wh": round(cell.energy, 3),
              "Z1 (°C)": round(float(cell.x[0]), 2), "Z2 (°C)": round(float(cell.x[1]), 2),
              "Gap (°C)": round(float(abs(cell.x[0]-cell.x[1])), 2),
              "Reason": cell.reason}
    return result, dict(boxes=BOXES, zones=ZONES, lengths=robot.L.tolist(),
                        goal=RECIPE.target, air=cell.air, frames=frames, paths=paths)
