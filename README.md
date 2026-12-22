# Robotic PVC Cooling with Model Predictive Control

Compare six combinations of robot motion and fan control in a simulated two-zone cooling cell. A virtual PLC supervises the sequence, a two-joint arm positions the nozzle, and the selected cooling controller requests fan speed.

![Supervisory and drive connections in the proposed cooling cell](ui/figures/architecture.png)

## Try a cycle

Open **Run the Demo** and select **Run Cycle**. Replay the nozzle movement, then change one controller and run again. The last six results stay in your browser session. **Reset** restores the starting pose and defaults while keeping the comparison.

| Setting | Choices or value |
| --- | --- |
| Motion | Independent PD (default), Computed Torque |
| Cooling | Fixed Linear MPC (default), Successive-Linearisation MPC, Thermostat |
| Initial conditions | 65 °C and 70 °C in 22 °C air |
| Completion | Both zones at or below 35 °C with a gap no greater than 3 °C |
| Timeout | 1,800 simulated seconds |

The simulation advances motion every 10 ms, scans the PLC every 50 ms, updates temperatures every second and evaluates cooling every 10 seconds. The browser plays recorded frames independently. Fan energy integrates a 200 W cubic speed law and excludes the robot and electronics.

The plant and controller use matching nominal robot parameters. The thermal predictor uses a frozen fit from synthetic data. The network diagram describes proposed hardware. No physical drives, OPC UA server or EtherCAT devices are connected.

## Local development

Use Python 3.12 and a WebGL 2 browser. No external data, accounts or secrets are required.

~~~sh
git clone https://github.com/deng0529/robotic-pvc-cooling-demo.git
cd robotic-pvc-cooling-demo
python -m venv .venv
~~~

Activate with `.venv\Scripts\Activate.ps1` in PowerShell or `source .venv/bin/activate` on Linux or macOS. Then run

~~~sh
python -m pip install -r requirements.txt
python -m unittest discover -s tests -v
python -m streamlit run app.py --server.port 8502
~~~

Open [localhost:8502](http://localhost:8502). The tests cover all six controller pairs, cooling permissions, timeout, session isolation and reset.

## Project structure

~~~text
app.py                 Streamlit entry point and three tabs
.streamlit/            Headless server settings and theme
configs/               Robot dimensions and controller settings
models/                Nonlinear robot and two-zone thermal plants
control/               Motion, thermal MPC, PLC and IPC logic
simulation/            Scheduler, cell geometry, motion and replay recording
ui/                    Overview, cycle controls and model explanations
  figures/             Architecture, geometry and feedback diagram
  viewer/              Local WebGL component, playback and Three.js notice
tests/                 Simulation and Streamlit regression tests
requirements.txt       Runtime dependencies
~~~

The UI calls `simulation.cycle.simulate` for each run. Each call builds a fresh cell and returns a summary plus playback frames. The simulation and control modules run without Streamlit.

## Streamlit Community Cloud

Choose repository **deng0529/robotic-pvc-cooling-demo**, branch **main**, main file **app.py** and Python **3.12** in advanced settings. The root requirements file supplies the runtime packages.

The bundled viewer includes Three.js under the [MIT license](ui/viewer/THREE-LICENSE.txt).
