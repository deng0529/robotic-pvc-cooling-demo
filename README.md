# Robotic PVC Cooling with Model Predictive Control

A headless Streamlit simulation of a two-joint arm, a virtual PLC and two thermally coupled PVC zones. No hardware or external files are required. Use Python 3.12 (tested with 3.12.12) and a WebGL 2 browser for the 3D replay.

## Local launch

From this directory in PowerShell, create the environment once.

    py -3.12 -m venv .venv
    .\.venv\Scripts\python.exe -m pip install -r requirements.txt

Start the app and visit http://localhost:8502. Change 8502 to 8501 if available.

    .\.venv\Scripts\python.exe -m streamlit run app.py --server.address 127.0.0.1 --server.port 8502

## Streamlit Community Cloud

After review, push the demo repository alone to GitHub as robotic-pvc-cooling-demo. Create a Community Cloud app from your-account/robotic-pvc-cooling-demo, branch main, file app.py. Select Python 3.12 in advanced settings. No secrets are needed.

## Comparing runs

Open Run the Demo and select Run Cycle. All combinations start at 65 and 70 °C in 22 °C air, visiting Zone 1 first. The simulator uses a 10 ms motion clock, 50 ms PLC scans, one-second thermal updates and ten-second control intervals. Batch mode solves MPC synchronously. The fitted model parameters are frozen in cycle.py. Playback speed only changes how quickly recorded states are shown. Fan energy is a simulation estimate based on a 200 W cubic fan law.

The last six results belong to one Streamlit session. Refreshing the browser can clear them. Incomplete runs include the PLC reason and measurements at shutdown.

The bundled 3D viewer uses Three.js under the MIT license (ui/THREE-LICENSE.txt).
