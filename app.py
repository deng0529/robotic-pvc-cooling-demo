from pathlib import Path

import streamlit as st

from cycle import ARMS, MODES, simulate

TITLE = "Robotic PVC Cooling with Model Predictive Control"
UI = Path(__file__).resolve().parent / "ui"
st.set_page_config(page_title=TITLE, layout="wide")
viewer = st.components.v2.component(
    "cell_replay", html=(UI / "integrated.html").read_text("utf8"),
    js=(UI / "integrated.min.js").read_text("utf8").replace("export{hx as default};", "")
    + "\n" + (UI / "playback.js").read_text("utf8"),
)
session = st.session_state
session.setdefault("history", [])
session.setdefault("number", 0)
st.badge("Simulation", color="green")
st.title(TITLE, anchor=False)
overview, demo, theory = st.tabs(["Cell Overview", "Run the Demo", "Models & Control"])

with overview:
    st.markdown("A virtual programmable logic controller (PLC) coordinates each visit. "
                "A two-joint arm moves the nozzle over the PVC. Once the arm settles, "
                "the cooling controller adjusts fan speed to bring both zones to **35 °C or below**.")
    st.info("Open **Run the Demo** above, choose your controllers and press **Run Cycle** to watch the nozzle move.")
    left, right = st.columns([1.35, 1], gap="large")
    with left:
        st.subheader("Nozzle position", anchor=False)
        st.image(str(UI / "geometry.png"), width="stretch",
                 alt="Top and side views of the two links and nozzle above the PVC fixture")
        st.markdown("**Top view** · The two joints rotate to reach each cooling zone.  \n"
                    "**Side view** · The nozzle stays at a fixed height and directs air down onto the PVC.")
    with right:
        st.subheader("Cell architecture", anchor=False)
        st.image(str(UI / "architecture.png"), width="stretch",
                 alt="The PLC exchanges commands and feedback with the industrial computer, sensors and drives.")
        st.write("Sensors report position and temperature. The industrial computer controls motion and fan speed. "
                 "The PLC checks the feedback before allowing air to flow.")

with demo:
    st.caption("Zone 1 starts at 65 °C · Zone 2 at 70 °C · Air at 22 °C · Target ≤ 35 °C · Maximum gap 3 °C")
    a, b, c = st.columns([3, 4, 2], vertical_alignment="bottom")
    arm = a.selectbox("Arm controller", ARMS)
    cooling = b.selectbox("Cooling controller", list(MODES))
    if c.button("Run Cycle", type="primary", width="stretch", icon=":material/play_arrow:"):
        with st.spinner("Simulating the PLC, arm and cooling cycle…"):
            row, session.recording = simulate(arm, cooling)
        session.number += 1
        session.history = [{"Run": session.number, **row}, *session.history[:5]]
    if "recording" not in session:
        _, session.recording = simulate(arm, cooling, run=False)
    scene, summary = st.columns([2, 1], gap="medium")
    with scene:
        viewer(data=session.recording, key=f"replay_{session.number}")
        st.caption("Drag to rotate · Scroll to zoom · Gold ring marks the destination · Cyan shows airflow. "
                   "Replay uses real-time travel and 80× cooling. The clock shows simulated seconds.")
    with summary:
        if session.history:
            row = session.history[0]
            st.subheader(f"Run {session.number} · {row['Outcome']}", anchor=False)
            st.caption(f"{row['Arm']} · {row['Cooling']}")
            if row["Outcome"] == "Complete":
                st.success(row["Reason"])
            else:
                st.error(row["Reason"] + " · The cycle ended before both limits were met.")
            for label, key, unit in [
                ("Cycle time", "Time (s)", "s"), ("Fan energy · simulation estimate", "Est. Wh", "Wh"),
                ("Final Zone 1", "Z1 (°C)", "°C"), ("Final Zone 2", "Z2 (°C)", "°C"),
                ("Temperature gap", "Gap (°C)", "°C")]:
                st.markdown(f"**{row[key]:g} {unit}**　{label}")
            st.caption("Choose another controller and run again to compare the same starting conditions.")
        else:
            st.subheader("What to watch", anchor=False)
            st.markdown("**1　Position**  \nThe arm moves to Zone 1 with the fan off.\n\n"
                        "**2　Cool**  \nWatch the applied fan speed and both temperatures as the nozzle changes zones.\n\n"
                        "**3　Verify**  \nThe PLC checks both temperatures and their difference. The cycle times out after 1,800 s.")
    st.subheader("Session comparison", anchor=False)
    if session.history:
        st.dataframe(session.history, hide_index=True, alt="Last six cycles, newest first, with outcomes, fan energy and final temperatures")
        st.caption("Estimated fan energy integrates 200 W × applied speed³. It excludes the robot and electronics.")
    else:
        st.caption("Your last six results will appear here for this browser session.")

with theory:
    with st.expander("Robot and Motion Control"):
        st.write("The shoulder and elbow angles determine the nozzle position in the horizontal plane. "
                 "The two links share inertia, so moving one joint can disturb the other.")
        st.latex(r"p=\ell_1 v(q_1)+\ell_2 v(q_1+q_2),\quad v(a)=[\cos a,\sin a]^\top")
        st.latex(r"M(q)\ddot q+c(q,\dot q)+F\dot q=\tau,\qquad e=q_r-q")
        st.markdown("**Independent PD** corrects each joint's angle and velocity errors separately.")
        st.latex(r"\tau_{\rm PD}=K_P e+K_D\dot e")
        st.markdown("**Computed torque** uses model estimates to account for inertia, velocity coupling and friction. "
                    "Both controllers limit each joint to ±10 N·m and update every 10 ms.")
        st.latex(r"\tau_{\rm CT}=\hat M(q)(\ddot q_r+K_a e+K_v\dot e)+\hat c(q,\dot q)+\hat F\dot q")
    with st.expander("Thermal Model"):
        st.write("Heat passes between the two zones and escapes to the air. The fan has its strongest effect "
                 "under the nozzle. Its influence falls with distance from each zone centre.")
        st.latex(r"w_i(p)=\exp\left(-\frac{\|p-p_i\|^2}{2(0.25\,{\rm m})^2}\right)")
        st.latex(r"C_i\dot T_i=k(T_j-T_i)-A_i(h_0+d\,\overline{u w_i})(T_i-T_a),\quad j\ne i")
        st.write("C is heat capacity, A is exposed area and k couples the zones. Natural cooling uses h₀. "
                 "Forced cooling adds d times the mean exposure over each one-second model step. "
                 "Exposure combines nozzle position with applied fan speed u from 0 to 1.")
    with st.expander("Cooling Controllers"):
        st.write("Every 10 s, MPC plans 60 fan settings and applies the first. It predicts both temperatures "
                 "but scores tracking error only for the active zone a. The PLC checks the final gap.")
        st.markdown("**Minimise**")
        st.latex(r"\sum_{j=0}^{59}\left[\left(\frac{T_{a,j+1}-35}{10}\right)^2+0.05u_j^2+0.2(\Delta u_j)^2\right]")
        st.markdown("**Subject to**")
        st.latex(r"x_0=[T_1,T_2]^\top,\quad x_{j+1}=A_jx_j+B_ju_j+g_j")
        st.latex(r"0\le u_j\le1,\quad \Delta u_j=u_j-u_{j-1},\quad |\Delta u_j|\le0.15")
        st.latex(r"T_{a,0}>35\ \Longrightarrow\ u_0\ge\min(0.15,u_{-1}+0.15)")
        st.write("Here u₋₁ is the last applied speed. The prediction assumes permission throughout the current visit. "
                 "Loss of permission overrides the ramp and forces the fan off.")
        st.markdown("**Fixed Linear MPC** uses one model at 65 and 70 °C, 50% speed, the midpoint of the zones and 22 °C air.\n\n"
                    "**Successive-Linearisation MPC** rebuilds the model at each update using measured temperatures, "
                    "the last speed, current nozzle position and ambient air. Both discretise the affine model over 10 s.\n\n"
                    "**Thermostat** requests 80% above 35.5 °C and OFF at or below 35 °C. Between thresholds it holds its state. "
                    "The same variable-frequency drive (VFD) limits enabled speed changes to 15 percentage points per update.")
    with st.expander("PLC Sequence"):
        st.markdown("1. **Readiness** — Check interlocks, input validity and communications.\n"
                    "2. **Position** — Move to Zone 1 with airflow inhibited. Confirm the settled pose.\n"
                    "3. **Cool** — Permit airflow while position and feedback remain valid.\n"
                    "4. **Verify** — Visit the hotter zone if needed. If both are cool enough, wait with the fan off for the gap to close.\n"
                    "5. **Complete** — Both zones must be at or below 35 °C and within 3 °C of each other.")
        st.write("The PLC scans every 50 ms. Stale feedback, lost position, controller errors or the 1,800 s timeout "
                 "can cause a fault. The fan is inhibited and the run is marked incomplete.")
