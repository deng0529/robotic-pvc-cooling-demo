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


def network_labels():
    st.markdown(
        ":violet[**OPC UA over Industrial Ethernet LAN**] · Operator station, PLC and industrial computer (IPC)  \n"
        ":blue[**Dedicated EtherCAT fieldbus**] · IPC, servo drives, fan drive and sensor I/O"
    )


@st.dialog("Communication and timing", width="large")
def show_communication():
    st.write("The proposed cell uses two networks. The PLC coordinates the cycle and the industrial "
             "computer (IPC) runs the motion and cooling controllers.")
    supervisory, field = st.columns(2)
    with supervisory:
        st.markdown(":violet[**OPC UA over Industrial Ethernet LAN**]")
        st.write("The Ethernet local area network (LAN) connects the operator station, PLC and IPC. "
                 "OPC UA defines how they exchange information. The PLC sends a zone target and permission "
                 "to move or cool. The IPC reports position, temperatures and faults.")
    with field:
        st.markdown(":blue[**Dedicated EtherCAT fieldbus**]")
        st.write("EtherCAT is an industrial Ethernet protocol for precisely timed device communication. "
                 "The IPC sends torque commands to the servo drives and a speed request to the fan drive. "
                 "It receives joint positions and temperature readings through the drives and input modules.")
    st.subheader("Timing requirements", anchor=False)
    st.markdown("The **update interval** tells you how often a task runs. A **time limit** tells you "
                "when the controller rejects data or stops a task.")
    st.markdown("""
| Function | Proposed connection | Update interval | Time limit or check in the demo |
|:--|:--|:--|:--|
| Joint control and encoder feedback | IPC ↔ servo drives via EtherCAT | 10 ms during travel | Allow 15 s to settle at each destination. |
| PLC commands and IPC status | PLC ↔ IPC via OPC UA | 50 ms | A heartbeat age of 500 ms triggers a fault. |
| Temperature readings | Sensors → IPC via EtherCAT I/O | 1 s | Readings older than 1 s inhibit operation. |
| Cooling MPC | Computed inside the IPC | 10 s while enabled | Solver limit of 1 s. The IPC also checks a 2 s result deadline. |
| Fan speed request | IPC → fan drive via EtherCAT | 10 s while enabled | Loss of permission forces zero speed without waiting for the next update. |
| Operator display (HMI) | Operator station ↔ controllers via OPC UA | No fixed interval | Browser playback runs independently of control timing. |
""")
    st.caption("These are application timings. The demo models communication in software. "
               "Actual network cycle times, delays and jitter must be verified on hardware.")



@st.dialog("Cell architecture", width="large")
def show_architecture():
    network_labels()
    st.image(str(UI / "architecture.png"), width="stretch",
             alt="Signal paths between the supervisory PLC, industrial computer, drives and sensors")


def reset_cycle():
    session.arm = ARMS[0]
    session.cooling = next(iter(MODES))
    session.pop("recording", None)
    session.show_result = False


session.setdefault("show_result", False)
st.title(TITLE, anchor=False)
overview, demo, theory = st.tabs(["Cell Overview", "Run the Demo", "Models & Control"])

with overview:
    st.markdown("A virtual programmable logic controller (PLC) coordinates each visit. "
                "A two-joint arm moves the nozzle over the PVC. Once the arm settles, "
                "the cooling controller adjusts fan speed to bring both zones to **35 °C or below**.")
    left, right = st.columns([2, 3], gap="small")
    with left:
        st.subheader("Nozzle position", anchor=False)
        st.image(str(UI / "geometry.png"), width="stretch",
                 alt="Top and side views of the two links and nozzle above the PVC fixture")
        st.markdown("**Top view** · The two joints rotate to reach each cooling zone.  \n"
                    "**Side view** · The nozzle stays at a fixed height and directs air down onto the PVC.")
        st.info("Open **Run the Demo** above, choose your controllers and press **Run Cycle**.")
    with right:
        with st.container(horizontal=True, vertical_alignment="center"):
            st.subheader("Cell architecture", anchor=False, width="stretch")
            if st.button("Enlarge diagram", icon=":material/zoom_in:"):
                show_architecture()
            if st.button("Communication explained", icon=":material/lan:"):
                show_communication()
        st.image(str(UI / "architecture.png"), width="stretch",
                 alt="The PLC exchanges commands and feedback with the industrial computer, sensors and drives.")
        network_labels()

with demo:
    st.caption("Zone 1 starts at 65 °C · Zone 2 at 70 °C · Air at 22 °C · Target ≤ 35 °C · Maximum gap 3 °C")
    a, b, c, reset = st.columns([3, 4, 1.8, 1.2], vertical_alignment="bottom")
    arm = a.selectbox("Arm controller", ARMS, key="arm")
    cooling = b.selectbox("Cooling controller", list(MODES), key="cooling")
    reset.button("Reset", width="stretch", on_click=reset_cycle,
                 help="Restore the default controllers and starting pose. Keep the comparison table.")
    if c.button("Run Cycle", type="primary", width="stretch", icon=":material/play_arrow:"):
        with st.spinner("Simulating the PLC, arm and cooling cycle…"):
            row, session.recording = simulate(arm, cooling)
        session.show_result = True
        session.number += 1
        session.history = [{"Run": session.number, **row}, *session.history[:5]]
    if "recording" not in session:
        _, session.recording = simulate(arm, cooling, run=False)
    viewer(data=session.recording, key=f"replay_{session.number}_{session.show_result}")
    st.caption("Drag to rotate · Scroll to zoom · Restore view returns the camera to its starting angle. "
               "Travel plays at 1× and cooling at 80×. Reset keeps your comparison history.")
    if session.show_result:
        row = session.history[0]
        st.markdown(f"**Run {session.number} · {row['Outcome']}**　{row['Arm']} · {row['Cooling']}")
        if row["Outcome"] != "Complete":
            st.error(row["Reason"] + " · The cycle ended before both limits were met.")
        fields = [("Cycle time", "Time (s)", "s"), ("Fan energy (estimate)", "Est. Wh", "Wh"),
                  ("Final Zone 1", "Z1 (°C)", "°C"), ("Final Zone 2", "Z2 (°C)", "°C"),
                  ("Temperature gap", "Gap (°C)", "°C")]
        for col, (label, key, unit) in zip(st.columns(5), fields):
            col.metric(label, f"{row[key]:g} {unit}")
    st.subheader("Session comparison", anchor=False)
    if session.history:
        st.dataframe(session.history, hide_index=True, alt="Last six cycles, newest first, with outcomes, fan energy and final temperatures")
        st.caption("Estimated fan energy integrates 200 W × applied speed³. It excludes the robot and electronics.")
    else:
        st.caption("Your last six results will appear here for this browser session.")

with theory:
    st.caption("Arm and permission checks every 10 ms · PLC scan every 50 ms · Temperature samples every 1 s · Fan decisions every 10 s")
    with st.expander("Robot and Motion Control"):
        st.markdown("#### Two-joint arm · nonlinear model")
        st.write("The PLC selects a nozzle destination. The motion planner converts it into reference joint angles, "
                 "speeds and accelerations. The motion controller uses joint feedback to calculate two motor torques.")
        st.markdown("**Plant input** · Shoulder and elbow torques in N·m. Each is limited to ±10 N·m.  \n"
                    "**State** · Two joint angles q in radians and their angular speeds in rad/s.  \n"
                    "**Outputs** · Joint angles and the nozzle coordinates p in metres. The controller also uses the model's joint speeds.")
        st.latex(r"x=[q^\top,\dot q^\top]^\top,\qquad M(q)\ddot q+c(q,\dot q)+F\dot q=\tau")
        st.latex(r"M=\begin{bmatrix}a+2b\cos q_2&d+b\cos q_2\\d+b\cos q_2&d\end{bmatrix},\quad c=b\sin q_2\begin{bmatrix}-2\dot q_1\dot q_2-\dot q_2^2\\\dot q_1^2\end{bmatrix}")
        st.write("M describes inertia and coupling between joints. The constants a, b and d come from link masses, "
                 "lengths and inertias. The vector c describes velocity effects and F is viscous friction. "
                 "The arm moves horizontally at a fixed height.")
        st.latex(r"p=0.50\,v(q_1)+0.40\,v(q_1+q_2),\qquad v(\theta)=[\cos\theta,\sin\theta]^\top")
        st.markdown("#### What happens every 10 ms")
        st.write("During travel the controller samples the state, computes torque and holds it for 0.01 s. "
                 "The plant advances with fourth-order Runge–Kutta (RK4). Both controllers use this nonlinear plant.")
        st.latex(r"x_{k+1}=\mathrm{RK4}_{0.01}(f,x_k,\mathrm{clip}(\tau_k,-10,10))")
        st.markdown("#### Local model for both controllers")
        st.write("Linearisation lets us study small tracking errors around a stationary pose. "
                 "Discretisation describes what changes between two samples when torque is held constant. "
                 "The equations below describe local behaviour near a fixed target, before torque saturation.")
        st.latex(r"M_*=M(q_*),\quad \delta\dot x=A\delta x+B\delta\tau,\quad \delta y=[I\;\;0]\delta x")
        st.latex(r"A=\begin{bmatrix}0&I\\0&-M_*^{-1}F\end{bmatrix},\quad B=\begin{bmatrix}0\\M_*^{-1}\end{bmatrix}")
        st.write("At rest, the velocity coupling has zero first derivative. The output y is the pair of encoder angles. "
                 "A zero-order hold gives these sampled plant matrices for either controller.")
        st.latex(r"A_d=e^{0.01A},\quad B_d=\int_0^{0.01} e^{As}B\,ds,\quad \delta x_{k+1}=A_d\delta x_k+B_d\delta\tau_k")
        st.markdown("#### Independent PD")
        st.write("Each motor responds to its own position and speed errors. The diagonal gains use the diagonal "
                 "inertia J at the initial pose (45°, −60°). Mechanical coupling still acts through the plant.")
        st.latex(r"e=q_r-q,\quad \dot e=\dot q_r-\dot q,\quad \tau=K_Pe+K_D\dot e,\quad K_P=16J,\quad K_D=8J-F")
        st.markdown("**Local continuous and sampled models** · With a fixed reference, an increase in angle or speed reduces torque.")
        st.latex(r"L_{\rm PD}=[-K_P\;\;-K_D],\qquad \delta\dot x=(A+BL_{\rm PD})\delta x")
        st.latex(r"\delta x_{k+1}=(A_d+B_dL_{\rm PD})\delta x_k")
        st.markdown("#### Computed torque")
        st.write("This controller uses the planned acceleration and estimates the torque needed to overcome "
                 "inertia, coupling and friction. Hats denote the controller's model.")
        st.latex(r"\tau=\hat M(q)(\ddot q_r+16e+8\dot e)+\hat c(q,\dot q)+\hat F\dot q")
        st.markdown("**Local continuous and sampled models** · For a fixed target, the friction compensation appears in the speed feedback.")
        st.latex(r"L_{\rm CT}=[-16\hat M_*\;\;\hat F-8\hat M_*],\qquad \delta\dot x=(A+BL_{\rm CT})\delta x")
        st.latex(r"\delta x_{k+1}=(A_d+B_dL_{\rm CT})\delta x_k")
        st.write("With a perfect model and continuous feedback, each joint ideally follows the error equation below. "
                 "The 10 ms hold and torque limits can change that response during motion.")
        st.latex(r"\ddot e+8\dot e+16e=0")

    with st.expander("Thermal Model"):
        st.markdown("#### Two coupled PVC zones")
        st.markdown("**Controlled input** · Applied fan speed u from 0 to 1.  \n"
                    "**Other inputs** · Nozzle position p from the robot and air temperature from S5.  \n"
                    "**State and outputs** · Zone temperatures in °C, sampled by S3 and S4 every second.")
        st.latex(r"x=y=[T_1,T_2]^\top,\qquad w_i(p)=\exp\left(-\frac{\|p-p_i\|^2}{2(0.25\,{\rm m})^2}\right)")
        st.latex(r"C_i\dot T_i=k(T_j-T_i)-S_i(h_0+d\,u w_i)(T_i-T_{\rm air}),\quad j\ne i")
        st.write("Heat flows from the hotter zone to the cooler zone through conductance k. Each zone has heat capacity Cᵢ "
                 "and exposed area Sᵢ. Natural convection h₀ continues with the fan off. The fan adds cooling in proportion "
                 "to speed and proximity to the zone centre. Doubling the speed has more effect when the PVC is hotter.")
        st.markdown("#### Plant update · 1 second")
        st.write("The plant averages 100 exposure samples taken 10 ms apart, then uses a forward Euler step. "
                 "It keeps the nonlinear product of fan speed and temperature difference.")
        st.latex(r"\bar z_i=\frac1{100}\sum_{m=1}^{100}u_m w_i(p_m)")
        st.latex(r"T_i[n+1]=T_i[n]+\frac{1\,{\rm s}}{C_i}\left[k(T_j[n]-T_i[n])-S_i(h_0+d\bar z_i)(T_i[n]-T_{\rm air})\right]")
        st.markdown("#### Prediction model · 10 seconds")
        st.write("MPC needs a linear relationship between future fan settings and predicted temperatures to solve a "
                 "quadratic program. It approximates the product around temperatures x̄ and speed ū at a chosen nozzle position. "
                 "The constant g keeps the predicted rate correct at that point. The plant uses k, h₀, d = 6, 8, 52. "
                 "The predictor uses fitted values of approximately 5.919, 8.095 and 51.824.")
        st.latex(r"l_i=S_i(h_0+d\,\bar u w_i),\quad A_{ii}=-(k+l_i)/C_i,\quad A_{ij}=k/C_i\;(j\ne i)")
        st.latex(r"B_i=-S_i d\, w_i(\bar T_i-T_{\rm air})/C_i,\quad g_i=l_iT_{\rm air}/C_i-B_i\bar u")
        st.latex(r"\dot x=Ax+Bu+g,\qquad y=Ix")
        st.write("Each planned speed is held for 10 s. The matrix exponential converts the continuous approximation "
                 "to an exact sampled model for that hold interval. The actual plant still updates every second.")
        st.latex(r"\begin{bmatrix}A_d&B_d&g_d\\0&1&0\\0&0&1\end{bmatrix}=\exp\left(10\begin{bmatrix}A&B&g\\0&0&0\\0&0&0\end{bmatrix}\right)")
        st.latex(r"x_{j+1}=A_dx_j+B_du_j+g_d")

    with st.expander("Cooling Controllers"):
        st.markdown("#### Who controls the fan?")
        st.write("The PLC selects the zone and grants cooling permission after the nozzle settles. "
                 "The industrial computer (IPC) uses the selected controller to request a fan speed every 10 s. "
                 "The drive applies that request within its limits. Both MPC variants use the matrices derived under Thermal Model.")
        st.markdown("#### Fixed Linear MPC")
        st.write("Linearise once at 65 and 70 °C, 50% fan speed, the midpoint of the zones and 22 °C air. "
                 "The coefficients stay fixed across visits. Each prediction starts from the latest two measurements.")
        st.latex(r"\dot x=A_f x+B_f u+g_f,\qquad x_{j+1}=A_{d,f}x_j+B_{d,f}u_j+g_{d,f}")
        st.markdown("#### Successive-Linearisation MPC")
        st.write("At decision k, linearise again using the latest temperatures, previous applied speed, settled nozzle "
                 "position and measured air temperature. Hold these coefficients across the prediction horizon and "
                 "rebuild them at the next decision. This captures how fan effectiveness changes as the PVC cools.")
        st.latex(r"\dot x=A_kx+B_ku+g_k,\qquad x_{j+1}=A_{d,k}x_j+B_{d,k}u_j+g_{d,k}")
        st.markdown("#### Optimisation shared by both MPC controllers")
        st.write("Plan 60 settings over 600 s. Predict both zones, track the active zone a and apply only the first setting. "
                 "The three terms penalise temperature error, fan effort and speed changes. The PLC checks the final gap. "
                 "Below, Aⱼ, Bⱼ and gⱼ denote the selected discrete coefficients.")

        st.markdown("**Minimise**")
        st.latex(r"\sum_{j=0}^{59}\left[\left(\frac{T_{a,j+1}-35}{10}\right)^2+0.05u_j^2+0.2(\Delta u_j)^2\right]")
        st.markdown("**Subject to**")
        st.latex(r"x_0=[T_1,T_2]^\top,\quad x_{j+1}=A_jx_j+B_ju_j+g_j")
        st.latex(r"0\le u_j\le1,\quad \Delta u_j=u_j-u_{j-1},\quad |\Delta u_j|\le0.15")
        st.latex(r"T_{a,0}>35\ \Longrightarrow\ u_0\ge\min(0.15,u_{-1}+0.15)")
        st.write("Here u₋₁ is the last applied speed. The prediction assumes permission throughout the current visit. "
                 "Loss of permission overrides the ramp and forces the fan off.")
        st.markdown("#### Thermostat · ON or OFF")
        st.write("The industrial computer (IPC) reads the active zone every 10 s while cooling is permitted. "
                 "Each new visit starts OFF. Two thresholds prevent rapid switching near the target.")
        st.latex(r"u_{\rm request}=\begin{cases}0.80&T_a>35.5^\circ C\\0&T_a\le35^\circ C\\u_{\rm request,previous}&35<T_a\le35.5^\circ C\end{cases}")
        st.write("The PLC decides when cooling is allowed. It can end a visit as soon as fresh feedback "
                 "shows the target has been reached, even between controller updates. "
                 "Both MPC and thermostat send their requests through the same variable-frequency drive (VFD). "
                 "While enabled it changes speed by at most 15 percentage points per update. "
                 "When permission is withdrawn the applied speed drops immediately to zero.")
    with st.expander("PLC Sequence"):
        st.write("The PLC supervises the cycle every 50 ms. It sends the target and permissions to the IPC, "
                 "which runs the arm and fan controllers and reports position, temperatures and faults.")
        st.markdown("1. **Readiness** — Check part presence, fixture readiness, valid inputs and communications.\n"
                    "2. **Position** — Move to Zone 1 with airflow inhibited. At the end of the path, stay within 1 mm at joint speeds ≤ 0.01 rad/s for 0.25 s.\n"
                    "3. **Cool** — Permit airflow while position and feedback remain valid.\n"
                    "4. **Verify** — Visit the hotter zone if needed. If both are cool enough, wait with the fan off for the gap to close.\n"
                    "5. **Complete** — Both zones must be at or below 35 °C and within 3 °C of each other.")
        st.write("The PLC scans every 50 ms. Stale feedback, lost position, controller errors or the 1,800 s timeout "
                 "can cause a fault. The fan is inhibited and the run is marked incomplete.")
