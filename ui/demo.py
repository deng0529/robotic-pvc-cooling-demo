"""Run one independent cycle and keep the latest six results per session."""
import streamlit as st

from simulation.cycle import ARMS, MODES, simulate
from ui import VIEWER

viewer = st.components.v2.component(
    "cell_replay", html=(VIEWER / "integrated.html").read_text("utf8"),
    js=(VIEWER / "integrated.min.js").read_text("utf8").replace("export{hx as default};", "")
    + "\n" + (VIEWER / "playback.js").read_text("utf8"),
)


def reset_cycle():
    session = st.session_state
    session.arm = ARMS[0]
    session.cooling = next(iter(MODES))
    session.pop("recording", None)
    session.show_result = False

def render():
    session = st.session_state
    session.setdefault("history", [])
    session.setdefault("number", 0)
    session.setdefault("show_result", False)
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
