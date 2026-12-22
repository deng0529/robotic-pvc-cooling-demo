"""Cell diagrams and communication notes."""
import streamlit as st

from ui import FIGURES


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
    st.image(str(FIGURES / "architecture.png"), width="stretch",
             alt="Signal paths between the supervisory PLC, industrial computer, drives and sensors")


def render():
    st.markdown("A virtual programmable logic controller (PLC) coordinates each visit. "
                "A two-joint arm moves the nozzle over the PVC. Once the arm settles, "
                "the cooling controller adjusts fan speed to bring both zones to **35 °C or below**.")
    left, right = st.columns([2, 3], gap="small")
    with left:
        st.subheader("Nozzle position", anchor=False)
        st.image(str(FIGURES / "geometry.png"), width="stretch",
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
        st.image(str(FIGURES / "architecture.png"), width="stretch",
                 alt="The PLC exchanges commands and feedback with the industrial computer, sensors and drives.")
        network_labels()
