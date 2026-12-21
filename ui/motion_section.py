"""The robot model and its sampled control loop, for the Models & Control tab."""
from pathlib import Path

import streamlit as st

from control.motion import Task


def design_notes():
    st.markdown("#### 1 · Where do the robot parameters come from?")
    st.write("The hat means the controller’s nominal value. In this demo we specified the mechanical "
             "parameters in advance. We used neither experimental robot identification nor machine learning. "
             "The plant and controller have separate parameter sets with identical values.")
    st.latex(r"\hat M(q)=M_p(q),\qquad \hat c(q,\dot q)=c_p(q,\dot q),\qquad \hat F=F_p")
    st.write("The controller calculates the inertia matrix M̂ and velocity-dependent torque vector ĉ from "
             "link geometry, masses, centres of mass and moments of inertia. F̂ contains the assumed viscous "
             "friction coefficients. A change in pose changes M̂ even when the physical parameters stay fixed.")
    st.markdown("**Example** · For a uniform slender link, the moment of inertia about its centre is "
                "I = mL²/12. A 2 kg link of length 0.50 m gives 0.04167 kg·m², matching the first link in this demo.")
    st.markdown("**On a real arm**, start with CAD mass properties, measured payload and drive specifications. "
                "To refine the estimates, record joint motion and torque over varied trajectories. "
                "Fit the identifiable combinations of inertia and friction parameters by least squares, "
                "then check predicted torque against measurements on different trajectories.")
    st.latex(r"\tau_k \approx Y(q_k,\dot q_k,\ddot q_k)\theta,\qquad \hat\theta=\arg\min_\theta\sum_k\|\tau_k-Y_k\theta\|_2^2")
    st.caption("Y is calculated from measured motion. θ collects the unknown parameter combinations. "
               "Machine learning could model remaining errors, but this fit does not require it. "
               "The current comparison does not test changes in payload or friction.")

    st.markdown("#### 2 · How do we choose the response speed and damping?")
    st.write("The engineer chooses the desired closed-loop natural frequency ωₙ and damping ratio ζ. "
             "These settings specify how quickly tracking errors should decay and how much oscillation is acceptable. "
             "Both controllers use ωₙ = 4 rad/s and ζ = 1. They are adjustable in the motion configuration.")
    st.latex(r"\ddot e+2\zeta\omega_n\dot e+\omega_n^2e=0\quad\Rightarrow\quad\ddot e+8\dot e+16e=0")
    st.markdown("**Example design choice** · For a step from rest, critical damping (ζ = 1) avoids overshoot "
                "in the ideal second-order model. To settle within 2% in about 1.5 s, solve for the desired frequency.")
    st.latex(r"(1+\omega_n t_s)e^{-\omega_n t_s}=0.02,\qquad \omega_n\approx 5.83/1.5=3.89\ {\rm rad/s}")
    st.write("Rounding to 4 rad/s gives an ideal settling time of about 1.46 s. This illustrates one way to "
             "choose the setting. Actual travel time also depends on the planned path, joint coupling and torque limits.")
    st.markdown("**Practical tuning** · Doubling ωₙ quadruples the proportional acceleration gain. Check the resulting "
                "torque against ±10 N·m, then test overshoot, tracking error, settling and sensitivity to payload changes "
                "at the 10 ms sample period. Reduce the frequency or adjust damping if the response is unacceptable.")

    st.markdown("#### 3 · Is computed torque also PD control?")
    st.write("Yes. Both use position error e and velocity error ė. Independent PD converts those errors into "
             "motor torque. In computed torque, the proportional gain Kₐ and derivative gain Kᵥ produce an "
             "acceleration correction. Inverse dynamics converts the corrected acceleration into motor torque.")
    st.latex(r"\tau_{\rm PD}=\underbrace{K_Pe+K_D\dot e}_{\text{torque correction}}")
    st.latex(r"\tau_{\rm CT}=\hat M(q)\left(\ddot q_r+\underbrace{K_a e+K_v\dot e}_{\text{acceleration correction}}\right)+\hat c(q,\dot q)+\hat F\dot q")
    st.markdown("""
| Design choice | Independent PD | Computed torque |
|---|---|---|
| Proportional gain | 16J in N·m/rad | 16I in 1/s² |
| Derivative gain | 8J − F̂ in N·m·s/rad | 8I in 1/s |
| Inertia | Fixed diagonal approximation J | Full inertia matrix at the current pose |
| Friction | Included in the derivative gain | Compensated at each sample |
| Planned acceleration | Unused | Added as feedforward |
""")
    st.write("J contains the two nominal joint inertias at the initial pose. I is the identity matrix. "
             "For a fixed target, reference velocity and acceleration are zero. Replace M̂ by J, neglect ĉ "
             "and use the fact that joint velocity equals the negative velocity error. Computed torque then reduces to")
    st.latex(r"\tau=J(16e+8\dot e)-\hat F\dot e=16Je+(8J-\hat F)\dot e")
    st.write("These are exactly the independent PD gains used here. During a move, the full computed torque "
             "controller also accounts for changing inertia, joint coupling and planned acceleration.")




def motion_section():
    st.markdown("#### Closed-loop control of the two-joint arm")
    st.write("The PLC selects a zone. The motion planner turns that destination into a sequence of joint angles, "
             "velocities and accelerations. Every 10 ms during travel, the controller compares the plan with the "
             "current joint state and calculates a torque for each motor.")
    with st.columns([1, 6, 1], gap=None)[1]:
        st.image(str(Path(__file__).with_name("motion_loop.svg")), width="stretch",
                 alt="The controller sends limited torques to the nonlinear arm model. Joint angles and speeds feed back into the controller.")
    st.caption("Figure 1. The feedback loop runs at 100 Hz during a move. The controller subtracts the measured "
               "angles and speeds from their references. Only computed torque uses the planned acceleration.")
    with st.expander("Model assumptions, tuning and the PD feedback in both controllers", expanded=False):
        design_notes()
    left, right = st.columns(2, gap="large")
    with left:
        st.markdown("**Controller · What torque should we apply?**")
        st.write("Independent PD uses a simplified inertia and friction model to set fixed gains before motion. "
                 "Computed torque evaluates the full nominal model at every sample to compensate for coupling and friction.")
    with right:
        st.markdown("**Plant · How does the arm respond?**")
        st.write("The nonlinear plant represents the physical robot. It receives the limited torques and returns "
                 "new angles and speeds. Forward kinematics converts those angles into the nozzle position.")
    st.markdown("**Current assumption** · The plant and controller use separate robot models with matching masses, "
                "geometry and friction. The plant remains mechanically coupled even when PD treats the joints independently.")
    st.markdown("**Where the maths fits** · RK4 advances the nonlinear plant. For a separate local stability analysis, "
                "we linearise the dynamics at rest and then discretise that linear model with a zero-order hold.")
    if st.button("Explore the models and gain derivations", icon=":material/functions:"):
        motion_details()


@st.dialog("Robot dynamics and controller design", width="large")
def motion_details():
    task = Task()
    plant, pd, ct, analysis = st.tabs(["Plant & RK4", "Independent PD", "Computed torque", "Linearisation & sampling"])
    with plant:
        st.markdown("#### 1 · Represent the physical robot")
        st.write("The subscript p identifies plant quantities. The two horizontal links rotate about vertical axes, "
                 "so gravity contributes no joint torque. Each motor applies a torque in N·m. Angles are in radians.")
        st.latex(r"M_p(q)\ddot q+c_p(q,\dot q)+F_p\dot q=\tau,\qquad x=[q_1,q_2,\dot q_1,\dot q_2]^\top")
        st.latex(r"M_p=\begin{bmatrix}a+2b\cos q_2&d+b\cos q_2\\d+b\cos q_2&d\end{bmatrix},\qquad c_p=b\sin q_2\begin{bmatrix}-2\dot q_1\dot q_2-\dot q_2^2\\\dot q_1^2\end{bmatrix}")
        st.write("Mₚ couples the joint accelerations. The constants a, b and d depend on the two links’ masses, "
                 "lengths and moments of inertia. The vector cₚ accounts for Coriolis and centrifugal effects. "
                 "The diagonal matrix Fₚ describes viscous friction.")
        st.latex(r"\dot x=f_p(x,\tau)=\begin{bmatrix}\dot q\\ M_p^{-1}(\tau-c_p-F_p\dot q)\end{bmatrix}")
        st.markdown("#### 2 · Advance one sample")
        st.write("Each torque is clipped to ±10 N·m and held for h = 0.01 s. Fourth-order Runge–Kutta (RK4) "
                 "estimates the slope at four points using the same torque. Their weighted average gives the next state.")
        st.latex(r"\begin{aligned}k_1&=f_p(x_k,\tau_k)& k_2&=f_p(x_k+hk_1/2,\tau_k)\\ k_3&=f_p(x_k+hk_2/2,\tau_k)& k_4&=f_p(x_k+hk_3,\tau_k)\end{aligned}")
        st.latex(r"x_{k+1}=x_k+\frac{h}{6}(k_1+2k_2+2k_3+k_4)")
        st.write("The new angles and speeds feed back at the next sample. The nozzle position in metres follows from the two link lengths.")
        st.latex(r"p=0.50\,v(q_1)+0.40\,v(q_1+q_2),\qquad v(\theta)=[\cos\theta,\sin\theta]^\top")
    with pd:
        st.markdown("#### Design one feedback loop per joint")
        st.write("A hat denotes a controller estimate. J is the effective joint inertia in kg·m². We keep only the "
                 "diagonal of the nominal inertia matrix at the starting pose (45°, −60°). F̂ is the diagonal "
                 "viscous friction matrix in N·m·s/rad. Friction torque grows in proportion to speed.")
        st.latex(r"J=\operatorname{diag}(\hat M_{11}(q_0),\hat M_{22}(q_0)),\qquad J\ddot q+\hat F\dot q=\tau")
        st.latex(r"e=q_r-q,\quad \dot e=\dot q_r-\dot q,\qquad \tau_k=K_P e_k+K_D\dot e_k")
        st.write("For a stationary target, substituting the PD law into this simplified continuous model gives "
                 "the first equation below. Match its coefficients to the desired second-order response.")
        st.latex(r"J\ddot e+(\hat F+K_D)\dot e+K_Pe=0,\qquad \ddot e+2\zeta\omega_n\dot e+\omega_n^2e=0")
        st.write("The design sets natural frequency ωₙ to 4 rad/s and damping ratio ζ to 1 for critical damping. "
                 "Existing viscous friction supplies part of the damping, so we subtract it from the derivative gain.")
        st.latex(r"K_P=\omega_n^2J=16J,\qquad K_D=2\zeta\omega_nJ-\hat F=8J-\hat F")
        st.markdown("| Joint | J (kg·m²) | F̂ (N·m·s/rad) | Kₚ (N·m/rad) | Kᴅ (N·m·s/rad) |\n"
                    "|:--|--:|--:|--:|--:|\n" + "\n".join(
                        f"| {joint} | {task.J[i]:.5f} | {task.model.F[i,i]:.2f} | "
                        f"{task.g['pd_P'][i]:.5f} | {task.g['pd_D'][i]:.5f} |"
                        for i, joint in enumerate(("Shoulder", "Elbow"))))
        st.caption("Gains are fixed at initialisation. Coupling, digital sampling and torque limits can change the actual response.")
    with ct:
        st.markdown("#### Calculate torque from the desired acceleration")
        st.write("The controller uses its nominal robot model at the current pose. M̂(q) is the full estimated "
                 "inertia matrix, including joint coupling. The vector ĉ estimates Coriolis and centrifugal torques. "
                 "F̂ estimates the friction coefficients. The plant and controller share the same equation structure.")
        st.latex(r"e=q_r-q,\qquad v_k=\ddot q_{r,k}+K_a e_k+K_v\dot e_k")
        st.latex(r"\tau_k=\hat M(q_k)v_k+\hat c(q_k,\dot q_k)+\hat F\dot q_k")
        st.write("The reference acceleration tells the robot how to move along the planned path. "
                 "Position and velocity errors correct departures from it. Inverse dynamics converts this "
                 "acceleration request into the two joint torques.")
        st.markdown("#### Why the gains are 16 and 8")
        st.write("With exact model matching, continuous feedback and unlimited torque, substituting the command "
                 "into the plant cancels the coupling and friction terms. The resulting linear error equation "
                 "is an example of feedback linearisation.")
        st.latex(r"\ddot q=v\quad\Longrightarrow\quad\ddot e+K_v\dot e+K_a e=0")
        st.latex(r"K_a=\omega_n^2 I=16I,\qquad K_v=2\zeta\omega_n I=8I")
        st.write("Both controllers target 4 rad/s and a damping ratio of 1. Here the gains produce an acceleration "
                 "correction. The inertia matrix then converts it into torque. A 10 ms hold and torque limits "
                 "can prevent perfect cancellation even with matching parameters.")
    with analysis:
        st.markdown("#### Two ways to describe one 10 ms interval")
        st.write("RK4 approximates the actual nonlinear motion. To study whether small disturbances decay near "
                 "a fixed target, start again from the continuous dynamics. Linearise first, then discretise. "
                 "Neither controller needs the resulting matrices to calculate the next torque.")
        st.markdown("**1 · Linearise at rest.** At zero velocity the first derivative of the velocity coupling vanishes. "
                    "Here δ denotes a small change and the output y contains the two encoder angles.")
        st.latex(r"M_*=M_p(q_*),\quad\delta\dot x=A\delta x+B\delta\tau,\quad\delta y=[I\;\;0]\delta x")
        st.latex(r"A=\begin{bmatrix}0&I\\0&-M_*^{-1}F_p\end{bmatrix},\qquad B=\begin{bmatrix}0\\M_*^{-1}\end{bmatrix}")
        st.markdown("**2 · Discretise the linear plant.** A zero-order hold (ZOH) keeps torque constant for h = 0.01 s. "
                    "The matrix exponential gives the exact sampled update of this local linear model.")
        st.latex(r"A_d=e^{Ah},\quad B_d=\int_0^h e^{As}B\,ds,\qquad \delta x_{k+1}=A_d\delta x_k+B_d\delta\tau_k")
        st.markdown("**3 · Close the loop.** With the reference fixed and torque below saturation, the local torque change is "
                    "δτ = Lδx. Select the feedback matrix for the controller being analysed.")
        st.latex(r"L_{\rm PD}=[-K_P\;\;-K_D],\qquad L_{\rm CT}=[-16\hat M_*\;\;\hat F-8\hat M_*]")
        st.latex(r"\begin{aligned}\text{Continuous feedback:}\quad&\delta\dot x=(A+BL)\delta x\\\text{Sampled feedback:}\quad&\delta x_{k+1}=(A_d+B_dL)\delta x_k\end{aligned}")
        st.write("For the sampled model, small errors decay if all eigenvalues of the closed-loop matrix lie "
                 "inside the unit circle. This local test alone cannot guarantee tracking along the whole path.")
