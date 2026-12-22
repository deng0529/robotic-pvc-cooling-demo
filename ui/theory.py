"""Control models and supervisory sequence."""
import streamlit as st

from ui.motion_section import motion_section


def render():
    st.caption("Arm and permission checks every 10 ms · PLC scan every 50 ms · Temperature samples every 1 s · Fan decisions every 10 s")
    with st.expander("Robot and Motion Control"):
        motion_section()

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
