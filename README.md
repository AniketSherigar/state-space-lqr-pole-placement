# State-Space Control Design Labs (Pole Placement & LQR)

![MATLAB](https://img.shields.io/badge/MATLAB-R2024a%2B-orange) ![Simulink](https://img.shields.io/badge/Simulink-State--Space-blue) ![Control](https://img.shields.io/badge/Control-LQR%20%7C%20Pole%20Placement-green) ![Hardware](https://img.shields.io/badge/Hardware-Ball--Balancing--Board-red)

> Three state-space modeling and modern control labs completed at **Hochschule Darmstadt** covering **multi-variable state-space representation & disturbance modeling** on a 3-Tank hydraulic plant, **6-state pole placement with prefilter $V$** on a Torsional Spring-Mass-Damper (TSMD), and **extended PI state-feedback control (Pole Placement vs. LQR)** on a 2D Ball-Balancing-Board.

## Lab Overview

| Lab | System / Hardware | Core Methods & Deliverables |
| :--- | :--- | :--- |
| **Lab 1** (`lab01_three_tank/`) | 3-Level RC Network & 3-Tank Hydraulic System (3 States) | State-space formulation, eigenvalue stability, 99% settling time estimation, 3D state trajectories, leak disturbance modeling ($F\cdot z$), and SISO → MIMO extension |
| **Lab 2** (`lab02_torsional_smd/`) | 3-Mass Torsional Spring-Mass-Damper (6 States) | 6-state mechanical modeling ($\varphi_{1..3}, \dot{\varphi}_{1..3}$), controllability/observability checks, integrator-based Simulink plant, state-feedback pole placement + prefilter $V$, and disturbance torque testing |
| **Lab 3** (`lab03_ball_balancing/`) | 2D Ball-Balancing-Board (4 Plant States + 1 PI State) | $PT_2$ servo identification, rolling-sphere dynamics, extended PI state-feedback via Pole Placement ($t_{S,98\%} = 4\text{ s}$) and LQR ($Q, R$ Riccati tuning), and hardware validation |

---

## Experimental Results

### Lab 1: State-Space Representation & Leak Disturbance Analysis
* **3-Level RC Network (`PrepTask.m`):** Modeled a 3-stage cascaded RC network ($R_i = 4$, $C_i = 1$) in state space, confirming real negative poles (asymptotically stable, non-oscillatory) across forced step and unforced initial-condition responses.
* **3-Tank Hydraulic System (`LabTask.m`, `ThreeTank_f.slx`, `ThreeTank_h.slx`):**
  * Built the linearized 3-state tank model ($x = [h_1, h_2, h_3]^T$), analyzed eigenvalues to verify stability, and plotted 3D unforced trajectories for $x_0 = [60\%, 50\%, 40\%]^T$ and $[0\%, 0\%, 40\%]^T$.
  * **SISO Disturbance Simulation (`ThreeTank_f.slx`, $t \in [0, 10000]\text{ s}$):**
    * **$t = 0\text{ s}$ ($u = 10\%$):** Tank levels settle at $h_1 \approx 32\%$, $h_2 \approx 28.5\%$, $h_3 \approx 26.5\%$.
    * **$t = 2000\text{ s}$ ($u: 10\% \to 25\%$):** Levels rise smoothly to $h_1 \approx 80.5\%$, $h_2 \approx 71.5\%$, $h_3 \approx 66.5\%$.
    * **$t = 4000\text{ s}$ (Tank 1 leak $z_1 = -2\%$):** Levels drop to $h_1 \approx 69\%$, $h_2 \approx 61.5\%$, $h_3 \approx 57.5\%$.
    * **$t = 6000\text{ s}$ (Tank 2 leak $z_2 = -5\%$):** Levels settle at $h_1 \approx 44\%$, $h_2 \approx 35.5\%$, $h_3 \approx 33\%$.
  * Extended the model to a **2-input MIMO system** (`ThreeTank_h.slx`) by adding an auxiliary inflow $u_2$ into Tank 3 ($k_{in2} = 0.034$).

![Lab 1 3-Tank State Responses with Disturbances](media/lab1_three_tank_response.png)

---

### Lab 2: 6-State Torsional Spring-Mass-Damper & Pole Placement
* **Plant Modeling (`PrepTask.m`, `TSMD_Plant.slx`):** Derived the 6th-order state-space model ($x = [\varphi_1, \varphi_2, \varphi_3, \dot{\varphi}_1, \dot{\varphi}_2, \dot{\varphi}_3]^T$, $y = \varphi_3$) for three coupled inertias ($J_1 = 2\text{e-}3$, $J_2 = 0.4\text{e-}3$, $J_3 = 0.3\text{e-}3\text{ kg}\cdot\text{m}^2$, $k_{12} = k_{23} = 1.5\text{ Nm/rad}$) using raw Simulink integrators and gain blocks.
* **State Feedback & Prefilter (`LabTasks.m`, `TSMD_Plant1.slx`):**
  * Verified full controllability and observability before placing closed-loop poles at $s_{1,2} = -10$ (dominant) and $s_{3,4,5,6} = -50$, paired with prefilter $V = [-C(A - BK)^{-1}B]^{-1}$ for zero steady-state tracking error on a $50\text{ rad}$ reference step.
  * **Disturbance Torque Analysis (Scenario 4: $T_{z3} = 1\text{ Nm}$ on Mass 3, $w = 0$):**
    * **Transient Response:** Angular displacements dip to $\sim -6\text{ rad}$ at $t \approx 0.18\text{ s}$ while angular velocities peak at $\sim -80\text{ rad/s}$ ($t \approx 0.1\text{ s}$) before settling to $0\text{ rad/s}$ by $t \approx 0.9\text{ s}$.
    * **Actuator Effort & Steady-State Offset:** Motor torque $u(t)$ reacts with an initial $-6.6\text{ Nm}$ peak and settles at $-1.0\text{ Nm}$ to counter the load torque, leaving a permanent steady-state angular offset ($\varphi_3 \approx +5.3\text{ rad}$) due to the absence of integral action.

![Lab 2 TSMD Disturbance Torque Response](media/lab2_tsmd_pole_placement.png)

---

### Lab 3: Ball-Balancing-Board — Extended PI State-Feedback (Pole Placement vs. LQR)
* **Identification & Modeling (`Lab3_Prep_AllTasks_v2.m`, `BallBalancingPlant.slx`):** Identified the position-controlled servo as a $PT_2$ subsystem from its measured step response ($t_r = 0.207\text{ s}$ to $30^\circ$), derived rolling acceleration gain $K_B$ ($\alpha = 15^\circ \to \beta = 3.5^\circ$), and built the 4-state open-loop unstable plant ($x = [p_B, v_B, \alpha, v_\alpha]^T$, crank limits $\pm 45^\circ$).
* **Controller Comparison (`Lab3_StateSpace_BallBalancing_Full.m`, `BallBalancingPlantLab.slx`):**
  * **Pole Placement:** Designed extended 5-state PI feedback ($K_P = 1$) for $t_{S,98\%} = 4\text{ s}$ with both 0% overshoot and 4–5% overshoot specs (non-dominant poles $5\times$ further left).
  * **LQR Optimal Control ($Q(5,5) = 1000$, $R = 60$, $w = 0.2\text{ m}$ step):** Achieved smooth, zero-steady-state-error positioning—ball position $x_1$ peaks gently at $\sim 0.217\text{ m}$ ($\sim 8.5\%$ overshoot at $t \approx 10\text{ s}$) and settles cleanly to $0.20\text{ m}$ by $t \approx 18\text{ s}$, with peak ball velocity $0.04\text{ m/s}$ and very modest crank deflection ($+0.54^\circ$ / $-0.32^\circ$, well inside $\pm 45^\circ$ saturation).

![Lab 3 Ball-Balancing-Board LQR Step Response](media/lab3_ball_balancing_lqr.png)

| Control Architecture | Reference Tracking | Constant Disturbance Rejection | Actuator Behavior |
| :--- | :--- | :--- | :--- |
| **State Feedback + Prefilter $V$ (Lab 2)** | Zero steady-state error | Leaves permanent steady-state offset | Sharp initial torque spike ($-6.6\text{ Nm}$) under aggressive pole placement |
| **PI State-Feedback via Pole Placement (Lab 3)** | Exact $t_{S,98\%} = 4\text{ s}$ target | Eliminates steady-state error across angle/velocity/position steps | Higher crank effort when pushing non-dominant poles far left |
| **PI State-Feedback via LQR (Lab 3, $R = 60$)** | Smooth convergence to $0.20\text{ m}$ | Eliminates steady-state error; tunable via $Q(5,5)$ | Low, smooth crank angle ($< 0.6^\circ$ peak), hardware-friendly |

---

## Key Learnings

* **Prefilter vs. Integral Action:** A prefilter $V$ guarantees zero steady-state error only for reference steps on an exact plant model—as shown in Lab 2 Scenario 4, constant external torques still cause steady-state offset. Extending the state vector with the integral of the tracking error (Lab 3) achieves zero steady-state error under constant disturbances.
* **Pole Placement vs. LQR on Real Hardware:** Arbitrary pole placement can produce large actuator spikes (e.g., $-6.6\text{ Nm}$ in Lab 2) that risk saturating physical actuators. LQR provides an intuitive knob ($R$ vs. $Q(5,5)$) to trade off settling speed against smooth, low-energy crank commands suitable for the real Ball-Balancing-Board.
* **Structural & Physical Modeling:** Verifying controllability and observability before synthesis confirms whether full state feedback is viable, and building Simulink plants from raw integrators clarifies exactly how physical leaks and load torques enter the state derivatives ($F\cdot z$).

---

## Repository Structure

```text
├── lab01_three_tank/
│   ├── PrepTask.m                               # 3-level RC network state-space analysis
│   ├── LabTask.m                                # 3-tank eigenvalues, 3D trajectories & MIMO setup
│   ├── ThreeTank_f.slx                          # SISO 3-tank plant with leak disturbances
│   └── ThreeTank_h.slx                          # MIMO 3-tank plant (2 inflows + leaks)
├── lab02_torsional_smd/
│   ├── Prep Tasks/                              # Open-loop 6-state TSMD modeling & disturbances
│   └── Lab tasks/                               # Closed-loop pole placement & prefilter V
├── lab03_ball_balancing/
│   ├── Prep Tasks/                              # Servo PT2 ID, 4-state plant & open-loop sim
│   └── Lab tasks/                               # Extended PI state-feedback (Pole Placement & LQR)
├── media/
│   ├── lab1_three_tank_response.png             # Lab 1 SISO step & leak disturbance plot
│   ├── lab2_tsmd_pole_placement.png             # Lab 2 Scenario 4 disturbance torque plot
│   └── lab3_ball_balancing_lqr.png              # Lab 3 LQR (Q(5,5)=1000, R=60) step response
├── .gitignore
├── LICENSE
└── README.md
```

---

## Prerequisites & How to Run
* **Software:** MATLAB & Simulink **R2024a** or newer (Control System Toolbox).
* Open any lab folder in MATLAB and run its `.m` script (`PrepTask.m`, `LabTask.m`, `LabTasks.m`, or `Lab3_StateSpace_BallBalancing_Full.m`)—each script defines the workspace matrices (`A, B, C, D, F, K, V`) and executes the corresponding `.slx` model automatically.

```bash
git clone [https://github.com/](https://github.com/)Anniii001/state-space-lqr-pole-placement.git
```