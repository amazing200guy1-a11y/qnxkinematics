# QNXKinematics — Surgical & Cobot Singularity + SDF Virtual-Fixture Kernel for QNX 8.0

[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)
[![CI: C++17 Verification](https://github.com/amazing200guy1-a11y/qnxkinematics/actions/workflows/ci.yml/badge.svg)](https://github.com/amazing200guy1-a11y/qnxkinematics/actions/workflows/ci.yml)
[![C++17 Tests: 8/8 Pass](https://img.shields.io/badge/C%2B%2B17%20Tests-8%2F8%20Pass-brightgreen)](test/qnx_kinematics_test.cpp)

**Keep surgical robots and collaborative arms out of singularities and off vital keep-out zones — inside a deterministic QNX 8.0 1 kHz servo guard.**

Built for **BlackBerry QNX Global Hackathon 2026** (*Robotics & Medical* + *Best Codelab/Tutorial*).

- **Developer Codelab:** [CODELAB.md](CODELAB.md)
- **4-Screen Interactive Studio:** Open `dashboard.html` (or `index.html`) — Live 3-DOF Canvas Arm Simulator, Jacobian Singularity Lab, SDF Organ Keep-Out Barrier, and `ClockCycles()` Watchdog.
- **Motion-Graphics Video Intro:** `intro.html`

---

## The Problem in 10 Seconds

1. **Kinematics explodes near singularities:** Near full workspace extension ($\mathbf{q} = [0,0,0]$), standard Jacobian pseudoinverses divide by zero, whipping robot joints at lethal speeds.
2. **Simple boundary checks fire too late:** Checking only $d(\mathbf{p}) \le 0$ detects tissue or human collision *after* penetration already started.
3. **QNXKinematics enforces mathematical safety before actuation:** Adaptive Damped Least-Squares IK smoothly bounds joint velocities near singularities, an SDF Control Barrier Function ($\dot{d} + \alpha d \ge 0$) trips fail-closed `ChannelDestroy(chid)` E-Stop *before* contact, and a `ClockCycles()` watchdog halts any servo overrun $> 5\text{ ms}$.

---

## Architecture Diagram

```mermaid
flowchart TD
    A["1 kHz Teleoperation / Trajectory Command (q, vx_des, vy_des)"] --> B["1. ClockCycles() Servo Watchdog: dt <= 5 ms?"]
    B -->|"Deadline Missed"| F["ChannelDestroy(chid) + EBADF + Zero-Velocity E-Stop"]
    B -->|"On Time"| C["2. Analytical 2x3 Jacobian & Yoshikawa w = sqrt(det(JJ^T))"]
    C --> D["3. Damped Least-Squares IK: q_dot = J^T(JJ^T + lam^2 I)^(-1) * v"]
    D --> E["4. SDF Virtual-Fixture CBF: d_dot + alpha * d(p) >= 0"]
    E -->|"Approach Too Fast / d <= 0"| F
    E -->|"Safe Corridor"| G["Dispatch Clamped q_dot to QNX 8.0 Actuators"]
```

---

## Complete Mathematical Formulations

1. **Yoshikawa Manipulability & Closed-Form Singular Values ($2\times 2$ $A = J J^T$):**
   $$w = \sqrt{\det(J J^T)}, \qquad \sigma_{\max,\min} = \sqrt{\frac{\text{tr}(A) \pm \sqrt{(a-d)^2 + 4b^2}}{2}}, \qquad \kappa(J) = \frac{\sigma_{\max}}{\sigma_{\min}}$$
2. **Damped Least-Squares Inverse Kinematics (Singularity-Safe):**
   $$\dot{\mathbf{q}} = J^T \left(J J^T + \lambda^2 I\right)^{-1} \dot{\mathbf{x}}, \qquad \lambda = \lambda_{\max}\sqrt{1 - \left(\frac{w}{w_{\text{crit}}}\right)^2} \;\;(w < w_{\text{crit}})$$
3. **Signed Distance Field (SDF) Virtual-Fixture Control Barrier:**
   $$d(\mathbf{p}) = \|\mathbf{p} - \mathbf{c}\|_2 - r_{\text{keepout}}, \qquad \dot{d} + \alpha\, d(\mathbf{p}) \ge 0$$

---

## Verified Today (`8/8` C++17 Suites Passing)

| Verification Case | Mathematical Proof | Status |
| :--- | :--- | :---: |
| Straight-Arm Forward Kinematics (`q=[0,0,0]`) | Exact reach $L_1+L_2+L_3 = 1.050\text{ m}$ | `[PASS]` |
| Singularity Damped Least-Squares (`w < 1e-4`) | Engaging $\lambda > 0.15$ bounds $\dot{\mathbf{q}}$ cleanly without NaN/explosion | `[PASS]` |
| Articulated Tracking (`q=[0.5, 0.9, -0.4]`) | High manipulability ($w > 0.10$), exact Cartesian tracking | `[PASS]` |
| Safe Surgical Corridor SDF | $d > 0.25\text{ m}$ stays authorized | `[PASS]` |
| Pre-Contact CBF Tissue Guard | Outside sphere ($d = +0.03\text{ m}$), fast approach $\dot{d} = -0.35\text{ m/s}$ triggers CBF block | `[PASS]` |
| Nominal 1 kHz Servo + E-Stop `ChannelDestroy(chid)` | Virtual-fixture breach invokes fail-closed `EBADF` + zero velocity | `[PASS]` |
| `ClockCycles()` 5 ms Watchdog | Overrun `8.0 ms > 5.0 ms` trips immediate E-Stop | `[PASS]` |

---

## Build & Run

```bash
make test                            # Compiles with g++ -std=c++17 -O3 -Wall -Wextra -Werror & runs 8/8 tests
make host && ./build/qnx_kinematics --json
make qnx                             # Native QNX SDP 8.0 target: qcc -Vgcc_ntox86_64
```
