# QNXKinematics — Surgical & Cobot Singularity + SDF Safety Kernel for QNX 8.0

[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)
[![CI: C++17 Verification](https://github.com/amazing200guy1-a11y/qnxkinematics/actions/workflows/ci.yml/badge.svg)](https://github.com/amazing200guy1-a11y/qnxkinematics/actions/workflows/ci.yml)
[![C++17 Tests: 8/8 Pass](https://img.shields.io/badge/C%2B%2B17%20Tests-8%2F8%20Pass-brightgreen)](test/qnx_kinematics_test.cpp)
[![Live Studio: 4 Screens](https://img.shields.io/badge/Live%20Studio-3--DOF%20Arm%20UI-00A3E0)](https://amazing200guy1-a11y.github.io/qnxkinematics/)
[![Best Codelab: QNX 8.0](https://img.shields.io/badge/Codelab-Robotics%20Guide-blue)](CODELAB.md)

**Keep surgical robots and collaborative industrial arms out of kinematic singularities and away from vital keep-out zones — inside a deterministic QNX 8.0 1 kHz servo guard.**

Engineered for the **BlackBerry QNX Global Hackathon 2026** (*Robotics & Medical* + *Best Codelab/Tutorial* + *Best Use of QNX-specific Technologies*).

- **Video Demo (YouTube):** https://youtu.be/o-sQAijiIyw?si=NvgP0b72eQtBt_H6
- **Live 4-Screen 3-DOF Arm Studio:** https://amazing200guy1-a11y.github.io/qnxkinematics/
- **Step-by-Step Codelab:** [CODELAB.md](CODELAB.md)
- **Titanium 3D Motion Intro:** [intro.html](https://amazing200guy1-a11y.github.io/qnxkinematics/intro.html)
- **GitHub Source:** https://github.com/amazing200guy1-a11y/qnxkinematics

---

## The Problem in 10 Seconds

1. **Singularities whip robot arms violently:** When a robotic arm extends straight ($\mathbf{q} = [0, 0, 0]$), standard inverse kinematics divides by zero ($\det(J J^T) \to 0$), commanding infinite joint speeds right beside patients or human operators.
2. **Naive collision checks fire too late:** Checking only $d(\mathbf{p}) \le 0$ discovers a violation *after* the robotic tool has already pierced vital tissue or touched an obstacle.
3. **QNXKinematics stops both mathematically before actuation:** Adaptive **Damped Least-Squares (Levenberg-Marquardt)** bounds joint velocities smoothly near singularities, a **Signed Distance Field Control Barrier Function ($\dot{d} + \alpha\, d \ge 0$)** trips fail-closed `ChannelDestroy(chid)` E-Stop *before* contact, and a **`ClockCycles()` 5 ms watchdog** halts any overrun in zero-heap C++17.

---

## 5 Robotics & Medical Failure Modes (And How QNXKinematics Solves Every One)

| # | Robotics / Medical Hazard | Why Naive Controllers Fail | How QNXKinematics Solves It |
| :--- | :--- | :--- | :--- |
| **1** | **Singularity Joint Whip ($\mathbf{q} = [0,0,0]$)** | Standard Jacobian pseudoinverse divides by `sigma_min -> 0`, producing `NaN` or motor saturation spikes. | **Adaptive DLS IK:** Smoothly activates $\lambda = \lambda_{\max}\sqrt{1 - (w/w_{\text{crit}})^2}$ whenever Yoshikawa $w < 0.06$. |
| **2** | **Pre-Contact Organ / Cobot Impact** | Static position fence only triggers once distance $d \le 0$ (already colliding). | **SDF Control Barrier Function:** Traps fast inward velocity ($\dot{d} + \alpha d < 0$, e.g. `vy = -0.35 m/s` at `+3 cm` gap) *before* contact. |
| **3** | **Servo Loop Jitter / Missed Frame** | Late teleoperation packets extrapolate blindly without deadline enforcement. | **`ClockCycles()` 5 ms Watchdog:** Measures hardware cycle delta via `__int128`; overrun (`8 ms > 5 ms`) forces E-Stop + zero velocity. |
| **4** | **Runaway Non-Zero Hold on E-Stop** | Faulty controllers stop updating torque commands cleanly or leave channels open. | **Fail-Closed Zero Hold:** Immediately zeros `q_dot = {0,0,0}` and invokes `ChannelDestroy(chid)` (`EBADF`). |
| **5** | **Memory Page-Fault Jitter Under Load** | Swapping or heap allocation pauses a `1 kHz` real-time servo thread. | **QNX Hardening & Zero Heap:** Locks RAM (`mlockall`), pins `SCHED_FIFO` priority `50` under `#ifdef __QNXNTO__`, zero `malloc`. |

---

## Architecture Diagram

```mermaid
flowchart TD
    A["1 kHz Teleoperation / Trajectory Command (q, vx_des, vy_des)"] --> B["1. ClockCycles() Watchdog: dt_ns <= 5,000,000 ns?"]
    B -->|"Servo Overrun"| X["FAIL-CLOSED E-STOP: ChannelDestroy(chid) + EBADF + q_dot = {0,0,0}"]
    B -->|"On Time"| C["2. Analytical 2x3 Jacobian & Yoshikawa Manipulability w = sqrt(det(JJ^T))"]
    C --> D["3. Damped Least-Squares IK: q_dot = J^T(JJ^T + lam^2 I)^(-1)*v + Velocity Clamp"]
    D --> E["4. SDF Organ/Obstacle Virtual-Fixture CBF: d_dot + alpha * d(p) >= 0"]
    E -->|"CBF Violated / d <= 0"| X
    E -->|"Safe Corridor"| F["Authorized Motion -> Dispatch Bounded q_dot to Actuators"]
```

---

## Complete Mathematical Formulations

Every invariant executes deterministically inside [`src/qnx_kinematics.cpp`](src/qnx_kinematics.cpp):

1. **Planar 3-DOF Forward Kinematics & $2\times 3$ Analytical Jacobian:**
   $$x = \sum_{i=1}^3 L_i \cos\!\left(\sum_{k=1}^i q_k\right), \qquad y = \sum_{i=1}^3 L_i \sin\!\left(\sum_{k=1}^i q_k\right), \qquad J(\mathbf{q}) = \frac{\partial (x, y)}{\partial \mathbf{q}}$$

2. **Closed-Form Singular Values, Yoshikawa Index & Levenberg-Marquardt DLS IK:**
   For symmetric $2\times 2$ matrix $A = J J^T = \begin{bmatrix}a & b \\ b & d\end{bmatrix}$:
   $$w = \sqrt{\det(A)}, \qquad \sigma_{\max,\min} = \sqrt{\frac{(a+d) \pm \sqrt{(a-d)^2 + 4b^2}}{2}}, \qquad \kappa(J) = \frac{\sigma_{\max}}{\sigma_{\min}}$$
   $$\dot{\mathbf{q}} = J^T \left(J J^T + \lambda^2 I\right)^{-1}\dot{\mathbf{x}}, \qquad \lambda = \begin{cases}\lambda_{\max}\sqrt{1 - (w / w_{\text{crit}})^2}, & w < w_{\text{crit}} \\ 10^{-4}, & w \ge w_{\text{crit}}\end{cases}$$

3. **Signed Distance Field (SDF) Control Barrier Condition:**
   $$d(\mathbf{p}) = \|\mathbf{p} - \mathbf{c}\|_2 - r_{\text{keepout}}, \qquad \dot{d} = \frac{(\mathbf{p} - \mathbf{c}) \cdot \mathbf{v}}{\|\mathbf{p} - \mathbf{c}\|_2}, \qquad \dot{d} + \alpha\, d(\mathbf{p}) \ge 0$$

---

## Try It in Two Minutes

| Step | Action | What You Observe |
| :---: | :--- | :--- |
| **1** | Run `make test` *(Windows: `mingw32-make test`)* | Compiles cleanly with `g++ -std=c++17 -O3 -Wall -Wextra -Werror` and passes **8/8 C++17 robotics invariants**. |
| **2** | Run `make host && ./build/qnx_kinematics --json` | Prints live telemetry (`x: 0.7718`, `y: 0.6466`, `w: 0.1358`, `kappa: 10.30`, `min_sdf_m: 0.1888`). |
| **3** | Open [Live 4-Screen Arm Studio](https://amazing200guy1-a11y.github.io/qnxkinematics/) | Drag joints or click **Safe Corridor**, **Singularity Lock (`q=[0,0,0]`)**, and **Organ SDF Breach** on the live HTML5 Canvas arm. |

---

## Verified Today (`8/8` Local + Ubuntu Linux CI) vs. Current Boundary

| Verified Live & On CI (`8/8` C++17 Pass) | Current Boundary |
| :--- | :--- |
| Compiled warning-free on Windows MinGW `g++ 16.2.0` & Ubuntu Linux GitHub Actions CI (`-std=c++17 -O3 -Wall -Wextra -Werror`), passing **8/8** FK, singularity DLS, SDF pre-contact CBF, E-Stop, and watchdog invariants | Native QNX SDP 8.0 target binary (`make qnx` -> `qcc -Vgcc_ntox86_64`) targets `#ifdef __QNXNTO__` (`mlockall`, `SCHED_FIFO`, `ChannelDestroy`, `ClockCycles()`) and awaits execution on physical QNX 8.0 hardware / EtherCAT bus |
| Live 4-screen Titanium Canvas Simulator deployed & verified HTTP 200 on GitHub Pages alongside `CODELAB.md` | Browser Canvas simulator models planar 3-DOF surgical workspace in JS matching the C++17 kernel rather than connecting live hardware servo encoders |

---

## Build & Run Commands

```bash
# 1. Host Verification Suite & JSON Telemetry (g++ -std=c++17 -O3)
make test
make host && ./build/qnx_kinematics --json

# 2. Native QNX Neutrino 8.0 Cross-Compile (requires QNX SDP 8.0 environment)
source ~/qnx800/qnxsdp-env.sh
make qnx
# Or ARM64 / Robotics Compute target:
make qnx QNX_ARCH=gcc_ntoaarch64le
```

---

## License
MIT License — Copyright (c) 2026 Usman Bamidele.
