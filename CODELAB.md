# Building a Surgical & Cobot Singularity + SDF Safety Kernel for QNX 8.0

**Track:** Robotics & Medical · **Target:** BlackBerry QNX Neutrino 8.0 (`qcc -Vgcc_ntox86_64`) & Host C++17 (`g++ -std=c++17 -O3`)

In surgical robotics and collaborative industrial cobots, hitting a **kinematic singularity** makes the inverse Jacobian blow up ($\kappa(J) \to \infty$), whipping links uncontrollably—while missing a **Signed Distance Field (SDF)** virtual-fixture boundary can pierce delicate tissue or collide with human operators.

## Step 1: Forward Kinematics & Analytical Jacobian (`src/qnx_kinematics.cpp`)
Computes planar 3-DOF end-effector coordinates $(x, y)$ and exact $2 \times 3$ Jacobian $J(\mathbf{q})$ using zero-heap `std::array` stack memory.

## Step 2: Yoshikawa Manipulability & Damped Least-Squares IK
We evaluate the symmetric $2 \times 2$ matrix $A = J J^T$, extract singular values $(\sigma_{\max}, \sigma_{\min})$ in closed quadratic form, compute Yoshikawa manipulability $w = \sqrt{\det(J J^T)}$, and smoothly engage Levenberg-Marquardt damping $\lambda$ whenever $w < w_{\text{crit}}$:
$$\dot{\mathbf{q}} = J^T \left(J J^T + \lambda^2 I\right)^{-1} \dot{\mathbf{x}}$$

## Step 3: Signed Distance Field (SDF) Virtual-Fixture Barrier
Evaluates keep-out spheres $d(\mathbf{p}) = \|\mathbf{p} - \mathbf{c}\|_2 - r$ and directional Control Barrier Condition:
$$\dot{d} + \alpha\, d(\mathbf{p}) \ge 0$$
Fast inward velocities fail *before* physical contact, immediately setting joint velocities to `[0, 0, 0]` and calling `ChannelDestroy(chid)` (`EBADF`).

## Step 4: Hard Real-Time Servo Watchdog (`ClockCycles()`)
Under `#ifdef __QNXNTO__`, pins `SCHED_FIFO` + `mlockall`, measures loop delta via `ClockCycles() / SYSPAGE_ENTRY(qtime)->cycles_per_sec`, and halts if $\Delta t > 5\text{ ms}$.

```bash
make test    # Compiles with g++ -std=c++17 -O3 -Wall -Wextra -Werror & runs 8/8 tests
make host && ./build/qnx_kinematics --json
make qnx     # QNX SDP 8.0 target: qcc -Vgcc_ntox86_64
```
