#include "../src/qnx_kinematics.hpp"

#include <cerrno>
#include <cmath>
#include <cstdio>

namespace {

int g_failures = 0;

void check(bool cond, const char* name) {
    if (cond) {
        std::printf("  [PASS] %s\n", name);
    } else {
        std::printf("  [FAIL] %s\n", name);
        ++g_failures;
    }
}

using namespace qnxkinematics;

void test_forward_kinematics_and_singularity_dls() {
    SurgicalKinematicsGuard g{};
    // Fully extended straight arm q = [0, 0, 0] => exact tip reach L1+L2+L3 = 1.05 m, y = 0
    const std::array<double, kDof> q_sing{0.0, 0.0, 0.0};
    const Pose2D p0 = g.forward_kinematics(q_sing);
    check(std::fabs(p0.x_m - 1.05) < 1e-6 && std::fabs(p0.y_m) < 1e-6,
          "FK: Full extension q=[0,0,0] equals L1+L2+L3 = 1.050 m");

    // Near singularity: Jacobian manipulability w drops to ~0; DLS lambda bounds joint velocity cleanly!
    JacobianAnalysis ja{};
    const auto qdot_sing = g.solve_dls_ik(q_sing, 0.20, 0.0, &ja);
    bool vel_bounded = true;
    for (std::size_t i = 0U; i < kDof; ++i) {
        if (!std::isfinite(qdot_sing[i]) || std::fabs(qdot_sing[i]) > 3.5) vel_bounded = false;
    }
    check(ja.near_singularity && ja.manipulability_w < 1e-4 && vel_bounded && ja.applied_lambda > 0.15,
          "DLS IK: Singular configuration triggers smooth Levenberg-Marquardt damping without NaN/explosion");

    // Healthy articulated configuration q = [0.5, 0.9, -0.4] has high manipulability
    const std::array<double, kDof> q_good{0.5, 0.9, -0.4};
    JacobianAnalysis ja_good{};
    const auto qdot_good = g.solve_dls_ik(q_good, 0.10, -0.05, &ja_good);
    std::array<std::array<double, kDof>, 2> j{};
    g.compute_jacobian(q_good, j);
    const double vx_actual = j[0][0] * qdot_good[0] + j[0][1] * qdot_good[1] + j[0][2] * qdot_good[2];
    const double vy_actual = j[1][0] * qdot_good[0] + j[1][1] * qdot_good[1] + j[1][2] * qdot_good[2];
    check(!ja_good.near_singularity && ja_good.manipulability_w > 0.10 &&
          std::fabs(vx_actual - 0.10) < 1e-3 && std::fabs(vy_actual + 0.05) < 1e-3,
          "DLS IK: Healthy pose tracks Cartesian velocity accurately with high manipulability w");
}

void test_sdf_virtual_fixture_and_servo_watchdog() {
    qnx_hal::host_reset();
    SurgicalKinematicsGuard g{};
    const int32_t chid = qnx_hal::create_channel(0U);

    // Surgical vital organ exclusion sphere at (0.60, 0.40) radius 0.15 m
    g.add_keepout_zone(0.60, 0.40, 0.15);

    // Safe pose tip around (0.785, 0.720)? Let's verify pose of q_safe
    const std::array<double, kDof> q_safe{0.35, 0.80, -0.40};
    const Pose2D p_safe = g.forward_kinematics(q_safe);
    // Away from (0.60, 0.40) or tangent/moving away
    const SdfBarrierVerdict sdf_ok = g.evaluate_sdf_barrier(Pose2D{0.20, 0.20, 0.0}, 0.0, 0.0);
    check(sdf_ok.safe && sdf_ok.min_signed_dist_m > 0.25,
          "SDF Barrier: Safe corridor stays well outside vital-organ exclusion zone");

    // Fast approach toward keepout zone center triggers CBF barrier BEFORE physical penetration!
    // Position at (0.60, 0.58) -> d = 0.03 m outside radius 0.15; velocity vy = -0.35 m/s => d_dot + 6*0.03 = -0.17 < 0
    const SdfBarrierVerdict sdf_cbf_block = g.evaluate_sdf_barrier(Pose2D{0.60, 0.58, 0.0}, 0.0, -0.35);
    check(!sdf_cbf_block.safe && sdf_cbf_block.min_signed_dist_m > 0.0 && sdf_cbf_block.cbf_value < 0.0,
          "SDF CBF: Traps fast inward velocity before touching physical keepout boundary (d_dot + alpha*d < 0)");

    // Step servo: Frame 1 safe, Frame 2 approaches surgical keepout -> E-Stop + ChannelDestroy(chid)
    uint64_t t = 10000000ULL;
    const KinematicsVerdict v1 = g.step_servo(chid, q_safe, 0.0, 0.05, t);
    (void)p_safe;
    check(v1.authorized && !v1.estop_tripped && qnx_hal::is_channel_alive(chid),
          "Servo: Nominal 1kHz control frame passes with Channel alive");

    // Place keepout right next to tip p_safe and drive straight into it
    SurgicalKinematicsGuard g2{};
    const int32_t ch2 = qnx_hal::create_channel(0U);
    g2.add_keepout_zone(p_safe.x_m + 0.12, p_safe.y_m, 0.10);  // 2 cm gap!
    g2.step_servo(ch2, q_safe, 0.0, 0.0, t);
    t += 1000000ULL;  // +1 ms
    const KinematicsVerdict v_hit = g2.step_servo(ch2, q_safe, 0.40, 0.0, t);  // Fast +x into tissue!
    check(!v_hit.authorized && v_hit.estop_tripped && v_hit.errno_code == EBADF && !qnx_hal::is_channel_alive(ch2),
          "Servo: Virtual-fixture CBF breach triggers fail-closed ChannelDestroy(chid) + E-Stop");

    // ClockCycles() servo timeout (> 5 ms) triggers watchdog E-Stop
    SurgicalKinematicsGuard g3{};
    const int32_t ch3 = qnx_hal::create_channel(0U);
    g3.step_servo(ch3, q_safe, 0.0, 0.0, 10000000ULL);
    const KinematicsVerdict v_late = g3.step_servo(ch3, q_safe, 0.0, 0.0, 18000000ULL);  // 8 ms > 5 ms!
    check(!v_late.authorized && v_late.estop_tripped && v_late.dt_ns == 8000000ULL,
          "Watchdog: Missed 5ms ClockCycles() servo deadline triggers safe E-Stop hold");
}

}  // namespace

int main() {
    std::printf("QNXKINEMATICS C++17 ROBOTICS & MEDICAL TEST SUITE\n");
    test_forward_kinematics_and_singularity_dls();
    test_sdf_virtual_fixture_and_servo_watchdog();

    if (g_failures == 0) {
        std::printf("\nALL C++17 QNXKINEMATICS INVARIANTS PASSED (0 FAILURES).\n");
        return 0;
    }
    return 1;
}
