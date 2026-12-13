#include "qnx_kinematics.hpp"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>

#ifdef __QNXNTO__
#include <sched.h>
#include <sys/mman.h>
#include <sys/neutrino.h>
#include <sys/syspage.h>
#endif

namespace qnxkinematics {

namespace {
#ifndef __QNXNTO__
int32_t g_next_chid = 1;
std::array<bool, 16> g_alive{};
#endif
}  // namespace

namespace qnx_hal {

uint64_t sample_clock_cycles() noexcept {
#ifdef __QNXNTO__
    return ClockCycles();
#else
    const auto now = std::chrono::steady_clock::now().time_since_epoch();
    return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(now).count());
#endif
}

uint64_t cycles_per_second() noexcept {
#ifdef __QNXNTO__
    const uint64_t cps = SYSPAGE_ENTRY(qtime)->cycles_per_sec;
    return cps > 0ULL ? cps : 1000000000ULL;
#else
    return 1000000000ULL;
#endif
}

uint64_t cycles_to_ns(uint64_t delta_cycles, uint64_t cps) noexcept {
    if (cps == 0ULL) return 0ULL;
#if defined(__SIZEOF_INT128__)
    const __int128 scaled = static_cast<__int128>(delta_cycles) * static_cast<__int128>(1000000000ULL);
    return static_cast<uint64_t>(scaled / static_cast<__int128>(cps));
#else
    return (delta_cycles * 1000000000ULL) / cps;
#endif
}

int32_t create_channel(uint32_t flags) noexcept {
#ifdef __QNXNTO__
    return ChannelCreate(flags);
#else
    (void)flags;
    if (g_next_chid >= static_cast<int32_t>(g_alive.size())) return -1;
    const int32_t id = g_next_chid++;
    g_alive[static_cast<std::size_t>(id)] = true;
    return id;
#endif
}

int32_t destroy_channel(int32_t chid) noexcept {
#ifdef __QNXNTO__
    return ChannelDestroy(chid);
#else
    if (chid <= 0 || chid >= static_cast<int32_t>(g_alive.size())) return -1;
    g_alive[static_cast<std::size_t>(chid)] = false;
    return 0;
#endif
}

bool is_channel_alive(int32_t chid) noexcept {
#ifdef __QNXNTO__
    return chid > 0;
#else
    if (chid <= 0 || chid >= static_cast<int32_t>(g_alive.size())) return false;
    return g_alive[static_cast<std::size_t>(chid)];
#endif
}

#ifndef __QNXNTO__
void host_reset() noexcept {
    g_next_chid = 1;
    g_alive.fill(false);
}
#endif

}  // namespace qnx_hal

SurgicalKinematicsGuard::SurgicalKinematicsGuard(const ArmConfig& cfg, uint64_t custom_cps) noexcept
    : cfg_(cfg),
      cps_(custom_cps > 0ULL ? custom_cps : qnx_hal::cycles_per_second()) {}

bool SurgicalKinematicsGuard::add_keepout_zone(double cx_m, double cy_m, double radius_m) noexcept {
    if (zone_count_ >= kMaxKeepoutZones || radius_m <= 0.0) return false;
    zones_[zone_count_++] = KeepoutSphere{true, cx_m, cy_m, radius_m};
    return true;
}

void SurgicalKinematicsGuard::reset_estop(int32_t chid) noexcept {
    (void)chid;
    estop_ = false;
    has_prev_cycle_ = false;
}

Pose2D SurgicalKinematicsGuard::forward_kinematics(const std::array<double, kDof>& q) const noexcept {
    const double q1 = q[0];
    const double q12 = q[0] + q[1];
    const double q123 = q12 + q[2];
    const double l1 = cfg_.link_lengths_m[0];
    const double l2 = cfg_.link_lengths_m[1];
    const double l3 = cfg_.link_lengths_m[2];

    Pose2D p{};
    p.x_m = l1 * std::cos(q1) + l2 * std::cos(q12) + l3 * std::cos(q123);
    p.y_m = l1 * std::sin(q1) + l2 * std::sin(q12) + l3 * std::sin(q123);
    p.theta_rad = q123;
    return p;
}

void SurgicalKinematicsGuard::compute_jacobian(
    const std::array<double, kDof>& q,
    std::array<std::array<double, kDof>, 2>& out_j) const noexcept {
    const double q1 = q[0];
    const double q12 = q[0] + q[1];
    const double q123 = q12 + q[2];

    const double l1s = cfg_.link_lengths_m[0] * std::sin(q1);
    const double l2s = cfg_.link_lengths_m[1] * std::sin(q12);
    const double l3s = cfg_.link_lengths_m[2] * std::sin(q123);

    const double l1c = cfg_.link_lengths_m[0] * std::cos(q1);
    const double l2c = cfg_.link_lengths_m[1] * std::cos(q12);
    const double l3c = cfg_.link_lengths_m[2] * std::cos(q123);

    out_j[0][0] = -(l1s + l2s + l3s);
    out_j[0][1] = -(l2s + l3s);
    out_j[0][2] = -l3s;

    out_j[1][0] = (l1c + l2c + l3c);
    out_j[1][1] = (l2c + l3c);
    out_j[1][2] = l3c;
}

JacobianAnalysis SurgicalKinematicsGuard::analyze_jacobian(
    const std::array<std::array<double, kDof>, 2>& j) const noexcept {
    // 2x2 A = J * J^T = [[a, b], [b, d]]
    const double a = j[0][0] * j[0][0] + j[0][1] * j[0][1] + j[0][2] * j[0][2];
    const double b = j[0][0] * j[1][0] + j[0][1] * j[1][1] + j[0][2] * j[1][2];
    const double d = j[1][0] * j[1][0] + j[1][1] * j[1][1] + j[1][2] * j[1][2];

    const double tr = a + d;
    const double det = std::max(0.0, a * d - b * b);
    const double disc = std::sqrt(std::max(0.0, (a - d) * (a - d) + 4.0 * b * b));

    const double lam_max = 0.5 * (tr + disc);
    const double lam_min = std::max(0.0, 0.5 * (tr - disc));

    JacobianAnalysis out{};
    out.manipulability_w = std::sqrt(det);
    out.sigma_max = std::sqrt(std::max(0.0, lam_max));
    out.sigma_min = std::sqrt(lam_min);
    out.condition_number = out.sigma_min > 1e-9 ? (out.sigma_max / out.sigma_min) : 1.0e9;
    out.near_singularity = (out.manipulability_w < cfg_.singularity_w_crit);

    if (out.near_singularity) {
        const double ratio = out.manipulability_w / std::max(1e-9, cfg_.singularity_w_crit);
        out.applied_lambda = cfg_.dls_max_lambda * std::sqrt(std::max(0.0, 1.0 - ratio * ratio));
    } else {
        out.applied_lambda = 1e-4;
    }
    return out;
}

std::array<double, kDof> SurgicalKinematicsGuard::solve_dls_ik(
    const std::array<double, kDof>& q,
    double vx_des,
    double vy_des,
    JacobianAnalysis* out_analysis) const noexcept {
    std::array<std::array<double, kDof>, 2> j{};
    compute_jacobian(q, j);
    const JacobianAnalysis ja = analyze_jacobian(j);
    if (out_analysis != nullptr) *out_analysis = ja;

    const double lam2 = ja.applied_lambda * ja.applied_lambda;
    const double a = j[0][0] * j[0][0] + j[0][1] * j[0][1] + j[0][2] * j[0][2] + lam2;
    const double b = j[0][0] * j[1][0] + j[0][1] * j[1][1] + j[0][2] * j[1][2];
    const double d = j[1][0] * j[1][0] + j[1][1] * j[1][1] + j[1][2] * j[1][2] + lam2;

    const double det = a * d - b * b;
    std::array<double, kDof> qdot{};
    if (std::fabs(det) < 1e-12) return qdot;

    // Solve (J*J^T + lam^2 I) * u = [vx_des, vy_des]^T
    const double ux = (d * vx_des - b * vy_des) / det;
    const double uy = (-b * vx_des + a * vy_des) / det;

    // qdot = J^T * u, then clamp physical joint velocity caps
    for (std::size_t i = 0U; i < kDof; ++i) {
        const double raw = j[0][i] * ux + j[1][i] * uy;
        const double lim = cfg_.max_joint_vel_rad_s[i];
        qdot[i] = std::max(-lim, std::min(lim, raw));
    }
    return qdot;
}

SdfBarrierVerdict SurgicalKinematicsGuard::evaluate_sdf_barrier(
    const Pose2D& p,
    double vx,
    double vy) const noexcept {
    SdfBarrierVerdict v{};
    v.safe = true;
    v.min_signed_dist_m = 1e6;
    v.cbf_value = 1e6;

    for (std::size_t i = 0U; i < zone_count_; ++i) {
        const KeepoutSphere& z = zones_[i];
        if (!z.active) continue;
        const double dx = p.x_m - z.cx_m;
        const double dy = p.y_m - z.cy_m;
        const double dist = std::sqrt(dx * dx + dy * dy);
        const double signed_d = dist - z.radius_m;

        // Unit outward normal n = (p - c)/||p - c||, directional derivative d_dot = n . v
        double d_dot = 0.0;
        if (dist > 1e-9) {
            d_dot = (dx * vx + dy * vy) / dist;
        }
        const double cbf = d_dot + cfg_.sdf_cbf_alpha * signed_d;

        if (signed_d < v.min_signed_dist_m) {
            v.min_signed_dist_m = signed_d;
            v.nearest_zone_idx = static_cast<int32_t>(i);
            v.cbf_value = cbf;
        }
        if (signed_d <= 0.0 || cbf < 0.0) {
            v.safe = false;
        }
    }
    return v;
}

KinematicsVerdict SurgicalKinematicsGuard::step_servo(
    int32_t chid,
    const std::array<double, kDof>& q,
    double vx_des,
    double vy_des,
    uint64_t now_cycles) noexcept {
    KinematicsVerdict out{};
    out.pose = forward_kinematics(q);

    uint64_t dt_ns = 0ULL;
    bool deadline_missed = false;
    if (has_prev_cycle_) {
        const uint64_t dc = (now_cycles >= prev_cycles_) ? (now_cycles - prev_cycles_) : 0ULL;
        dt_ns = qnx_hal::cycles_to_ns(dc, cps_);
        if (dt_ns > cfg_.servo_timeout_ns) {
            deadline_missed = true;
        }
    }
    has_prev_cycle_ = true;
    prev_cycles_ = now_cycles;
    out.dt_ns = dt_ns;

    if (estop_ || deadline_missed) {
        estop_ = true;
        (void)qnx_hal::destroy_channel(chid);
        out.authorized = false;
        out.estop_tripped = true;
        out.errno_code = EBADF;
        return out;
    }

    out.joint_vel_rad_s = solve_dls_ik(q, vx_des, vy_des, &out.jacobian);
    out.sdf = evaluate_sdf_barrier(out.pose, vx_des, vy_des);

    if (!out.sdf.safe) {
        estop_ = true;
        (void)qnx_hal::destroy_channel(chid);
        out.authorized = false;
        out.estop_tripped = true;
        out.errno_code = EBADF;
        out.joint_vel_rad_s.fill(0.0);  // Fail-closed zero velocity hold!
        return out;
    }

    out.authorized = true;
    out.errno_code = 0;
    return out;
}

}  // namespace qnxkinematics

#ifndef QNXKINEMATICS_NO_MAIN
int main(int argc, char** argv) {
    using namespace qnxkinematics;

#ifdef __QNXNTO__
    (void)mlockall(MCL_CURRENT | MCL_FUTURE);
    struct sched_param sp {};
    sp.sched_priority = 50;
    (void)sched_setscheduler(0, SCHED_FIFO, &sp);
#endif

    const int32_t chid = qnx_hal::create_channel(0U);
    SurgicalKinematicsGuard guard{};
    guard.add_keepout_zone(0.50, 0.50, 0.12);

    const std::array<double, kDof> q_safe{0.40, 0.65, -0.35};
    const uint64_t t0 = qnx_hal::sample_clock_cycles();
    const KinematicsVerdict v = guard.step_servo(chid, q_safe, 0.05, 0.0, t0);

    const bool json_mode = (argc > 1 && std::strcmp(argv[1], "--json") == 0);
    if (json_mode) {
        std::printf(
            "{\"authorized\":%s,\"x\":%.4f,\"y\":%.4f,\"w\":%.4f,\"kappa\":%.2f,\"min_sdf_m\":%.4f}\n",
            v.authorized ? "true" : "false",
            v.pose.x_m,
            v.pose.y_m,
            v.jacobian.manipulability_w,
            v.jacobian.condition_number,
            v.sdf.min_signed_dist_m);
    } else {
        std::printf(
            "QNXKinematics Servo OK | pose=(%.3f, %.3f) | w=%.4f (kappa=%.2f) | SDF=%.3f m | qdot=[%.3f, %.3f, %.3f]\n",
            v.pose.x_m,
            v.pose.y_m,
            v.jacobian.manipulability_w,
            v.jacobian.condition_number,
            v.sdf.min_signed_dist_m,
            v.joint_vel_rad_s[0],
            v.joint_vel_rad_s[1],
            v.joint_vel_rad_s[2]);
    }
    qnx_hal::destroy_channel(chid);
    return v.authorized ? 0 : 1;
}
#endif
