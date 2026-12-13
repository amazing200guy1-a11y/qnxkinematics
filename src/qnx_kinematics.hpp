#ifndef QNXKINEMATICS_QNX_KINEMATICS_HPP
#define QNXKINEMATICS_QNX_KINEMATICS_HPP

#include <array>
#include <cstddef>
#include <cstdint>

namespace qnxkinematics {

static constexpr std::size_t kDof = 3U;
static constexpr std::size_t kMaxKeepoutZones = 4U;

struct ArmConfig {
    std::array<double, kDof> link_lengths_m{0.45, 0.38, 0.22};
    std::array<double, kDof> max_joint_vel_rad_s{2.5, 2.5, 3.5};
    double singularity_w_crit{0.06};
    double dls_max_lambda{0.18};
    double sdf_cbf_alpha{6.0};
    uint64_t servo_timeout_ns{5000000ULL};  // 5 ms hard real-time servo deadline
};

struct KeepoutSphere {
    bool active{false};
    double cx_m{0.0};
    double cy_m{0.0};
    double radius_m{0.08};
};

struct Pose2D {
    double x_m{0.0};
    double y_m{0.0};
    double theta_rad{0.0};
};

struct JacobianAnalysis {
    double manipulability_w{0.0};  // Yoshikawa w = sqrt(det(J * J^T))
    double sigma_min{0.0};
    double sigma_max{0.0};
    double condition_number{0.0};  // kappa(J) = sigma_max / sigma_min
    double applied_lambda{0.0};
    bool near_singularity{false};
};

struct SdfBarrierVerdict {
    bool safe{true};
    double min_signed_dist_m{0.0};
    double cbf_value{0.0};  // d_dot + alpha * d >= 0
    int32_t nearest_zone_idx{-1};
};

struct KinematicsVerdict {
    bool authorized{false};
    int32_t errno_code{0};
    bool estop_tripped{false};
    Pose2D pose{};
    JacobianAnalysis jacobian{};
    SdfBarrierVerdict sdf{};
    std::array<double, kDof> joint_vel_rad_s{};
    uint64_t dt_ns{0};
};

namespace qnx_hal {
uint64_t sample_clock_cycles() noexcept;
uint64_t cycles_per_second() noexcept;
uint64_t cycles_to_ns(uint64_t delta_cycles, uint64_t cps) noexcept;
int32_t create_channel(uint32_t flags = 0U) noexcept;
int32_t destroy_channel(int32_t chid) noexcept;
bool is_channel_alive(int32_t chid) noexcept;
#ifndef __QNXNTO__
void host_reset() noexcept;
#endif
}  // namespace qnx_hal

class SurgicalKinematicsGuard {
public:
    explicit SurgicalKinematicsGuard(const ArmConfig& cfg = ArmConfig{}, uint64_t custom_cps = 0ULL) noexcept;

    bool add_keepout_zone(double cx_m, double cy_m, double radius_m) noexcept;
    void reset_estop(int32_t chid) noexcept;
    bool is_estopped() const noexcept { return estop_; }

    Pose2D forward_kinematics(const std::array<double, kDof>& q) const noexcept;

    void compute_jacobian(
        const std::array<double, kDof>& q,
        std::array<std::array<double, kDof>, 2>& out_j) const noexcept;

    JacobianAnalysis analyze_jacobian(
        const std::array<std::array<double, kDof>, 2>& j) const noexcept;

    std::array<double, kDof> solve_dls_ik(
        const std::array<double, kDof>& q,
        double vx_des,
        double vy_des,
        JacobianAnalysis* out_analysis = nullptr) const noexcept;

    SdfBarrierVerdict evaluate_sdf_barrier(
        const Pose2D& p,
        double vx,
        double vy) const noexcept;

    KinematicsVerdict step_servo(
        int32_t chid,
        const std::array<double, kDof>& q,
        double vx_des,
        double vy_des,
        uint64_t now_cycles) noexcept;

private:
    ArmConfig cfg_{};
    std::array<KeepoutSphere, kMaxKeepoutZones> zones_{};
    std::size_t zone_count_{0};
    uint64_t cps_{1000000000ULL};
    bool has_prev_cycle_{false};
    uint64_t prev_cycles_{0};
    bool estop_{false};
};

}  // namespace qnxkinematics

#endif  // QNXKINEMATICS_QNX_KINEMATICS_HPP
