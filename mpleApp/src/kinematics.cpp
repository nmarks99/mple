#include "kinematics.hpp"

#include <algorithm>
#include <cmath>
#include <random>
#include <stdexcept>

#include <pinocchio/spatial.hpp>

namespace mple {

namespace {

void clamp_configuration(const SystemModel& sys, Eigen::VectorXd& q) {
    for (pinocchio::JointIndex i = 1; i < sys.model.joints.size(); ++i) {
        const auto& joint = sys.model.joints[i];
        if (joint.nq() == 1) {
            const auto iv = joint.idx_v();
            const auto iq = joint.idx_q();
            q[iq] = std::clamp(q[iq], sys.lower_limits[iv], sys.upper_limits[iv]);
        }
    }
}

std::vector<double> default_seed(const SystemModel& sys) {
    std::vector<double> seed(sys.state_dim, 0.0);
    for (std::size_t i = 0; i < sys.state_dim; ++i) {
        if (std::isfinite(sys.lower_limits[i]) && std::isfinite(sys.upper_limits[i])) {
            seed[i] = 0.5 * (sys.lower_limits[i] + sys.upper_limits[i]);
        }
    }
    return seed;
}

std::vector<double> random_seed(const SystemModel& sys, std::mt19937& rng) {
    std::vector<double> seed(sys.state_dim);
    for (std::size_t i = 0; i < sys.state_dim; ++i) {
        double lo = -M_PI;
        double hi = M_PI;
        if (std::isfinite(sys.lower_limits[i]) && std::isfinite(sys.upper_limits[i])) {
            lo = sys.lower_limits[i];
            hi = sys.upper_limits[i];
        }
        std::uniform_real_distribution<double> dist(lo, hi);
        seed[i] = dist(rng);
    }
    return seed;
}

bool solve_from_seed(const SystemModel& sys, pinocchio::Data& data, const pinocchio::SE3& target_root,
                     Eigen::VectorXd& q, const IKOptions& opts) {
    clamp_configuration(sys, q);
    pinocchio::Data::Matrix6x J(6, sys.model.nv);
    const double lambda_sq = opts.damping * opts.damping;

    for (int iter = 0; iter < opts.max_iterations; ++iter) {
        pinocchio::framesForwardKinematics(sys.model, data, q);
        const Eigen::Matrix<double, 6, 1> err =
            pinocchio::log6(data.oMf[sys.ee_frame_id].actInv(target_root)).toVector();
        if (err.norm() < opts.eps) {
            return true;
        }

        J.setZero();
        pinocchio::computeFrameJacobian(sys.model, data, q, sys.ee_frame_id, pinocchio::LOCAL, J);
        Eigen::Matrix<double, 6, 6> JJt = J * J.transpose();
        JJt.diagonal().array() += lambda_sq;
        const Eigen::VectorXd dq = J.transpose() * JJt.ldlt().solve(err);
        q = pinocchio::integrate(sys.model, q, dq * opts.dt);
        clamp_configuration(sys, q);
    }

    pinocchio::framesForwardKinematics(sys.model, data, q);
    const Eigen::Matrix<double, 6, 1> err =
        pinocchio::log6(data.oMf[sys.ee_frame_id].actInv(target_root)).toVector();
    return err.norm() < opts.eps;
}

} // namespace

// FIX: Generalize to any system
// Not all systems will have a pose in SE3
std::vector<double> forward_kinematics(const SystemModel& sys, const std::vector<double>& state) {
    const Eigen::VectorXd q = state_to_configuration(sys.model, state);
    pinocchio::Data data(sys.model);
    pinocchio::framesForwardKinematics(sys.model, data, q);
    // data.oMf is in the URDF root frame (g_re). Return the EE pose in the base frame: g_be = g_rb^-1 * g_re
    const pinocchio::SE3 pin_pose = sys.g_rb.actInv(data.oMf[sys.ee_frame_id]);

    const Eigen::Vector3d rpy = pinocchio::rpy::matrixToRpy(pin_pose.rotation());
    std::vector<double> pose = {
        pin_pose.translation().x(),
        pin_pose.translation().y(),
        pin_pose.translation().z(),
        rpy.x(),
        rpy.y(),
        rpy.z(),
    };
    return pose;
}

std::optional<std::vector<double>> inverse_kinematics(const SystemModel& sys, const std::vector<double>& pose,
                                                      const std::vector<double>& seed, const IKOptions& opts) {
    if (sys.state_dim < 6 || pose.size() != 6) {
        return std::nullopt;
    }
    if (!seed.empty() && seed.size() != sys.state_dim) {
        throw std::invalid_argument("Seed size (" + std::to_string(seed.size()) +
                                    ") does not match state_dim (" + std::to_string(sys.state_dim) + ")");
    }

    const pinocchio::SE3 target_base(pinocchio::rpy::rpyToMatrix(pose[3], pose[4], pose[5]),
                                     Eigen::Vector3d(pose[0], pose[1], pose[2]));
    const pinocchio::SE3 target_root = sys.g_rb * target_base;

    pinocchio::Data data(sys.model);
    const std::vector<double> initial_seed = seed.empty() ? default_seed(sys) : seed;
    Eigen::VectorXd q = state_to_configuration(sys.model, initial_seed);

    bool converged = solve_from_seed(sys, data, target_root, q, opts);
    if (!converged && opts.max_restarts > 0) {
        std::mt19937 rng(0x5eed1234u);
        for (int attempt = 0; attempt < opts.max_restarts; ++attempt) {
            q = state_to_configuration(sys.model, random_seed(sys, rng));
            if (solve_from_seed(sys, data, target_root, q, opts)) {
                converged = true;
                break;
            }
        }
    }

    if (!converged) {
        return std::nullopt;
    }

    std::vector<double> result = configuration_to_state(sys.model, q);
    if (!seed.empty()) {
        for (pinocchio::JointIndex i = 1; i < sys.model.joints.size(); ++i) {
            const auto& joint = sys.model.joints[i];
            if (joint.nq() == 2) {
                const auto iv = joint.idx_v();
                result[iv] = seed[iv] + std::remainder(result[iv] - seed[iv], 2.0 * M_PI);
            }
        }
    }
    return result;
}

} // namespace mple
