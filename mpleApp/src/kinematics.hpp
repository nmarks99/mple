#pragma once
#include <optional>
#include <vector>
#include "system_model.hpp"
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/math.hpp>
#include <pinocchio/multibody.hpp>
#include <pinocchio/parsers/urdf.hpp>

namespace mple {

struct IKOptions {
    double eps = 1e-4;
    int max_iterations = 200;
    double damping = 1e-2;
    double dt = 0.5;
    int max_restarts = 10;
};

std::vector<double> forward_kinematics(const SystemModel& sys, const std::vector<double>& state);

/// \brief Computes inverse kinematics for a target end-effector pose using damped least-squares (CLIK).
///
/// Requires a system with at least 6 DOF (`sys.state_dim >= 6`). Solutions are clamped to
/// joint position limits for revolute and prismatic joints. Continuous joints are unwrapped
/// to the turn closest to `seed` when a seed is provided.
///
/// \param sys System model containing the Pinocchio model, frames, and joint limits.
/// \param pose Target end-effector pose `[x, y, z, rx, ry, rz]` in the base frame (meters, radians).
/// \param seed Optional initial state guess (size `sys.state_dim`); defaults to limit midpoints or zeros.
/// \param opts Solver parameters (tolerance, iteration limit, damping, step size, random restarts).
/// \return State vector achieving `pose`, or `std::nullopt` if `state_dim < 6`, `pose.size() != 6`, or solver fails to converge.
std::optional<std::vector<double>> inverse_kinematics(const SystemModel& sys, const std::vector<double>& pose,
                                                      const std::vector<double>& seed = {},
                                                      const IKOptions& opts = {});

} // namespace mple
