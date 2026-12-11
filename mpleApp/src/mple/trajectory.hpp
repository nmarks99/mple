#pragma once
#include <vector>

namespace mple {

/// \brief Single point in a state-space trajectory.
///
/// The meaning of each field depends on which function created the point:
/// - For build_trajectory(), `time` is the cumulative timestamp from trajectory start
///   and `position`, `velocity`, `acceleration` are signed instantaneous values at `time`.
/// - For build_step_trajectory(), `time` is the segment duration, `position` is the
///   segment target state, and `velocity` / `acceleration` are unsigned per-dimension
///   peak speed and acceleration for a synchronized trapezoidal profile.
struct TrajectoryPoint {
    /// \brief Timestamp or segment duration, in seconds.
    double time;
    /// \brief State vector (one value per state dimension, meters or radians).
    std::vector<double> position;
    /// \brief Per-dimension velocity (meters/s or radians/s).
    std::vector<double> velocity;
    /// \brief Per-dimension acceleration (meters/s^2 or radians/s^2).
    std::vector<double> acceleration;
};

/// \brief Sequence of TrajectoryPoint values.
using Trajectory = std::vector<TrajectoryPoint>;

/// \brief Builds a time-optimal state-space trajectory through waypoints using TOPP-RA.
///
/// Fits a natural cubic spline parameterized by cumulative joint-space distance,
/// dropping consecutive waypoints within 1e-9 of the previous one, and computes a
/// time-optimal parameterization starting and ending at rest.
///
/// \param states Sequence of state waypoints (at least two distinct waypoints, all same dimension).
/// \param max_velocity Positive finite scalar velocity limit applied to every state dimension.
/// \param max_acceleration Positive finite scalar acceleration limit applied to every state dimension.
/// \return Time-parameterized Trajectory starting at t = 0.
/// \throws std::invalid_argument If fewer than two distinct waypoints are given, waypoint sizes
///         differ, or velocity/acceleration limits are non-positive or non-finite.
/// \throws std::runtime_error If TOPP-RA fails to parameterize the path.
Trajectory build_trajectory(const std::vector<std::vector<double>>& states, double max_velocity,
                            double max_acceleration);

/// \brief Builds a synchronized point-to-point step trajectory between consecutive waypoints.
///
/// Produces one TrajectoryPoint per segment `states[k-1] -> states[k]`. Each segment is
/// time-scaled by the state dimension with the largest displacement; all dimensions share
/// one ramp time and duration so motion stays on a straight line in state space.
/// Zero-displacement segments have `time = 0` and zero velocity/acceleration.
///
/// \param states Sequence of state waypoints (at least two, all same dimension).
/// \param max_velocity Positive finite scalar peak velocity limit applied to every state dimension.
/// \param max_acceleration Positive finite scalar acceleration limit applied to every state dimension.
/// \return Trajectory containing `states.size() - 1` segment points.
/// \throws std::invalid_argument If fewer than two waypoints are given, waypoint sizes differ,
///         or velocity/acceleration limits are non-positive or non-finite.
Trajectory build_step_trajectory(const std::vector<std::vector<double>>& states, double max_velocity,
                                 double max_acceleration);

/// \brief Uniformly interpolates a state-space path in joint space.
///
/// Each segment is divided into equal steps so that no state dimension changes by more
/// than `max_step` per step. The first waypoint is included once; zero-length segments
/// add no states.
///
/// \param waypoints Sequence of state waypoints (all same dimension); may be empty.
/// \param max_step Positive finite maximum per-dimension change allowed per step.
/// \return Interpolated sequence of states (empty if `waypoints` is empty).
/// \throws std::invalid_argument If `max_step` is non-positive or non-finite, or if
///         waypoint sizes differ.
std::vector<std::vector<double>> interpolate_path(const std::vector<std::vector<double>>& waypoints,
                                                  double max_step);

} // namespace mple
