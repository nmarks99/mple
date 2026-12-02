#pragma once
#include <vector>

namespace mple {

struct TrajectoryPoint {
    double time;
    std::vector<double> position;
    std::vector<double> velocity;
    std::vector<double> acceleration;
};

using Trajectory = std::vector<TrajectoryPoint>;

Trajectory build_trajectory(const std::vector<std::vector<double>>& states, double max_velocity,
                            double max_acceleration);

// One point per segment states[k-1] -> states[k]. time is the segment duration,
// velocity/acceleration are unsigned per-state-dimension values for synchronized trapezoidal motion.
Trajectory build_step_trajectory(const std::vector<std::vector<double>>& states, double max_velocity,
                                 double max_acceleration);

// Uniform joint-space interpolation. Each segment is split into equal steps so no state dimension changes
// by more than max_step per step. The first waypoint is included once, zero-length segments add no states.
std::vector<std::vector<double>> interpolate_path(const std::vector<std::vector<double>>& waypoints,
                                                  double max_step);

} // namespace mple
