#pragma once

#include <functional>
#include <optional>
#include <string>
#include <vector>

namespace mple {

/// \brief Supported OMPL geometric planning algorithms.
///
/// RRTConnect finds a feasible path and stops; all other algorithms optimize for
/// Euclidean path length in state space and use the full planning time.
/// AnytimePathShortening runs multiple planners in parallel across threads.
enum class PlannerAlgorithm {
    /// \brief Bidirectional RRT (feasible-only, default).
    RRTConnect,
    /// \brief Asymptotically optimal RRT*.
    RRTstar,
    /// \brief Batch Informed Trees (k-nearest BIT*).
    BITstar,
    /// \brief Advanced Batch Informed Trees (k-nearest ABIT*).
    ABITstar,
    /// \brief Effort Informed Trees (EIT*).
    EITstar,
    /// \brief Adaptively Informed Trees (AIT*).
    AITstar,
    /// \brief Bidirectional Lazy Informed Trees (BLIT*).
    BLITstar,
    /// \brief Asymptotically Optimal RRT-Connect.
    AORRTC,
    /// \brief Parallel planner ensemble with anytime path shortening.
    AnytimePathShortening
};

/// \brief Output of a motion planning request.
struct PlanResult {
    /// \brief True if an exact, collision-free path was found; false otherwise.
    bool valid = false;
    /// \brief Human-readable status message ("Success" on success, or the failure reason).
    std::string description;
    /// \brief Flattened sequence of planned states (`num_waypoints * state_dim` values, row-major).
    /// Empty when `valid` is false.
    std::vector<double> trajectory_flat;
};

/// \brief Default Euclidean state-space distance (radians or meters) between collision-checked states.
inline constexpr double DEFAULT_CHECK_RESOLUTION = 0.01;

/// \brief Callback that returns true if the given state vector is valid (e.g. collision-free).
///
/// Must be thread-safe when using PlannerAlgorithm::AnytimePathShortening, which invokes
/// it concurrently from multiple threads.
using StateValidityChecker = std::function<bool(const std::vector<double>&)>;

/// \brief Input parameters for plan().
struct PlanParams {
    /// \brief Start state vector (meters or radians, must be finite and within bounds).
    std::vector<double> start;
    /// \brief Goal state vector (same dimension as `start`, must be finite and within bounds).
    std::vector<double> goal;
    /// \brief Lower state bounds (same dimension as `start`).
    /// Pairing `-infinity` here with `+infinity` in `upper_limits` marks an unbounded
    /// (continuous) joint, whose planning bounds are set one full turn (2*pi) beyond `start` and `goal`.
    std::vector<double> lower_limits;
    /// \brief Upper state bounds (same dimension as `start`).
    /// Pairing `+infinity` here with `-infinity` in `lower_limits` marks a continuous joint.
    std::vector<double> upper_limits;
    /// \brief State validity callback used during planning and path verification.
    StateValidityChecker is_state_valid;
    /// \brief Planning time budget in seconds (must be > 0; capped at 30.0 s internally).
    double planning_time = 1.0;
    /// \brief Euclidean state-space distance between consecutive validity checks
    /// (must be finite, > 0, and smaller than the state space maximum extent).
    double resolution = DEFAULT_CHECK_RESOLUTION;
    /// \brief OMPL planning algorithm to use.
    PlannerAlgorithm algo = PlannerAlgorithm::RRTConnect;
};

/// \brief Parses a planner algorithm name into a PlannerAlgorithm enum value.
/// \param name Exact case-sensitive name matching an enumerator (e.g. `"RRTConnect"`, `"BITstar"`).
/// \return Matching PlannerAlgorithm, or std::nullopt if `name` is not recognized.
std::optional<PlannerAlgorithm> planner_from_string(const std::string& name);

/// \brief Plans a state-space path from `params.start` to `params.goal` using OMPL.
///
/// Validates inputs, solves in a RealVectorStateSpace bounded by `params.lower_limits` and
/// `params.upper_limits`, simplifies and interpolates the solution path, and returns the
/// flattened waypoints. Input validation or planning failures are reported via
/// `PlanResult::valid = false` and `PlanResult::description`.
///
/// \param params Planning problem specification, bounds, validity checker, and solver options.
/// \return PlanResult containing the flattened trajectory on success, or an error description on failure.
PlanResult plan(const PlanParams& params);

} // namespace mple
