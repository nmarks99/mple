#pragma once
#include <vector>
#include <optional>
#include <string>

#include "mple/trajectory.hpp"

namespace mple {

/// \brief Stores configuration information needed to build
/// the MPLE system model.
struct ModelConfig {
    std::string description_dir;
    std::string urdf_path;
    std::string srdf_path; // optional, empty disables self-collision checking
    std::string base_frame;
    std::string ee_frame;
};

/// \brief Abstract base class for implementing a system specific adapter for MPLE
class Adapter {
  public:
    virtual ~Adapter() = default;

    /// \brief Gets all the needed information about the system
    virtual ModelConfig config() = 0;

    /// \brief Gets the current system state (one value per state dimension)
    virtual std::vector<double> get_state() const = 0;

    /// \brief Stops all active motion of the system
    virtual void stop() const = 0;

    /// \brief Tells if the system is currenty in motion or not
    virtual bool moving() const = 0;

    /// \brief True if the system executes trajectories with move, false if it uses move_step
    virtual bool supports_trajectory() const = 0;

    /// \brief Starts execution of a time-scaled state trajectory.
    virtual bool move(const Trajectory& trajectory) const { return false; }

    /// \brief Starts synchronized motion to a single target configuration
    ///
    /// time is the segment duration, velocity is the peak speed of each state dimension
    /// and acceleration is the acceleration of each state dimension.
    virtual bool move_step(const TrajectoryPoint& target) const { return false; }

    /// \brief Computes forward kinematics for the system
    ///
    /// Computes the forward kinematics from the given state vector.
    /// If this method is not overriden but the derived class,
    /// higher layers (Driver) must provide FK
    virtual std::optional<std::vector<double>> fk(const std::vector<double>& state) const {
        return std::nullopt;
    };

    /// \brief Computes inverse kinematics for the system
    ///
    /// Computes the inverse kinematics from the given pose.
    /// If this method is not overriden but the derived class,
    /// higher layers (Driver) must provide IK
    virtual std::optional<std::vector<double>> ik(const std::vector<double>& pose) const {
        return std::nullopt;
    };
};

} // namespace mple
