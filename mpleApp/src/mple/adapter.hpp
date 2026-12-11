#pragma once
#include <vector>
#include <optional>
#include <string>

#include "mple/trajectory.hpp"

namespace mple {

/// \brief Stores configuration information needed to build
/// the MPLE system model.
struct ModelConfig {
    /// \brief Directory passed to Pinocchio for resolving `package://` mesh paths.
    std::string description_dir;
    /// \brief Full path to the robot URDF file.
    std::string urdf_path;
    /// \brief Full path to an SRDF file;
    /// empty disables self-collision checking.
    std::string srdf_path;
    /// \brief Name of the URDF base frame (must be rigidly attached to the URDF root).
    std::string base_frame;
    /// \brief Name of the URDF end-effector frame.
    std::string ee_frame;
};

/// \brief Abstract base class for implementing a system-specific adapter for MPLE.
///
/// All linear quantities are in meters and all angular quantities are in radians.
/// Cartesian poses are expressed in the configured base_frame as
/// `[x, y, z, rx, ry, rz]`, where `(rx, ry, rz)` are extrinsic XYZ (intrinsic ZYX)
/// roll-pitch-yaw angles (`R = Rz(rz) * Ry(ry) * Rx(rx)`).
class Adapter {
  public:
    virtual ~Adapter() = default;

    /// \brief Gets the model configuration for the system.
    /// \return ModelConfig describing the URDF, optional SRDF, and reference frames.
    virtual ModelConfig config() = 0;

    /// \brief Gets the current system state.
    /// \return State vector with one value per state dimension (meters or radians), in URDF joint order.
    virtual std::vector<double> get_state() const = 0;

    /// \brief Stops all active motion of the system.
    virtual void stop() const = 0;

    /// \brief Checks whether the system is currently in motion.
    /// \return True if the system is moving, false otherwise.
    virtual bool moving() const = 0;

    /// \brief Indicates the motion execution mode supported by this adapter.
    /// \return True if the system executes full trajectories via move(), false if it uses move_step().
    virtual bool supports_trajectory() const = 0;

    /// \brief Starts execution of a time-parameterized state trajectory.
    /// \param trajectory Sequence of time-stamped trajectory points (positions, velocities, accelerations).
    /// \return True if trajectory execution was started successfully, false otherwise.
    virtual bool move(const Trajectory& trajectory) const { return false; }

    /// \brief Starts synchronized point-to-point motion to a single target configuration.
    ///
    /// In `target`, `time` is the segment duration, `position` is the target state,
    /// `velocity` is the unsigned peak speed per state dimension, and `acceleration`
    /// is the unsigned acceleration per state dimension.
    ///
    /// \param target Target configuration and synchronized motion profile for one segment.
    /// \return True if the step move was started successfully, false otherwise.
    virtual bool move_step(const TrajectoryPoint& target) const { return false; }

    /// \brief Computes forward kinematics for the system.
    ///
    /// If not overridden by the derived class, higher layers (Driver) compute FK
    /// from the URDF model.
    ///
    /// \param state System state vector (one value per state dimension).
    /// \return End-effector pose `[x, y, z, rx, ry, rz]` in base_frame, or std::nullopt if unavailable.
    virtual std::optional<std::vector<double>> fk(const std::vector<double>& state) const {
        return std::nullopt;
    };

    /// \brief Computes inverse kinematics for the system.
    ///
    /// If not overridden by the derived class, higher layers (Driver) must provide IK.
    ///
    /// \param pose Target end-effector pose `[x, y, z, rx, ry, rz]` in base_frame.
    /// \return State vector achieving `pose`, or std::nullopt if no solution was found or IK is unavailable.
    virtual std::optional<std::vector<double>> ik(const std::vector<double>& pose) const {
        return std::nullopt;
    };
};

} // namespace mple
