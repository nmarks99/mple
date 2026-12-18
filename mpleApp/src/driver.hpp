#pragma once

#include <atomic>
#include <memory>
#include <mutex>
#include <optional>
#include <thread>
#include <pvxs/iochooks.h>
#include <pvxs/nt.h>
#include <pvxs/server.h>
#include <pvxs/sharedpv.h>

#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/math.hpp>
#include <pinocchio/multibody.hpp>
#include <pinocchio/parsers/urdf.hpp>

#include "mple/adapter_registry.hpp"
#include "system_model.hpp"
#include "collisions.hpp"
#include "planner.hpp"
#include "rpc.hpp"
#include "scene.hpp"

namespace mple {

/// \brief Driver class which creates PVs and their callbacks for mple
class Driver {
  public:
    /// \brief Constructs a mple Driver instance
    /// \param adapter_name name of the adapter created earlier
    /// \param prefix prefix to give mple PVs
    /// \param scene_objects_file json filename defining scene objects
    Driver(const std::string& adapter_name, const std::string& prefix, const std::string& scene_objects_file);

  private:
    Adapter* adapter_;
    SystemModel system_;

    // Scene stuff
    std::mutex scene_mutex_;
    std::shared_ptr<const SceneDescription> scene_description_;
    std::shared_ptr<const CollisionChecker> collision_checker_;
    uint64_t scene_revision_ = 0;
    pvxs::Value scene_objects_value_;
    pvxs::server::SharedPV scene_objects_pv_ = pvxs::server::SharedPV::buildMailbox();
    pvxs::Value eviz_markers_value_;
    pvxs::server::SharedPV eviz_markers_pv_ = pvxs::server::SharedPV::buildReadonly();

    // Execution (motion) state
    // Could be expanded to show running for "long" running operations (e.g. planning)
    enum class ExecutionState {
        Idle,
        Running,
        StopRequested,
    };
    std::atomic<ExecutionState> execution_state_ = ExecutionState::Idle;

    // Status PV
    pvxs::Value status_value_;
    pvxs::server::SharedPV status_pv_ = pvxs::server::SharedPV::buildReadonly();

    // Stop PV
    pvxs::Value stop_value_;
    pvxs::server::SharedPV stop_pv_ = pvxs::server::SharedPV::buildMailbox();

    // PVs for all our provided services (via RPCs)
    pvxs::server::SharedPV plan_pv_ = pvxs::server::SharedPV::buildReadonly();
    pvxs::server::SharedPV validate_pv_ = pvxs::server::SharedPV::buildReadonly();
    pvxs::server::SharedPV execute_pv_ = pvxs::server::SharedPV::buildReadonly();
    pvxs::server::SharedPV ik_pv_ = pvxs::server::SharedPV::buildReadonly();
    pvxs::server::SharedPV fk_pv_ = pvxs::server::SharedPV::buildReadonly();
    pvxs::server::SharedPV get_state_pv_ = pvxs::server::SharedPV::buildReadonly();
    pvxs::server::SharedPV run_plan_preview_pv_ = pvxs::server::SharedPV::buildReadonly();

    // Plan preview. preview_mutex_ serializes stopping and starting preview_thread_, so at most one
    // preview thread runs and only it posts the preview PVs.
    std::mutex preview_mutex_;
    std::thread preview_thread_;
    std::atomic<bool> preview_stop_ = false;
    pvxs::Value preview_state_value_;
    pvxs::server::SharedPV preview_state_pv_ = pvxs::server::SharedPV::buildReadonly();
    pvxs::Value preview_active_value_;
    pvxs::server::SharedPV preview_active_pv_ = pvxs::server::SharedPV::buildReadonly();

    struct SceneSnapshot {
        std::shared_ptr<const SceneDescription> scene;
        std::shared_ptr<const CollisionChecker> checker;
    };

    SceneSnapshot scene_snapshot();

    std::optional<std::string> check_state_collision(const SceneSnapshot& snapshot,
                                                     CollisionChecker::Workspace& ws,
                                                     const std::vector<double>& state);

    // Checks the waypoints and the straight joint-space segments between them, with states spaced
    // at most resolution apart
    std::optional<std::string> check_path_collision(const SceneSnapshot& snapshot,
                                                    CollisionChecker::Workspace& ws,
                                                    const std::vector<std::vector<double>>& waypoints,
                                                    double resolution);

    void scene_objects_put_callback(pvxs::server::SharedPV& pv, std::unique_ptr<pvxs::server::ExecOp>&& op,
                                    pvxs::Value&& put_value);

    void get_state_rpc_callback(std::unique_ptr<pvxs::server::ExecOp>&& op, pvxs::Value&& request_value);

    void stop_rpc_callback(std::unique_ptr<pvxs::server::ExecOp>&& op, pvxs::Value&& put_value);

    void validate_rpc_callback(std::unique_ptr<pvxs::server::ExecOp>&& op, pvxs::Value&& request_value);

    void plan_rpc_callback(std::unique_ptr<pvxs::server::ExecOp>&& op, pvxs::Value&& request_value);

    void execute_rpc_callback(std::unique_ptr<pvxs::server::ExecOp>&& op, pvxs::Value&& request_value);

    void execute_trajectory(const ExecuteRequest& req);

    void execute_steps(const ExecuteRequest& req);

    void ik_rpc_callback(std::unique_ptr<pvxs::server::ExecOp>&& op, pvxs::Value&& request_value);

    std::vector<double> current_ik_seed();

    std::optional<std::vector<double>> solve_ik(const std::vector<double>& pose,
                                                const std::vector<double>& seed, std::string& error);

    void fk_rpc_callback(std::unique_ptr<pvxs::server::ExecOp>&& op, pvxs::Value&& request_value);

    // Stops and joins preview_thread_. Call with preview_mutex_ locked.
    void stop_preview_locked();

    // Stops the preview and hides it (PlanPreviewActive = 0)
    void cancel_preview();

    void run_plan_preview_rpc_callback(std::unique_ptr<pvxs::server::ExecOp>&& op,
                                       pvxs::Value&& request_value);

};

} // namespace mple
