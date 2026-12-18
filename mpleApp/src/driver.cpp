#include <thread>
#include <chrono>
#include <cmath>
#include <optional>
#include <map>
#include <mutex>
#include "driver.hpp"
#include "planner.hpp"
#include "rpc.hpp"
#include "mple/trajectory.hpp"
#include "kinematics.hpp"

#include <pinocchio/parsers/srdf.hpp>

#include "iocsh.h"
#include "epicsExport.h"

namespace mple {

namespace {

constexpr double PREVIEW_MAX_STEP = 0.02;
constexpr auto PREVIEW_FRAME_PERIOD = std::chrono::milliseconds(20);

} // namespace

Driver::Driver(const std::string& adapter_name, const std::string& prefix, const std::string& scene_objects_file) {

    // Find the adapter
    adapter_ = find_adapter(adapter_name);
    if (!adapter_) {
        throw std::runtime_error("Can't find adapter " + std::string(adapter_name));
    }

    // Get information about the system and build the model
    auto model_config = adapter_->config();
    try {
        pinocchio::urdf::buildModel(model_config.urdf_path, system_.model);
        pinocchio::urdf::buildGeom(
            system_.model, model_config.urdf_path,
            pinocchio::COLLISION, system_.geom_model, model_config.description_dir);
        if (!model_config.srdf_path.empty()) {
            system_.geom_model.addAllCollisionPairs();
            pinocchio::srdf::removeCollisionPairs(system_.model, system_.geom_model, model_config.srdf_path);
            printf("Self-collision checking enabled with %zu pairs from %s\n",
                   system_.geom_model.collisionPairs.size(), model_config.srdf_path.c_str());
        } else {
            printf("No SRDF given, self-collision checking disabled\n");
        }
        if (!system_.model.existFrame(model_config.base_frame, pinocchio::BODY)) {
            throw std::runtime_error("Base frame not found: " + model_config.base_frame);
        }
        if (!system_.model.existFrame(model_config.ee_frame, pinocchio::BODY)) {
            throw std::runtime_error("End-effector frame not found: " + model_config.ee_frame);
        }
        init_joint_limits(system_);
        system_.base_frame_id = system_.model.getFrameId(model_config.base_frame, pinocchio::BODY);
        system_.ee_frame_id = system_.model.getFrameId(model_config.ee_frame, pinocchio::BODY);

        // A frame's placement is relative to its parent joint. Joint 0 is the URDF root, so if the
        // base frame hangs off joint 0 its placement is its fixed pose in the root frame (g_rb).
        const auto& base_frame = system_.model.frames[system_.base_frame_id];
        if (base_frame.parentJoint != 0) {
            throw std::runtime_error("Base frame must be fixed to the URDF root: " + model_config.base_frame);
        }
        system_.g_rb = base_frame.placement;
    } catch (const std::exception& e) {
        std::cerr << "Failed to build system model from URDF: " << e.what() << std::endl;
        std::cerr << "MPLE aborting\n";
        return;
    }

    // Load scene objects file and create SceneDescription
    auto initial_scene = std::make_shared<SceneDescription>();
    if (!scene_objects_file.empty()) {
        initial_scene->add_from_json(scene_objects_file);
        printf("Loaded scene objects from json file %s\n", scene_objects_file.c_str());
    }
    scene_description_ = initial_scene;

    // Create collision checker
    collision_checker_ = std::make_shared<CollisionChecker>(system_, *scene_description_);

    // Set initial value of scene objects PV from planning scene
    scene_objects_value_ = scene_description_->to_pvxs_value(scene_revision_);
    eviz_markers_value_ = to_eviz_marker_value(*scene_description_);
    scene_objects_pv_.onPut([this](pvxs::server::SharedPV& pv,
                                   std::unique_ptr<pvxs::server::ExecOp>&& op,
                                   pvxs::Value&& value) {
        scene_objects_put_callback(pv, std::move(op), std::move(value));
    });
    scene_objects_pv_.open(scene_objects_value_);
    eviz_markers_pv_.open(eviz_markers_value_);
    pvxs::ioc::server().addPV(prefix + "SceneObjects", scene_objects_pv_);
    pvxs::ioc::server().addPV(prefix + "Markers", eviz_markers_pv_);

    // Create status PV
    // TODO: is this properly updated/should it have any more fields?
    namespace M = pvxs::members;
    status_value_ = pvxs::TypeDef(pvxs::TypeCode::Struct, {
        M::Bool("running"),
        M::UInt32("iter"),
        M::UInt32("max")
    }).create();
    status_pv_.open(status_value_);
    pvxs::ioc::server().addPV(prefix + "Status", status_pv_);

    // Used to stop a running mple task
    stop_value_ = pvxs::nt::NTScalar{}.create();
    stop_pv_.onPut([this](pvxs::server::SharedPV& pv,
                          std::unique_ptr<pvxs::server::ExecOp>&& op,
                          pvxs::Value&& value) {
        stop_rpc_callback(std::move(op), std::move(value));
    });
    stop_pv_.open(stop_value_);
    pvxs::ioc::server().addPV(prefix + "Stop", stop_pv_);

    // Validate
    validate_pv_.onRPC([this](pvxs::server::SharedPV& pv,
                          std::unique_ptr<pvxs::server::ExecOp>&& op,
                          pvxs::Value&& request_value) {
        validate_rpc_callback(std::move(op), std::move(request_value));
    });
    pvxs::ioc::server().addPV(prefix + "Validate", validate_pv_);

    // GetState
    get_state_pv_.onRPC([this](pvxs::server::SharedPV& pv,
                          std::unique_ptr<pvxs::server::ExecOp>&& op,
                          pvxs::Value&& request_value) {
        get_state_rpc_callback(std::move(op), std::move(request_value));
    });
    pvxs::ioc::server().addPV(prefix + "GetState", get_state_pv_);

    // Plan
    plan_pv_.onRPC([this](pvxs::server::SharedPV& pv,
                          std::unique_ptr<pvxs::server::ExecOp>&& op,
                          pvxs::Value&& request_value) {
        plan_rpc_callback(std::move(op), std::move(request_value));
    });
    pvxs::ioc::server().addPV(prefix + "Plan", plan_pv_);

    // Execute
    execute_pv_.onRPC([this](pvxs::server::SharedPV& pv,
                          std::unique_ptr<pvxs::server::ExecOp>&& op,
                          pvxs::Value&& request_value) {
        execute_rpc_callback(std::move(op), std::move(request_value));
    });
    pvxs::ioc::server().addPV(prefix + "Execute", execute_pv_);

    // Forward Kinematics
    fk_pv_.onRPC([this](pvxs::server::SharedPV& pv,
                          std::unique_ptr<pvxs::server::ExecOp>&& op,
                          pvxs::Value&& request_value) {
        fk_rpc_callback(std::move(op), std::move(request_value));
    });
    pvxs::ioc::server().addPV(prefix + "ComputeFK", fk_pv_);

    // Inverse Kinematics
    ik_pv_.onRPC([this](pvxs::server::SharedPV& pv,
                          std::unique_ptr<pvxs::server::ExecOp>&& op,
                          pvxs::Value&& request_value) {
        ik_rpc_callback(std::move(op), std::move(request_value));
    });
    pvxs::ioc::server().addPV(prefix + "ComputeIK", ik_pv_);

    // Plan preview
    preview_state_value_ = pvxs::nt::NTScalar{pvxs::TypeCode::Float64A}.create();
    preview_state_value_["value"] = pvxs::shared_array<double>(system_.state_dim, 0.0).freeze();
    preview_state_pv_.open(preview_state_value_);
    pvxs::ioc::server().addPV(prefix + "PlanPreviewState", preview_state_pv_);

    preview_active_value_ = pvxs::nt::NTScalar{pvxs::TypeCode::Int32}.create();
    preview_active_value_["value"] = 0;
    preview_active_pv_.open(preview_active_value_);
    pvxs::ioc::server().addPV(prefix + "PlanPreviewActive", preview_active_pv_);

    run_plan_preview_pv_.onRPC([this](pvxs::server::SharedPV& pv,
                          std::unique_ptr<pvxs::server::ExecOp>&& op,
                          pvxs::Value&& request_value) {
        run_plan_preview_rpc_callback(std::move(op), std::move(request_value));
    });
    pvxs::ioc::server().addPV(prefix + "RunPlanPreview", run_plan_preview_pv_);
}

Driver::SceneSnapshot Driver::scene_snapshot() {
    std::lock_guard<std::mutex> lock(scene_mutex_);
    return {scene_description_, collision_checker_};
}

std::optional<std::string> Driver::check_state_collision(const SceneSnapshot& snapshot,
                                                         CollisionChecker::Workspace& ws,
                                                         const std::vector<double>& state) {

    // The EE point check stands in for tool geometry, which the robot model does not include yet
    auto pose = adapter_->fk(state);
    if (!pose) {
        pose = forward_kinematics(system_, state);
    }
    const Position position{pose->at(0), pose->at(1), pose->at(2)};
    if (auto hit = snapshot.scene->ee_check_point(position)) {
        return "end effector collides with " + *hit;
    }

    return snapshot.checker->check(state, ws);
}

std::optional<std::string> Driver::check_path_collision(const SceneSnapshot& snapshot,
                                                        CollisionChecker::Workspace& ws,
                                                        const std::vector<std::vector<double>>& waypoints,
                                                        double resolution) {
    if (waypoints.empty()) {
        return std::nullopt;
    }
    if (auto hit = check_state_collision(snapshot, ws, waypoints.front())) {
        return hit;
    }
    std::vector<double> state(system_.state_dim);
    for (size_t k = 1; k < waypoints.size(); ++k) {
        const auto& a = waypoints[k - 1];
        const auto& b = waypoints[k];
        double dist_sq = 0.0;
        for (size_t i = 0; i < state.size(); ++i) {
            dist_sq += (b[i] - a[i]) * (b[i] - a[i]);
        }
        const auto steps = static_cast<size_t>(std::ceil(std::sqrt(dist_sq) / resolution));
        for (size_t j = 1; j <= steps; ++j) {
            const double t = static_cast<double>(j) / static_cast<double>(steps);
            for (size_t i = 0; i < state.size(); ++i) {
                state[i] = a[i] + t * (b[i] - a[i]);
            }
            if (auto hit = check_state_collision(snapshot, ws, state)) {
                return hit;
            }
        }
    }
    return std::nullopt;
}

void Driver::scene_objects_put_callback(pvxs::server::SharedPV& pv,
                                        std::unique_ptr<pvxs::server::ExecOp>&& op,
                                        pvxs::Value&& put_value) {
    std::shared_ptr<const SceneDescription> new_scene;
    std::shared_ptr<const CollisionChecker> new_checker;
    uint64_t submitted_revision = 0;
    try {
        new_scene = std::make_shared<const SceneDescription>(SceneDescription::from_pvxs_value(put_value));
        new_checker = std::make_shared<const CollisionChecker>(system_, *new_scene);
        submitted_revision = put_value["revision"].as<uint64_t>();
    } catch (const std::exception& e) {
        op->error(std::string("Invalid scene: ") + e.what());
        return;
    }

    std::lock_guard<std::mutex> lock(scene_mutex_);

    if (submitted_revision != scene_revision_) {
        op->error("Scene revision conflict: current revision is " + std::to_string(scene_revision_) +
                  ", got " + std::to_string(submitted_revision));
        return;
    }

    auto new_value = new_scene->to_pvxs_value(scene_revision_ + 1);
    scene_description_ = std::move(new_scene);
    collision_checker_ = std::move(new_checker);
    ++scene_revision_;
    scene_objects_value_ = new_value;
    pv.post(scene_objects_value_);
    op->reply();

    // also post the markers for eviz
    eviz_markers_value_ = to_eviz_marker_value(*scene_description_);
    eviz_markers_pv_.post(eviz_markers_value_);
}

void Driver::stop_rpc_callback(std::unique_ptr<pvxs::server::ExecOp>&& op,
                          pvxs::Value&& request_value) {
    auto expected = ExecutionState::Running;
    if (execution_state_.compare_exchange_strong(expected, ExecutionState::StopRequested)) {
        adapter_->stop();
    }
    cancel_preview();
    op->reply();
}

void Driver::get_state_rpc_callback(std::unique_ptr<pvxs::server::ExecOp>&& op,
                          pvxs::Value&& request_value) {
    StateResponse response;
    std::vector<double> state;
    try {
        state = adapter_->get_state();
    } catch (const std::exception& e) {
        response.valid = false;
        response.description = std::string("Failed to get system state from adapter: ") + e.what();
        op->reply(to_value(response));
        return;
    }
    if (state.size() != system_.state_dim) {
        response.valid = false;
        response.description = "Adapter returned " + std::to_string(state.size()) + " state values, expected " +
                               std::to_string(system_.state_dim);
        op->reply(to_value(response));
        return;
    }
    response.state = pvxs::shared_array<double>(state.begin(), state.end()).freeze();
    response.valid = true;
    response.description = "Success";
    op->reply(to_value(response));
}

void Driver::plan_rpc_callback(std::unique_ptr<pvxs::server::ExecOp>&& op,
                          pvxs::Value&& request_value) {

    PlanResponse response;
    std::optional<PlanRequest> request;
    try {
        request = build_plan_request(request_value, system_.state_dim);
    } catch (const std::exception& e) {
        std::cerr << e.what() << std::endl;
    }

    if (!request) {
        printf("Failed to build PlanRequest\n");
        response.valid = false;
        response.description = "Invalid request";
        op->reply(to_value(response));
        return;
    }

    std::shared_ptr<pvxs::server::ExecOp> shared_op(std::move(op));
    auto plan_task = [this, op = shared_op, req = std::move(request.value())]() {
        PlanResponse response;
        try {
            auto scene_now = scene_snapshot();
            std::mutex ws_mutex;
            std::map<std::thread::id, CollisionChecker::Workspace> workspaces;

            PlanParams params;
            params.start.assign(req.start.begin(), req.start.end());
            if (params.start.empty()) {
                std::cout << "No starting state provided, using current state as start\n";
                params.start = adapter_->get_state();
            }
            params.goal.assign(req.goal.begin(), req.goal.end());
            params.lower_limits = system_.lower_limits;
            params.upper_limits = system_.upper_limits;
            params.planning_time = req.planning_time;
            params.algo = req.planner;
            params.resolution = req.resolution;
            params.is_state_valid = [this, &scene_now, &ws_mutex, &workspaces](const std::vector<double>& state) {
                CollisionChecker::Workspace* ws;
                {
                    std::lock_guard<std::mutex> lock(ws_mutex);
                    auto it = workspaces.find(std::this_thread::get_id());
                    if (it == workspaces.end()) {
                        it = workspaces.emplace(std::this_thread::get_id(), scene_now.checker->make_workspace())
                                 .first;
                    }
                    ws = &it->second;
                }
                return !check_state_collision(scene_now, *ws, state);
            };

            PlanResult result = plan(params);
            response.valid = result.valid;
            response.description = std::move(result.description);
            response.trajectory =
                pvxs::shared_array<double>(result.trajectory_flat.begin(), result.trajectory_flat.end()).freeze();
        } catch (const std::exception& e) {
            response.valid = false;
            response.description = std::string("Planning failed: ") + e.what();
        }
        op->reply(to_value(response));
    };

    try {
        std::thread(std::move(plan_task)).detach();
    } catch (const std::exception& e) {
        response.valid = false;
        response.description = std::string("Failed to start planning thread: ") + e.what();
        shared_op->reply(to_value(response));
    }
}

void Driver::fk_rpc_callback(std::unique_ptr<pvxs::server::ExecOp>&& op,
                          pvxs::Value&& request_value) {
    FKResponse response;
    std::optional<FKRequest> request;
    try {
        request = build_fk_request(request_value, system_.state_dim);
    } catch (const std::exception& e) {
        std::cerr << e.what() << std::endl;
    }

    if (!request) {
        printf("Failed to build FKRequest\n");
        response.valid = false;
        response.description = "Invalid request";
        op->reply(to_value(response));
        return;
    }

    pvxs::shared_array<double> poses(request->states.size() * 6);
    size_t ind = 0;
    for (auto& wp : request->states) {
        auto pose = adapter_->fk(wp);
        if (!pose) {
            if (wp.size() != system_.state_dim) {
                response.valid = false;
                response.description = "MPLE FK requires " + std::to_string(system_.state_dim)
                    + " state values, but received " + std::to_string(wp.size());
                op->reply(to_value(response));
                return;
            }
            pose = forward_kinematics(system_, wp);
        }

        if (pose->size() != 6) {
            response.valid = false;
            response.description = "Forward kinematics must return six pose values";
            op->reply(to_value(response));
            return;
        }

        for (const double value : *pose) {
            poses[ind] = value;
            ++ind;
        }
    }

    response.valid = true;
    response.description = "Okay";
    response.poses = poses.freeze();
    op->reply(to_value(response));
}

void Driver::ik_rpc_callback(std::unique_ptr<pvxs::server::ExecOp>&& op,
                          pvxs::Value&& request_value) {
    IKResponse response;
    std::optional<IKRequest> request;
    try {
        request = build_ik_request(request_value);
    } catch (const std::exception& e) {
        std::cerr << e.what() << std::endl;
    }

    if (!request) {
        response.valid = false;
        response.description = "Invalid request";
        op->reply(to_value(response));
        return;
    }

    pvxs::shared_array<double> states(request->poses.size() * system_.state_dim);
    std::vector<double> seed = current_ik_seed();
    size_t ind = 0;
    for (const auto& wp : request->poses) {
        std::string error;
        auto state = solve_ik(wp, seed, error);
        if (!state) {
            response.valid = false;
            response.description = error;
            op->reply(to_value(response));
            return;
        }
        seed = *state;
        for (const auto& x : *state) {
            states[ind] = x;
            ind += 1;
        }
    }

    response.valid = true;
    response.description = "Okay";
    response.states = states.freeze();
    op->reply(to_value(response));
}

std::vector<double> Driver::current_ik_seed() {
    try {
        auto state = adapter_->get_state();
        if (state.size() == system_.state_dim) {
            return state;
        }
    } catch (const std::exception&) {
    }
    return {};
}

std::optional<std::vector<double>> Driver::solve_ik(const std::vector<double>& pose,
                                                    const std::vector<double>& seed, std::string& error) {
    auto state = adapter_->ik(pose);
    if (state) {
        if (state->size() != system_.state_dim) {
            error = "Adapter ik returned " + std::to_string(state->size()) + " state values, expected " +
                    std::to_string(system_.state_dim);
            return std::nullopt;
        }
        return state;
    }

    state = inverse_kinematics(system_, pose, seed);
    if (!state) {
        error = "Inverse kinematics failed";
        return std::nullopt;
    }
    return state;
}

void Driver::stop_preview_locked() {
    preview_stop_.store(true);
    if (preview_thread_.joinable()) {
        preview_thread_.join();
    }
    preview_stop_.store(false);
}

void Driver::cancel_preview() {
    std::lock_guard<std::mutex> lock(preview_mutex_);
    stop_preview_locked();
    preview_active_value_["value"] = 0;
    preview_active_pv_.post(preview_active_value_);
}

void Driver::run_plan_preview_rpc_callback(std::unique_ptr<pvxs::server::ExecOp>&& op,
                                           pvxs::Value&& request_value) {
    RunPlanPreviewResponse response;
    std::optional<RunPlanPreviewRequest> request;
    try {
        request = build_run_plan_preview_request(request_value, system_.state_dim);
    } catch (const std::exception& e) {
        std::cerr << e.what() << std::endl;
    }

    if (!request) {
        response.valid = false;
        response.description = "Invalid request";
        op->reply(to_value(response));
        return;
    }

    auto frames = interpolate_path(request->states, PREVIEW_MAX_STEP);

    auto preview_task = [this, frames = std::move(frames)]() {
        for (size_t k = 0; k < frames.size(); ++k) {
            if (preview_stop_.load()) {
                return;
            }
            preview_state_value_["value"] =
                pvxs::shared_array<double>(frames[k].begin(), frames[k].end()).freeze();
            preview_state_pv_.post(preview_state_value_);
            if (k == 0) {
                preview_active_value_["value"] = 1;
                preview_active_pv_.post(preview_active_value_);
            }
            std::this_thread::sleep_for(PREVIEW_FRAME_PERIOD);
        }
        preview_active_value_["value"] = 0;
        preview_active_pv_.post(preview_active_value_);
    };

    std::lock_guard<std::mutex> lock(preview_mutex_);
    stop_preview_locked();
    try {
        preview_thread_ = std::thread(std::move(preview_task));
    } catch (const std::exception& e) {
        response.valid = false;
        response.description = std::string("Failed to start preview thread: ") + e.what();
        op->reply(to_value(response));
        return;
    }

    response.valid = true;
    response.description = "Preview started";
    op->reply(to_value(response));
}

void Driver::execute_rpc_callback(std::unique_ptr<pvxs::server::ExecOp>&& op,
                          pvxs::Value&& request_value) {
    ExecuteResponse response;
    std::optional<ExecuteRequest> request;
    try {
        request = build_execute_request(request_value, system_.state_dim);
    } catch (const std::exception& e) {
        std::cerr << e.what() << std::endl;
    }

    if (!request) {
        response.error_code = -1;
        response.description = "Invalid request";
        op->reply(to_value(response));
        return;
    }

    auto expected = ExecutionState::Idle;
    if (!execution_state_.compare_exchange_strong(expected, ExecutionState::Running)) {
        response.error_code = -1;
        response.description = "Execution already running";
        op->reply(to_value(response));
        return;
    }
    cancel_preview();

    std::thread exec_thread;
    try {
        exec_thread = std::thread([req = std::move(request.value()), this]() {
            status_value_["running"] = true;
            status_value_["iter"] = 0;
            status_value_["max"] = req.waypoints.size();
            status_pv_.post(status_value_);

            try {
                if (adapter_->supports_trajectory()) {
                    execute_trajectory(req);
                } else {
                    execute_steps(req);
                }
            } catch (const std::exception& e) {
                std::cerr << "Execution failed: " << e.what() << "\n";
            } catch (...) {
                std::cerr << "Execution failed with unknown error\n";
            }

            status_value_["running"] = false;
            status_value_["iter"] = 0;
            status_pv_.post(status_value_);
            execution_state_.store(ExecutionState::Idle);
        });
    } catch (const std::exception& e) {
        execution_state_.store(ExecutionState::Idle);
        response.error_code = -1;
        response.description = std::string("Failed to start execution thread: ") + e.what();
        op->reply(to_value(response));
        return;
    }
    exec_thread.detach();

    response.error_code = 0;
    response.description = "Execution started";
    op->reply(to_value(response));
}

void Driver::execute_trajectory(const ExecuteRequest& req) {
    // Build the time parametrized trajectory with TOPP-RA
    Trajectory traj = build_trajectory(req.waypoints, req.speed, req.acceleration);

    if (execution_state_.load() == ExecutionState::StopRequested) {
        throw std::runtime_error("Execution stopped");
    }

    // Command the move
    if (!adapter_->move(traj)) {
        throw std::runtime_error("Error in adapter::move");
    }

    // Stop may have been requested while adapter::move was running.
    if (execution_state_.load() == ExecutionState::StopRequested) {
        adapter_->stop();
    }

    // Wait for the move to complete
    auto start = std::chrono::steady_clock::now();
    while (execution_state_.load() == ExecutionState::Running && adapter_->moving()) {
        auto now = std::chrono::steady_clock::now();
        auto elap_ms = std::chrono::duration_cast<std::chrono::milliseconds>(now - start);
        if (elap_ms.count() >= req.timeout * 1000.0) {
            std::cerr << "Execution timed out (" << req.timeout << " sec)\n";
            adapter_->stop();
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
}

void Driver::execute_steps(const ExecuteRequest& req) {
    constexpr auto START_TIMEOUT = std::chrono::milliseconds(500);
    constexpr double TARGET_TOLERANCE = 1e-3;

    // One synchronized point-to-point move per segment
    Trajectory steps = build_step_trajectory(req.waypoints, req.speed, req.acceleration);

    const auto start = std::chrono::steady_clock::now();
    const auto deadline = start + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                      std::chrono::duration<double>(req.timeout));

    auto at_target = [this](const std::vector<double>& target) {
        auto state = adapter_->get_state();
        if (state.size() != target.size()) {
            return false;
        }
        for (size_t i = 0; i < state.size(); ++i) {
            if (std::abs(state[i] - target[i]) > TARGET_TOLERANCE) {
                return false;
            }
        }
        return true;
    };

    for (size_t k = 0; k < steps.size(); ++k) {
        if (execution_state_.load() != ExecutionState::Running) {
            throw std::runtime_error("Execution stopped");
        }

        if (steps[k].time == 0.0) {
            status_value_["iter"] = k + 1;
            status_pv_.post(status_value_);
            continue;
        }

        if (!adapter_->move_step(steps[k])) {
            throw std::runtime_error("Error in adapter::move_step");
        }

        // Wait for motion to start. A short move may finish before moving() is observed true.
        const auto step_start = std::chrono::steady_clock::now();
        bool started = false;
        while (execution_state_.load() == ExecutionState::Running) {
            if (adapter_->moving()) {
                started = true;
                break;
            }
            if (std::chrono::steady_clock::now() - step_start >= START_TIMEOUT) {
                break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }

        if (execution_state_.load() == ExecutionState::StopRequested) {
            adapter_->stop();
            throw std::runtime_error("Execution stopped");
        }

        if (!started && !at_target(steps[k].position)) {
            adapter_->stop();
            throw std::runtime_error("Motion did not start for step " + std::to_string(k + 1));
        }

        // Wait for the step to complete
        while (execution_state_.load() == ExecutionState::Running && adapter_->moving()) {
            if (std::chrono::steady_clock::now() >= deadline) {
                adapter_->stop();
                throw std::runtime_error("Execution timed out (" + std::to_string(req.timeout) + " sec)");
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }

        if (execution_state_.load() == ExecutionState::StopRequested) {
            adapter_->stop();
            throw std::runtime_error("Execution stopped");
        }

        status_value_["iter"] = k + 1;
        status_pv_.post(status_value_);
    }
}

void Driver::validate_rpc_callback(std::unique_ptr<pvxs::server::ExecOp>&& op,
                          pvxs::Value&& request_value) {

    ValidateResponse response;
    std::optional<ValidateRequest> request;
    try {
        request = build_validate_request(request_value, system_.state_dim);
    } catch (const std::exception& e) {
        std::cerr << e.what() << std::endl;
    }

    if (!request) {
        response.valid = false;
        response.description = "Invalid request";
        op->reply(to_value(response));
        return;
    }

    auto scene_now = scene_snapshot();
    auto ws = scene_now.checker->make_workspace();

    // Collision, workspace, and state limit checks require both the state
    // and TCP pose, hence why we need FK and IK depending on
    // which waypoints were given to the Validate method
    std::optional<std::string> hit;
    if (!request->states.empty()) {
        hit = check_path_collision(scene_now, ws, request->states, request->resolution);
    } else if (!request->poses.empty()) {
        std::vector<double> seed = current_ik_seed();
        for (const auto& wp : request->poses) {
            std::string error;
            auto state = solve_ik(wp, seed, error);
            if (!state) {
                response.valid = false;
                response.description = error;
                op->reply(to_value(response));
                return;
            }
            seed = *state;
            // TODO: check state and workspace limits
            hit = check_state_collision(scene_now, ws, *state);
            if (hit) {
                break;
            }
        }
    }

    if (hit) {
        response.valid = false;
        response.description = "Collision: " + *hit;
    } else {
        response.valid = true;
        response.description = "No collisions detected";
    }

    op->reply(to_value(response));
}

} // namespace mple

// register function for iocsh
extern "C" void MpleDriverConfig(const char* adapter_name, const char* prefix, const char* scene_objects_file) {
    new mple::Driver(adapter_name, prefix, scene_objects_file);
}

static const iocshArg MpleDriverArg0 = {"Adapter name", iocshArgString};
static const iocshArg MpleDriverArg1 = {"IOC prefix", iocshArgString};
static const iocshArg MpleDriverArg2 = {"Scene json file", iocshArgString};
static const iocshArg* const MpleDriverArgs[3] = {&MpleDriverArg0, &MpleDriverArg1, &MpleDriverArg2};
static const iocshFuncDef MpleDriverFuncDef = {"MpleConfig", 3, MpleDriverArgs};

static void MpleDriverCallFunc(const iocshArgBuf* args) { MpleDriverConfig(args[0].sval, args[1].sval, args[2].sval); }

void MpleDriverRegister(void) { iocshRegister(&MpleDriverFuncDef, MpleDriverCallFunc); }

extern "C" {
epicsExportRegistrar(MpleDriverRegister);
}
