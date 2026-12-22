#pragma once
#include <pvxs/data.h>
#include <string>
#include <optional>
#include <vector>
#include "collisions.hpp"
#include "planner.hpp"

namespace mple {

struct StateResponse {
    bool valid = true;
    std::string description = "";
    pvxs::shared_array<const double> state;
};

pvxs::Value to_value(const StateResponse& response);

struct PlanRequest {
    pvxs::shared_array<const double> start = {};
    pvxs::shared_array<const double> goal = {};
    PlannerAlgorithm planner = PlannerAlgorithm::RRTConnect;
    double planning_time = 1.0;
    double resolution = DEFAULT_CHECK_RESOLUTION;
    double safety_margin = DEFAULT_SAFETY_MARGIN;
};

struct PlanResponse {
    bool valid = false;
    std::string description = "";
    pvxs::shared_array<const double> trajectory;
};

std::optional<PlanRequest> build_plan_request(const pvxs::Value& value, size_t num_states);

pvxs::Value to_value(const PlanResponse& response);

struct ValidateRequest {
    std::vector<std::vector<double>> states;
    std::vector<std::vector<double>> poses;
    double resolution = DEFAULT_CHECK_RESOLUTION;
    double safety_margin = 0.0;
};

struct ValidateResponse {
    bool valid = false;
    std::string description;
};

std::optional<ValidateRequest> build_validate_request(const pvxs::Value& value, size_t num_states);

pvxs::Value to_value(const ValidateResponse& response);


struct ExecuteRequest {
    std::vector<std::vector<double>> waypoints;
    double speed = 0.0;
    double acceleration = 0.0;
    double timeout = 300.0;
};

struct ExecuteResponse {
    int error_code = 0;
    std::string description;
};

std::optional<ExecuteRequest> build_execute_request(const pvxs::Value& value, size_t num_states);

pvxs::Value to_value(const ExecuteResponse& response);

struct FKRequest {
    std::vector<std::vector<double>> states;
};

struct FKResponse {
    bool valid = false;
    std::string description;
    pvxs::shared_array<const double> poses;
};

std::optional<FKRequest> build_fk_request(const pvxs::Value& value, size_t num_states);

pvxs::Value to_value(const FKResponse& response);

struct IKRequest {
    std::vector<std::vector<double>> poses;
};

struct IKResponse {
    bool valid = false;
    std::string description;
    pvxs::shared_array<const double> states;
};

std::optional<IKRequest> build_ik_request(const pvxs::Value& value);

pvxs::Value to_value(const IKResponse& response);

struct RunPlanPreviewRequest {
    std::vector<std::vector<double>> states;
};

struct RunPlanPreviewResponse {
    bool valid = false;
    std::string description;
};

std::optional<RunPlanPreviewRequest> build_run_plan_preview_request(const pvxs::Value& value,
                                                                   size_t num_states);

pvxs::Value to_value(const RunPlanPreviewResponse& response);

}
