#include "system_model.hpp"
#include "mple/adapter.hpp"

#include <algorithm>
#include <cmath>
#include <memory>

#include <coal/shape/geometric_shapes.h>
#include <pinocchio/math.hpp>
#include <pinocchio/parsers/srdf.hpp>

namespace mple {

namespace {

pinocchio::SE3 tool_pose_to_se3(const ToolPose& pose) {
    const auto finite = [](double value) { return std::isfinite(value); };
    if (!std::all_of(pose.position.begin(), pose.position.end(), finite) ||
        !std::all_of(pose.orientation.begin(), pose.orientation.end(), finite)) {
        throw std::runtime_error("Tool pose values must be finite");
    }
    return pinocchio::SE3(pinocchio::rpy::rpyToMatrix(pose.orientation[0], pose.orientation[1],
                                                     pose.orientation[2]),
                          Eigen::Vector3d(pose.position[0], pose.position[1], pose.position[2]));
}

std::shared_ptr<coal::CollisionGeometry> tool_shape_geometry(const ToolShape& shape) {
    std::size_t dimensions;
    if (shape.type == "box") {
        dimensions = 3;
    } else if (shape.type == "sphere") {
        dimensions = 1;
    } else if (shape.type == "cylinder") {
        dimensions = 2;
    } else {
        throw std::runtime_error("Unknown tool shape type: " + shape.type);
    }
    if (shape.dimensions.size() != dimensions) {
        throw std::runtime_error("Wrong dimension count for tool shape: " + shape.type);
    }
    if (!std::all_of(shape.dimensions.begin(), shape.dimensions.end(),
                     [](double value) { return std::isfinite(value) && value > 0.0; })) {
        throw std::runtime_error("Tool shape dimensions must be finite and positive");
    }
    if (shape.type == "box") {
        return std::make_shared<coal::Box>(shape.dimensions[0], shape.dimensions[1], shape.dimensions[2]);
    }
    if (shape.type == "sphere") {
        return std::make_shared<coal::Sphere>(shape.dimensions[0]);
    }
    return std::make_shared<coal::Cylinder>(shape.dimensions[0], shape.dimensions[1]);
}

void add_tool_geometry(SystemModel& system, const ToolConfig& tool) {
    if (!system.model.existFrame(tool.frame)) {
        throw std::runtime_error("Tool frame not found: " + tool.frame);
    }
    if (tool.shapes.empty()) {
        throw std::runtime_error("Tool must have at least one shape");
    }
    const auto frame_id = system.model.getFrameId(tool.frame);
    const auto& frame = system.model.frames[frame_id];
    const auto robot_geometries = system.geom_model.ngeoms;
    for (std::size_t i = 0; i < tool.shapes.size(); ++i) {
        const auto& shape = tool.shapes[i];
        const auto name = "tool/" + std::to_string(i);
        if (system.geom_model.existGeometryName(name)) {
            throw std::runtime_error("Tool geometry name already exists: " + name);
        }
        const auto geometry = tool_shape_geometry(shape);
        const auto placement = frame.placement * tool_pose_to_se3(shape.pose);
        const auto tool_id = system.geom_model.addGeometryObject(
            pinocchio::GeometryObject(name, frame.parentJoint, frame_id, placement, geometry));
        for (pinocchio::GeomIndex robot_id = 0; robot_id < robot_geometries; ++robot_id) {
            if (system.geom_model.geometryObjects[robot_id].parentJoint != frame.parentJoint) {
                system.geom_model.addCollisionPair(pinocchio::CollisionPair(robot_id, tool_id));
            }
        }
    }
    if (tool.tcp) {
        const std::string tcp_name = "tool_tcp";
        if (system.model.existFrame(tcp_name)) {
            throw std::runtime_error("Tool TCP frame name already exists: " + tcp_name);
        }
        const pinocchio::Frame tcp_frame(tcp_name, frame.parentJoint, frame_id,
                                         frame.placement * tool_pose_to_se3(*tool.tcp), pinocchio::OP_FRAME);
        system.ee_frame_id = system.model.addFrame(tcp_frame);
    }
}

} // namespace

SystemModel build_system_model(const ModelConfig& config) {
    SystemModel system;
    pinocchio::urdf::buildModel(config.urdf_path, system.model);
    pinocchio::urdf::buildGeom(system.model, config.urdf_path, pinocchio::COLLISION, system.geom_model,
                               config.description_dir);
    if (!config.srdf_path.empty()) {
        system.geom_model.addAllCollisionPairs();
        pinocchio::srdf::removeCollisionPairs(system.model, system.geom_model, config.srdf_path);
    }
    if (!system.model.existFrame(config.base_frame, pinocchio::BODY)) {
        throw std::runtime_error("Base frame not found: " + config.base_frame);
    }
    if (!system.model.existFrame(config.ee_frame, pinocchio::BODY)) {
        throw std::runtime_error("End-effector frame not found: " + config.ee_frame);
    }
    init_joint_limits(system);
    system.base_frame_id = system.model.getFrameId(config.base_frame, pinocchio::BODY);
    system.ee_frame_id = system.model.getFrameId(config.ee_frame, pinocchio::BODY);

    const auto& base_frame = system.model.frames[system.base_frame_id];
    if (base_frame.parentJoint != 0) {
        throw std::runtime_error("Base frame must be fixed to the URDF root: " + config.base_frame);
    }
    system.g_rb = base_frame.placement;
    if (config.tool) {
        add_tool_geometry(system, *config.tool);
    }
    return system;
}

} // namespace mple
