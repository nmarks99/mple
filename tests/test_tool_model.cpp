#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include <epicsUnitTest.h>
#include <testMain.h>

#include "collisions.hpp"
#include "kinematics.hpp"
#include "mple/adapter.hpp"
#include "system_model.hpp"

using namespace mple;

namespace {

ModelConfig rr_config() {
    ModelConfig config;
    config.description_dir = MPLE_TEST_DESCRIPTION_DIR;
    config.urdf_path = config.description_dir + "/rr_robot.urdf";
    config.base_frame = "base_link";
    config.ee_frame = "tool0";
    return config;
}

ModelConfig ur_config() {
    ModelConfig config;
    config.description_dir = MPLE_TEST_DESCRIPTION_DIR;
    config.urdf_path = config.description_dir + "/ur5e.urdf";
    config.base_frame = "base";
    config.ee_frame = "tool0";
    return config;
}

SceneDescription box_at(const Position& position) {
    SceneDescription scene;
    scene.add_object(SceneObject{"target", Pose{position, {}}, {SceneShape{Box{0.02, 0.02, 0.02}, {}}}});
    return scene;
}

std::optional<std::string> check(const SystemModel& system, const SceneDescription& scene,
                                 const std::vector<double>& state) {
    const CollisionChecker checker(system, scene);
    auto workspace = checker.make_workspace();
    return checker.check(state, workspace);
}

pinocchio::SE3 pose_to_se3(const std::vector<double>& pose) {
    return pinocchio::SE3(pinocchio::rpy::rpyToMatrix(pose[3], pose[4], pose[5]),
                          Eigen::Vector3d(pose[0], pose[1], pose[2]));
}

void expect_error(const ModelConfig& config, const std::string& expected) {
    try {
        build_system_model(config);
        testFail("expected error containing '%s'", expected.c_str());
    } catch (const std::exception& e) {
        testOk(std::string(e.what()).find(expected) != std::string::npos, "expected error: %s", e.what());
    }
}

} // namespace

MAIN(testToolModel) {
    testPlan(38);

    auto config = rr_config();
    const auto bare = build_system_model(config);
    config.tool = ToolConfig{"tool0", {{"cylinder", {0.02, 0.3}, {{{0, 0, 0.15}}, {}}}}, std::nullopt};
    const auto tool = build_system_model(config);
    const auto tool_id = bare.geom_model.ngeoms;
    const auto& tool_geometry = tool.geom_model.geometryObjects[tool_id];
    testOk(tool.state_dim == bare.state_dim && tool.model.nv == bare.model.nv &&
               tool.geom_model.ngeoms == bare.geom_model.ngeoms + 1,
           "tool adds geometry without adding degrees of freedom");
    testOk(tool_geometry.name == "tool/0" && tool_geometry.parentFrame == tool.ee_frame_id &&
               tool_geometry.parentJoint == tool.model.frames[tool.ee_frame_id].parentJoint,
           "tool geometry is attached to tool0");
    testOk(tool.geom_model.collisionPairs.size() == 1 &&
               tool.geom_model.geometryObjects[tool.geom_model.collisionPairs[0].first].parentJoint !=
                   tool_geometry.parentJoint,
           "tool is paired with the other-joint link only");

    const auto target = box_at({0.55, 0, 0.25});
    const std::vector<double> zero{0, 0};
    testOk(!check(bare, target, zero), "bare arm misses the target box");
    const auto hit = check(tool, target, zero);
    testOk(hit && *hit == "tool/0 collides with target", "tool cylinder hits the target box");
    const auto rotated = box_at({0, 0.55, 0.25});
    const auto rotated_hit = check(tool, rotated, {M_PI / 2, 0});
    testOk(rotated_hit && *rotated_hit == "tool/0 collides with target", "tool moves with the robot");
    testOk(!check(tool, target, {M_PI / 2, 0}), "tool leaves the target after the robot rotates");

    config.tool->shapes[0].pose.orientation = {0, M_PI / 2, 0};
    const auto oriented = build_system_model(config);
    const auto oriented_hit = check(oriented, box_at({0.68, 0, 0.15}), zero);
    testOk(oriented_hit && *oriented_hit == "tool/0 collides with target", "shape orientation is applied");

    config.tool->shapes.push_back({"box", {0.04, 0.04, 0.04}, {{{0, 0, 0.5}}, {}}});
    const auto multiple = build_system_model(config);
    testOk(multiple.geom_model.ngeoms == bare.geom_model.ngeoms + 2 &&
               multiple.geom_model.collisionPairs.size() == 2,
           "multiple shapes do not generate tool-vs-tool pairs");
    const auto second_hit = check(multiple, box_at({0.55, 0, 0.5}), zero);
    testOk(second_hit && *second_hit == "tool/1 collides with target", "box primitive collides with scene");

    config = rr_config();
    config.tool = ToolConfig{"link1", {{"sphere", {0.02}, {{{0, 0, 0.15}}, {}}}}, std::nullopt};
    const auto link_tool = build_system_model(config);
    const auto link_hit = check(link_tool, box_at({0, 0, 0.15}), zero);
    testOk(link_hit && *link_hit == "tool/0 collides with target", "tool can attach to a non-EE frame");
    config.tool->frame = "joint1";
    const auto joint_tool = build_system_model(config);
    const auto joint_hit = check(joint_tool, box_at({0, 0, 0.15}), zero);
    testOk(joint_hit && *joint_hit == "tool/0 collides with target", "tool can attach to a joint frame");

    config = ur_config();
    config.tool = ToolConfig{"tool0", {{"sphere", {0.2}, {}}}, std::nullopt};
    const auto ur_tool = build_system_model(config);
    const auto ur_tool_id = ur_tool.geom_model.ngeoms - 1;
    const auto parent_joint = ur_tool.geom_model.geometryObjects[ur_tool_id].parentJoint;
    std::size_t expected_pairs = 0;
    for (pinocchio::GeomIndex i = 0; i < ur_tool_id; ++i) {
        if (ur_tool.geom_model.geometryObjects[i].parentJoint != parent_joint) {
            ++expected_pairs;
        }
    }
    testOk(ur_tool.geom_model.collisionPairs.size() == expected_pairs, "tool pairs cover other-joint geometries");
    const auto self_hit = check(ur_tool, {}, std::vector<double>(6, 0.0));
    testOk(self_hit && self_hit->find("tool/0") != std::string::npos &&
               self_hit->find(" (self)") != std::string::npos,
           "tool collides with the arm without an SRDF");

    config.srdf_path = config.description_dir + "/ur.srdf";
    const auto ur_srdf_tool = build_system_model(config);
    const auto srdf_tool_id = ur_srdf_tool.geom_model.ngeoms - 1;
    std::size_t srdf_tool_pairs = 0;
    for (const auto& pair : ur_srdf_tool.geom_model.collisionPairs) {
        if (pair.second == srdf_tool_id) {
            ++srdf_tool_pairs;
        }
    }
    testOk(srdf_tool_pairs == expected_pairs, "SRDF does not remove tool-vs-arm pairs");
    const auto srdf_hit = check(ur_srdf_tool, {}, std::vector<double>(6, 0.0));
    testOk(srdf_hit && srdf_hit->find("tool/0") != std::string::npos &&
               srdf_hit->find(" (self)") != std::string::npos,
           "tool collides with the arm with an SRDF");

    config = rr_config();
    config.tool = ToolConfig{"missing", {{"sphere", {0.1}, {}}}, std::nullopt};
    expect_error(config, "Tool frame not found");
    config.tool->frame = "tool0";
    config.tool->shapes.clear();
    expect_error(config, "at least one shape");
    config.tool->shapes = {{"sphere", {0.1}, {}}};
    config.tool->frame = "base_link";
    const auto root_tool = build_system_model(config);
    testOk(root_tool.geom_model.collisionPairs.size() == bare.geom_model.ngeoms,
           "a root-attached tool is checked against both moving links");
    config.tool->frame = "tool0";
    config.tool->shapes = {{"unknown", {0.1}, {}}};
    expect_error(config, "Unknown tool shape type");
    config.tool->shapes = {{"box", {0.1, 0.2}, {}}};
    expect_error(config, "dimension count");
    config.tool->shapes = {{"sphere", {0.1, 0.2}, {}}};
    expect_error(config, "dimension count");
    config.tool->shapes = {{"cylinder", {0.1}, {}}};
    expect_error(config, "dimension count");
    config.tool->shapes = {{"sphere", {0}, {}}};
    expect_error(config, "finite and positive");
    config.tool->shapes[0].dimensions[0] = -0.1;
    expect_error(config, "finite and positive");
    config.tool->shapes[0].dimensions[0] = std::numeric_limits<double>::infinity();
    expect_error(config, "finite and positive");
    config.tool->shapes[0].dimensions[0] = std::numeric_limits<double>::quiet_NaN();
    expect_error(config, "finite and positive");
    config.tool->shapes[0].dimensions[0] = 0.1;
    config.tool->shapes[0].pose.position[0] = std::numeric_limits<double>::quiet_NaN();
    expect_error(config, "pose values must be finite");
    config.tool->shapes[0].pose.position[0] = 0;
    config.tool->shapes[0].pose.orientation[0] = std::numeric_limits<double>::infinity();
    expect_error(config, "pose values must be finite");
    config.tool->shapes[0].pose.orientation[0] = 0;
    config.tool->tcp = ToolPose{};
    config.tool->tcp->position[0] = std::numeric_limits<double>::quiet_NaN();
    expect_error(config, "pose values must be finite");
    config.tool->tcp->position[0] = 0;
    config.tool->tcp->orientation[0] = std::numeric_limits<double>::infinity();
    expect_error(config, "pose values must be finite");

    config = ur_config();
    const auto ur_bare = build_system_model(config);
    const std::vector<double> state{-M_PI / 2, -M_PI / 2, -M_PI / 2, -M_PI / 2, M_PI / 2, 0.2};
    config.tool = ToolConfig{"tool0", {{"sphere", {0.01}, {}}},
                             ToolPose{{0.03, -0.02, 0.15}, {0.2, -0.3, 0.4}}};
    const auto tcp_system = build_system_model(config);
    const auto frame_id = tcp_system.model.getFrameId("tool0", pinocchio::BODY);
    const auto& tcp_frame = tcp_system.model.frames[tcp_system.ee_frame_id];
    testOk(tcp_frame.name == "tool_tcp" && tcp_frame.type == pinocchio::OP_FRAME &&
               tcp_frame.parentFrame == frame_id &&
               tcp_frame.parentJoint == tcp_system.model.frames[frame_id].parentJoint,
           "TCP frame is attached to the configured frame");
    testOk(tcp_system.state_dim == ur_bare.state_dim && tcp_system.model.nq == ur_bare.model.nq &&
               tcp_system.model.nv == ur_bare.model.nv,
           "TCP frame adds no degrees of freedom");
    const auto tcp_offset = pinocchio::SE3(pinocchio::rpy::rpyToMatrix(0.2, -0.3, 0.4),
                                            Eigen::Vector3d(0.03, -0.02, 0.15));
    const auto expected_tcp = pose_to_se3(forward_kinematics(ur_bare, state)) * tcp_offset;
    const auto tcp_pose = forward_kinematics(tcp_system, state);
    testOk(pose_to_se3(tcp_pose).isApprox(expected_tcp, 1e-9), "FK composes the TCP pose with tool0");
    auto seed = state;
    for (auto& value : seed) {
        value += 0.05;
    }
    const auto solution = inverse_kinematics(tcp_system, tcp_pose, seed);
    testOk(solution.has_value(), "TCP IK converges from a nearby seed");
    testOk(solution && pose_to_se3(forward_kinematics(tcp_system, *solution)).isApprox(expected_tcp, 1e-3),
           "TCP FK of IK solution matches the target");

    config.tool->frame = "wrist_2_link";
    const auto other_frame_tcp = build_system_model(config);
    const auto other_id = other_frame_tcp.model.getFrameId("wrist_2_link", pinocchio::BODY);
    pinocchio::Data data(other_frame_tcp.model);
    pinocchio::framesForwardKinematics(other_frame_tcp.model, data,
                                       state_to_configuration(other_frame_tcp.model, state));
    const auto expected_other = other_frame_tcp.g_rb.actInv(data.oMf[other_id] * tcp_offset);
    testOk(pose_to_se3(forward_kinematics(other_frame_tcp, state)).isApprox(expected_other, 1e-9),
           "TCP pose is relative to the attachment frame, not the original EE frame");

    config = rr_config();
    config.urdf_path = MPLE_TEST_TCP_DUPLICATE_URDF;
    config.ee_frame = "tool_tcp";
    config.tool = ToolConfig{"base_link", {{"sphere", {0.01}, {}}}, ToolPose{}};
    expect_error(config, "Tool TCP frame name already exists");

    return testDone();
}
