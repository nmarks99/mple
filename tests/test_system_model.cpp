#include <cmath>
#include <stdexcept>
#include <string>

#include <epicsUnitTest.h>
#include <testMain.h>

#include "mple/adapter.hpp"
#include "system_model.hpp"

using namespace mple;

namespace {

ModelConfig ur_config() {
    ModelConfig config;
    config.description_dir = MPLE_TEST_DESCRIPTION_DIR;
    config.urdf_path = config.description_dir + "/ur5e.urdf";
    config.base_frame = "base";
    config.ee_frame = "tool0";
    return config;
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

MAIN(testSystemModel) {
    testPlan(11);

    auto config = ur_config();
    const auto bare = build_system_model(config);
    testOk(bare.state_dim == 6 && bare.model.nv == 6, "UR5e has six state values");
    testOk(bare.geom_model.ngeoms > 0 && bare.geom_model.collisionPairs.empty(),
           "collision geometry is loaded without self-collision pairs");
    testOk(bare.model.frames[bare.base_frame_id].name == "base" &&
               bare.model.frames[bare.ee_frame_id].name == "tool0",
           "configured base and end-effector frames are selected");
    testOk(bare.g_rb.isApprox(bare.model.frames[bare.base_frame_id].placement), "base pose is in root frame");
    testOk(bare.lower_limits.size() == 6 && bare.upper_limits.size() == 6 &&
               bare.lower_limits[0] < 0 && bare.upper_limits[0] > 0,
           "joint limits are initialized");

    config.srdf_path = config.description_dir + "/ur.srdf";
    const auto with_srdf = build_system_model(config);
    testOk(!with_srdf.geom_model.collisionPairs.empty(), "SRDF enables self-collision pairs");
    testOk(with_srdf.geom_model.ngeoms == bare.geom_model.ngeoms && with_srdf.state_dim == bare.state_dim,
           "SRDF leaves geometry and state dimensions unchanged");

    config = ur_config();
    config.urdf_path = config.description_dir + "/ur3e.urdf";
    const auto ur3e = build_system_model(config);
    testOk(ur3e.model.nq == 7 && ur3e.state_dim == 6 && std::isinf(ur3e.lower_limits[5]) &&
               std::isinf(ur3e.upper_limits[5]),
           "continuous joint limits and state dimension are preserved");

    config = ur_config();
    config.base_frame = "missing";
    expect_error(config, "Base frame not found");
    config.base_frame = "wrist_3_link";
    expect_error(config, "Base frame must be fixed");
    config.base_frame = "base";
    config.ee_frame = "missing";
    expect_error(config, "End-effector frame not found");

    return testDone();
}
