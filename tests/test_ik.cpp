#include <cmath>
#include <random>
#include <stdexcept>
#include <vector>

#include "kinematics.hpp"
#include "system_model.hpp"

#include <epicsUnitTest.h>
#include <testMain.h>

#include <pinocchio/parsers/urdf.hpp>

using namespace mple;

namespace {

SystemModel load_model(const char* urdf_path, const char* base_frame, const char* ee_frame) {
    SystemModel sys;
    pinocchio::urdf::buildModel(urdf_path, sys.model);
    sys.base_frame_id = sys.model.getFrameId(base_frame, pinocchio::BODY);
    sys.ee_frame_id = sys.model.getFrameId(ee_frame, pinocchio::BODY);
    sys.g_rb = sys.model.frames[sys.base_frame_id].placement;
    init_joint_limits(sys);
    return sys;
}

bool poses_match(const std::vector<double>& a, const std::vector<double>& b, double tol = 1e-3) {
    if (a.size() != 6 || b.size() != 6) {
        return false;
    }
    const Eigen::Vector3d ta(a[0], a[1], a[2]);
    const Eigen::Vector3d tb(b[0], b[1], b[2]);
    if ((ta - tb).norm() > tol) {
        return false;
    }
    const Eigen::Matrix3d ra = pinocchio::rpy::rpyToMatrix(a[3], a[4], a[5]);
    const Eigen::Matrix3d rb = pinocchio::rpy::rpyToMatrix(b[3], b[4], b[5]);
    return ra.isApprox(rb, tol);
}

bool within_limits(const SystemModel& sys, const std::vector<double>& state) {
    if (state.size() != sys.state_dim) {
        return false;
    }
    for (std::size_t i = 0; i < sys.state_dim; ++i) {
        if (state[i] < sys.lower_limits[i] - 1e-9 || state[i] > sys.upper_limits[i] + 1e-9) {
            return false;
        }
    }
    return true;
}

} // namespace

MAIN(testIK) {
    testPlan(28);

    const SystemModel ur5e = load_model(MPLE_TEST_DESCRIPTION_DIR "/ur5e.urdf", "base", "tool0");

    // 1. UR5e random reachable FK -> IK -> FK round trips
    std::mt19937 rng(42);
    for (int trial = 0; trial < 10; ++trial) {
        std::vector<double> state(ur5e.state_dim);
        for (std::size_t i = 0; i < ur5e.state_dim; ++i) {
            std::uniform_real_distribution<double> dist(ur5e.lower_limits[i], ur5e.upper_limits[i]);
            state[i] = dist(rng);
        }
        const auto target_pose = forward_kinematics(ur5e, state);
        const auto sol = inverse_kinematics(ur5e, target_pose);
        testOk(sol.has_value() && within_limits(ur5e, *sol), "UR5e trial %d converged within limits", trial);
        const bool ok = sol.has_value() && poses_match(target_pose, forward_kinematics(ur5e, *sol));
        testOk(ok, "UR5e trial %d FK(IK(pose)) matches pose", trial);
    }

    // 2. UR5e seeded IK stays on the same branch
    {
        const std::vector<double> state = {-M_PI / 2, -M_PI / 2, -M_PI / 2, -M_PI / 2, M_PI / 2, 0.2};
        const auto target_pose = forward_kinematics(ur5e, state);
        std::vector<double> seed = state;
        for (double& x : seed) {
            x += 0.05;
        }
        const auto sol = inverse_kinematics(ur5e, target_pose, seed);
        testOk(sol.has_value(), "UR5e seeded IK converged");
        double max_diff = 1e9;
        if (sol.has_value()) {
            max_diff = 0.0;
            for (std::size_t i = 0; i < state.size(); ++i) {
                max_diff = std::max(max_diff, std::abs((*sol)[i] - state[i]));
            }
        }
        testOk(max_diff < 1e-2, "UR5e seeded IK recovered same branch (max_diff=%.6f)", max_diff);
    }

    // 3. UR3e continuous joint (wrist_3, nq = 7, nv = 6) with multi-turn seed
    {
        const SystemModel ur3e = load_model(MPLE_TEST_DESCRIPTION_DIR "/ur3e.urdf", "base", "tool0");
        const std::vector<double> state = {0.3, -1.2, 1.0, -0.5, 0.7, 4.0 * M_PI + 0.4};
        const auto target_pose = forward_kinematics(ur3e, state);
        std::vector<double> seed = state;
        seed[5] -= 0.1;
        const auto sol = inverse_kinematics(ur3e, target_pose, seed);
        testOk(sol.has_value(), "UR3e continuous joint IK converged");
        const bool ok = sol.has_value() && poses_match(target_pose, forward_kinematics(ur3e, *sol));
        testOk(ok, "UR3e FK(IK(pose)) matches pose");
        const bool unwrapped = sol.has_value() && std::abs((*sol)[5] - seed[5]) <= M_PI + 1e-9;
        testOk(unwrapped, "UR3e continuous wrist_3 unwrapped near multi-turn seed");
    }

    // 4. Unreachable pose returns nullopt
    {
        const std::vector<double> unreachable = {5.0, 0.0, 0.0, 0.0, 0.0, 0.0};
        const auto sol = inverse_kinematics(ur5e, unreachable);
        testOk(!sol.has_value(), "Unreachable pose returns nullopt");
    }

    // 5. Underactuated robot (state_dim < 6) returns nullopt
    {
        const SystemModel rr = load_model(MPLE_TEST_DESCRIPTION_DIR "/rr_robot.urdf", "base_link", "tool0");
        const auto target_pose = forward_kinematics(rr, {0.5, -0.3});
        const auto sol = inverse_kinematics(rr, target_pose);
        testOk(!sol.has_value(), "Underactuated robot (state_dim < 6) returns nullopt");
    }

    // 6. Invalid seed size throws std::invalid_argument
    {
        const auto target_pose = forward_kinematics(ur5e, {0.0, -1.0, 1.0, 0.0, 0.0, 0.0});
        bool threw = false;
        try {
            (void)inverse_kinematics(ur5e, target_pose, {0.0, 0.0});
        } catch (const std::invalid_argument&) {
            threw = true;
        }
        testOk(threw, "Invalid seed size throws std::invalid_argument");
    }

    return testDone();
}
