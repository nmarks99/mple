#include <array>
#include <exception>
#include <string>
#include <vector>

#include <epicsUnitTest.h>
#include <testMain.h>

#include "lua_adapter.hpp"

using namespace mple;

namespace {

LuaAdapter make_adapter(const char* test_case) {
    const std::string macros = std::string("TEST_CASE=") + test_case;
    return LuaAdapter(MPLE_TEST_LUA_ADAPTER, macros.c_str());
}

void expect_invalid(const char* test_case) {
    auto adapter = make_adapter(test_case);
    for (int i = 0; i < 2; ++i) {
        try {
            adapter.config();
            testFail("%s: no exception on attempt %d", test_case, i + 1);
        } catch (const std::runtime_error&) {
            testPass("%s: rejected on attempt %d", test_case, i + 1);
        }
    }
}

} // namespace

MAIN(testLuaAdapter) {
    testPlan(35);

    auto bare = make_adapter("bare");
    const auto bare_config = bare.config();
    testOk(!bare_config.tool && bare_config.urdf_path == "/description/robot.urdf", "bare config unchanged");

    auto adapter = make_adapter("valid");
    const auto config = adapter.config();
    testOk(config.tool && config.tool->frame == "tool0" && config.tool->shapes.size() == 2,
           "tool frame and shapes parsed");
    if (!config.tool || config.tool->shapes.size() != 2 || !config.tool->tcp) {
        testAbort("tool configuration is incomplete");
    }
    const auto& tool = *config.tool;
    testOk(tool.shapes[0].type == "box" && tool.shapes[0].dimensions == std::vector<double>({0.1, 0.2, 0.3}),
           "box type and dimensions parsed");
    testOk(tool.shapes[0].pose.position == std::array<double, 3>{0.01, 0.02, 0.03} &&
               tool.shapes[0].pose.orientation == std::array<double, 3>{0.4, 0.5, 0.6},
           "shape position and orientation parsed");
    testOk(tool.shapes[1].type == "cylinder" && tool.shapes[1].dimensions == std::vector<double>({0.04, 0.12}) &&
               tool.shapes[1].pose.position == std::array<double, 3>{} &&
               tool.shapes[1].pose.orientation == std::array<double, 3>{},
           "omitted shape pose defaults to identity");
    testOk(tool.tcp->position == std::array<double, 3>{0, 0, 0.15} &&
               tool.tcp->orientation == std::array<double, 3>{},
           "TCP pose parsed with default orientation");
    const auto repeated_config = adapter.config();
    testOk(repeated_config.tool && repeated_config.tool->shapes.size() == 2, "config can be read repeatedly");

    auto no_tcp = make_adapter("no_tcp");
    const auto no_tcp_config = no_tcp.config();
    testOk(no_tcp_config.tool && !no_tcp_config.tool->tcp, "TCP can be omitted");

    auto fk_no_tcp = make_adapter("fk_no_tcp");
    const auto fk_config = fk_no_tcp.config();
    testOk(fk_config.tool && !fk_config.tool->tcp, "Lua FK is allowed without a TCP override");
    auto ik_no_tcp = make_adapter("ik_no_tcp");
    const auto ik_config = ik_no_tcp.config();
    testOk(ik_config.tool && !ik_config.tool->tcp, "Lua IK is allowed without a TCP override");

    auto switching = make_adapter("switch");
    testOk(!switching.config().tool, "switching fixture starts with a valid config");
    try {
        switching.config();
        testFail("switching fixture did not reject invalid config");
    } catch (const std::runtime_error&) {
        testPass("switching fixture rejects invalid config");
    }
    testOk(!switching.config().tool, "config succeeds after a parsing error");

    for (const char* test_case : {"invalid_tool", "invalid_frame", "invalid_shapes", "invalid_shape",
                                  "invalid_type", "invalid_dimensions", "invalid_pose", "invalid_position",
                                  "invalid_orientation", "fk_tcp", "ik_tcp"}) {
        expect_invalid(test_case);
    }

    return testDone();
}
