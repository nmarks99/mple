#pragma once
#include "mple/adapter.hpp"
#include "mple/trajectory.hpp"
#include "mple/adapter_registry.hpp"
#include <mutex>
#include <vector>
#include <iostream>
#include <stdexcept>
#include <utility>
extern "C" {
#include "lua.h"
}

namespace mple {

/// \brief Adapter whose methods are implemented in a user provided lua script
class LuaAdapter : public Adapter {
  public:
    LuaAdapter(const char* script_path, const char* macros);
    ModelConfig config() override;
    std::vector<double> get_state() const override;
    void stop() const override;
    bool moving() const override;
    bool supports_trajectory() const override;
    bool move(const Trajectory& trajectory) const override;
    bool move_step(const TrajectoryPoint& target) const override;
    std::optional<std::vector<double>> fk(const std::vector<double>& state) const override;
    std::optional<std::vector<double>> ik(const std::vector<double>& tcp_pose) const override;

  private:
    lua_State* lua_state_;
    mutable std::recursive_mutex mutex_;

    bool lua_function_exists(const char* fn_name) const {
        std::lock_guard<std::recursive_mutex> lock(mutex_);
        const int type = lua_getglobal(lua_state_, fn_name);
        lua_pop(lua_state_, 1);
        return type == LUA_TFUNCTION;
    }

    std::vector<double> lua_table_to_vector_double(lua_State* L) const {
        if (!lua_istable(L, -1)) {
            throw std::runtime_error("Top of stack is not a table.");
        }

        size_t array_len = lua_rawlen(L, -1);
        std::vector<double> result;
        result.reserve(array_len);

        for (size_t i = 1; i <= array_len; ++i) {
            // Pushes table[i] to index -1; table moves to index -2
            lua_rawgeti(L, -1, i);

            if (lua_isnumber(L, -1)) {
                result.push_back(lua_tonumber(L, -1));
            } else {
                lua_pop(L, 1); // Clean up the invalid element
                throw std::runtime_error("Non-numeric value at index " + std::to_string(i));
            }

            lua_pop(L, 1); // Pop the element
        }

        return result;
    }

    std::array<double, 3> lua_tool_vector(lua_State* L, const char* field) const {
        lua_getfield(L, -1, field);
        if (lua_isnil(L, -1)) {
            lua_pop(L, 1);
            return {};
        }
        if (!lua_istable(L, -1) || lua_rawlen(L, -1) != 3) {
            throw std::runtime_error(std::string("Tool pose field '") + field + "' must be an array of 3 numbers");
        }
        std::array<double, 3> result;
        for (size_t i = 0; i < result.size(); ++i) {
            lua_rawgeti(L, -1, i + 1);
            if (lua_type(L, -1) != LUA_TNUMBER) {
                throw std::runtime_error(std::string("Tool pose field '") + field + "' must contain numbers");
            }
            result[i] = lua_tonumber(L, -1);
            lua_pop(L, 1);
        }
        lua_pop(L, 1);
        return result;
    }

    ToolPose lua_tool_pose(lua_State* L) const {
        if (!lua_istable(L, -1)) {
            throw std::runtime_error("Tool pose must be a table");
        }
        ToolPose pose;
        pose.position = lua_tool_vector(L, "position");
        pose.orientation = lua_tool_vector(L, "orientation");
        return pose;
    }

    ToolConfig lua_tool_config(lua_State* L) const {
        if (!lua_istable(L, -1)) {
            throw std::runtime_error("Model configuration field 'tool' must be a table");
        }
        ToolConfig tool;
        lua_getfield(L, -1, "frame");
        if (lua_type(L, -1) != LUA_TSTRING) {
            throw std::runtime_error("Tool field 'frame' must be a string");
        }
        tool.frame = lua_tostring(L, -1);
        lua_pop(L, 1);

        lua_getfield(L, -1, "shapes");
        if (!lua_istable(L, -1)) {
            throw std::runtime_error("Tool field 'shapes' must be an array");
        }
        const size_t count = lua_rawlen(L, -1);
        for (size_t i = 1; i <= count; ++i) {
            lua_rawgeti(L, -1, i);
            if (!lua_istable(L, -1)) {
                throw std::runtime_error("Tool shape at index " + std::to_string(i) + " must be a table");
            }
            ToolShape shape;
            lua_getfield(L, -1, "type");
            if (lua_type(L, -1) != LUA_TSTRING) {
                throw std::runtime_error("Tool shape field 'type' must be a string");
            }
            shape.type = lua_tostring(L, -1);
            lua_pop(L, 1);

            lua_getfield(L, -1, "dimensions");
            if (!lua_istable(L, -1)) {
                throw std::runtime_error("Tool shape field 'dimensions' must be an array of numbers");
            }
            const size_t dimensions = lua_rawlen(L, -1);
            for (size_t j = 1; j <= dimensions; ++j) {
                lua_rawgeti(L, -1, j);
                if (lua_type(L, -1) != LUA_TNUMBER) {
                    throw std::runtime_error("Tool shape field 'dimensions' must contain numbers");
                }
                shape.dimensions.push_back(lua_tonumber(L, -1));
                lua_pop(L, 1);
            }
            lua_pop(L, 1);

            lua_getfield(L, -1, "pose");
            if (!lua_isnil(L, -1)) {
                shape.pose = lua_tool_pose(L);
            }
            lua_pop(L, 1);
            tool.shapes.push_back(std::move(shape));
            lua_pop(L, 1);
        }
        lua_pop(L, 1);

        lua_getfield(L, -1, "tcp");
        if (!lua_isnil(L, -1)) {
            tool.tcp = lua_tool_pose(L);
        }
        lua_pop(L, 1);
        return tool;
    }

    ModelConfig lua_table_to_model_config(lua_State* L) const {
        if (!lua_istable(L, -1)) {
            throw std::runtime_error("Top of stack is not a table");
        }

        ModelConfig config;

        lua_getfield(L, -1, "description_dir");
        if (lua_type(L, -1) != LUA_TSTRING) {
            lua_pop(L, 1);
            throw std::runtime_error("Model configuration field 'description_dir' must be a string");
        }
        config.description_dir = lua_tostring(L, -1);
        lua_pop(L, 1);

        lua_getfield(L, -1, "urdf");
        if (lua_type(L, -1) != LUA_TSTRING) {
            lua_pop(L, 1);
            throw std::runtime_error("Model configuration field 'urdf' must be a string");
        }
        config.urdf_path = config.description_dir + "/" + lua_tostring(L, -1);
        lua_pop(L, 1);

        lua_getfield(L, -1, "srdf");
        if (!lua_isnil(L, -1)) {
            if (lua_type(L, -1) != LUA_TSTRING) {
                lua_pop(L, 1);
                throw std::runtime_error("Model configuration field 'srdf' must be a string");
            }
            config.srdf_path = config.description_dir + "/" + lua_tostring(L, -1);
        }
        lua_pop(L, 1);

        lua_getfield(L, -1, "base_frame");
        if (lua_type(L, -1) != LUA_TSTRING) {
            lua_pop(L, 1);
            throw std::runtime_error("Model configuration field 'base_frame' must be a string");
        }
        config.base_frame = lua_tostring(L, -1);
        lua_pop(L, 1);

        lua_getfield(L, -1, "ee_frame");
        if (lua_type(L, -1) != LUA_TSTRING) {
            lua_pop(L, 1);
            throw std::runtime_error("Model configuration field 'ee_frame' must be a string");
        }
        config.ee_frame = lua_tostring(L, -1);
        lua_pop(L, 1);

        lua_getfield(L, -1, "tool");
        if (!lua_isnil(L, -1)) {
            config.tool = lua_tool_config(L);
        }
        lua_pop(L, 1);

        return config;
    }

    void lua_push_vector(const std::vector<double>& v) const {
        lua_newtable(lua_state_);
        for (size_t i = 0; i < v.size(); ++i) {
            lua_pushnumber(lua_state_, v[i]);
            lua_rawseti(lua_state_, -2, i + 1);
        }
    }

    void lua_push_trajectory_point(const TrajectoryPoint& pt) const {
        lua_newtable(lua_state_);
        lua_pushnumber(lua_state_, pt.time);
        lua_setfield(lua_state_, -2, "time");
        lua_push_vector(pt.position);
        lua_setfield(lua_state_, -2, "position");
        lua_push_vector(pt.velocity);
        lua_setfield(lua_state_, -2, "velocity");
        lua_push_vector(pt.acceleration);
        lua_setfield(lua_state_, -2, "acceleration");
    }

    template <typename T>
    void lua_push_args (T val) const {
        if constexpr (std::is_arithmetic_v<T>) {
            lua_pushnumber(lua_state_, val);
        } else if constexpr (std::is_same_v<T, std::vector<double>>) {
            lua_push_vector(val);
        } else if constexpr (std::is_same_v<T, TrajectoryPoint>) {
            lua_push_trajectory_point(val);
        } else if constexpr (std::is_same_v<T, Trajectory>) {
            lua_newtable(lua_state_);
            for (size_t i = 0; i < val.size(); ++i) {
                lua_push_trajectory_point(val[i]);
                lua_rawseti(lua_state_, -2, i + 1);
            }
        } else {
            static_assert(sizeof(T) == 0, "Unsupported Lua argument type");
        }
    }

    // Used for functions which return void (nil in lua)
    struct LuaReturnVoid {};

    template <typename T, typename... Args>
    std::optional<T> call_lua_method(const char* fn_name, Args... args) const {
        // Return value
        T value{};

        if (lua_getglobal(lua_state_, fn_name) != LUA_TFUNCTION) {
            lua_pop(lua_state_, 1);
            return std::nullopt;
        }

        // Number of function arguments in the parameter pack
        constexpr std::size_t num_args = sizeof...(args);

        if constexpr (std::is_same_v<T, LuaReturnVoid>) {
            (lua_push_args(args), ...);

            lua_pcall(lua_state_, num_args, 1, 0);
            int return_type = lua_type(lua_state_, -1);
            value = LuaReturnVoid{};
            if (return_type != LUA_TNIL) {
                std::cout << "Return value ignored. " << std::string(fn_name) + " should return nil but is type " << return_type << "\n";
            }
        }

        if constexpr (std::is_same_v<T, bool>) {
            (lua_push_args(args), ...);

            lua_pcall(lua_state_, num_args, 1, 0);
            int return_type = lua_type(lua_state_, -1);
            if (return_type == LUA_TBOOLEAN) {
                value = lua_toboolean(lua_state_, -1);
            } else {
                lua_pop(lua_state_, 1);
                std::cout << std::string(fn_name) + " must return a bool, but doesn't\n";
                return std::nullopt;
                // throw std::runtime_error("move must return a bool, but doesn't");
            }
        }

        else if constexpr (std::is_arithmetic_v<T>) {
            (lua_push_args(args), ...);

            // Call the function
            lua_pcall(lua_state_, num_args, 1, 0);
            int return_type = lua_type(lua_state_, -1);

            // Checks that the return type is compatable with T
            if (return_type == LUA_TNUMBER) {
                value = lua_tonumber(lua_state_, -1);
            } else {
                lua_pop(lua_state_, 1);
                std::cerr << std::string(fn_name) + " must return a number, but doesn't\n";
                return std::nullopt;
            }
        }

        else if constexpr (std::is_same_v<T, std::vector<double>>) {
            (lua_push_args(args), ...);

            // Call the function
            lua_pcall(lua_state_, num_args, 1, 0);
            int return_type = lua_type(lua_state_, -1);

            // Checks that the return type is compatable with T
            if (return_type == LUA_TTABLE) {
                // TODO: ensure this succeeds
                value = lua_table_to_vector_double(lua_state_);
            } else {
                lua_pop(lua_state_, 1);
                // nil means generally that IK failed, otherwise perhaps user's lua method is just
                // using the wrong return type, so we say so in the error message here
                if (return_type != LUA_TNIL) {
                    std::cerr << std::string(fn_name) + " must return a table of numbers, but doesn't\n";
                }
                return std::nullopt;
            }
        }

        // TODO: support simple (lua only/non-URDF) configuration
        else if constexpr (std::is_same_v<T, ModelConfig>) {
            static_assert(num_args == 0);

            const int status = lua_pcall(lua_state_, 0, 1, 0);
            if (status != LUA_OK) {
                const char* error = lua_tostring(lua_state_, -1);
                std::cerr << "Error calling " << fn_name << ": "
                          << (error ? error : "unknown Lua error") << '\n';
                lua_pop(lua_state_, 1);
                return std::nullopt;
            }

            if (!lua_istable(lua_state_, -1)) {
                std::cerr << fn_name << " must return a table\n";
                lua_pop(lua_state_, 1);
                return std::nullopt;
            }

            const int stack_base = lua_gettop(lua_state_) - 1;
            try {
                value = lua_table_to_model_config(lua_state_);
            } catch (...) {
                lua_settop(lua_state_, stack_base);
                throw;
            }
        }

        lua_pop(lua_state_, 1);
        return value;
    }
};

} // namespace mple
