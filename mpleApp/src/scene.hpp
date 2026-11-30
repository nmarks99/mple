#pragma once
#include <array>
#include <cstdint>
#include <istream>
#include <optional>
#include <string>
#include <unordered_map>
#include <variant>
#include <vector>
#include <cassert>
#include "scene_objects_schema.hpp"

#include <pvxs/nt.h>
#include <pvxs/server.h>
#include <pvxs/sharedpv.h>

namespace mple {

// All lengths are in meters and angles in radians

// 3D Cartesian coordinates
struct Position {
    Position() = default;
    Position(const std::vector<double>& pos) {
        assert(pos.size() == 3);
        x = pos[0];
        y = pos[1];
        z = pos[2];
    }
    Position(double xi, double yi, double zi) : x(xi), y(yi), z(zi) {}
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

struct Orientation {
    Orientation() = default;
    Orientation(const std::vector<double>& ori) {
        assert(ori.size() == 3);
        rx = ori[0];
        ry = ori[1];
        rz = ori[2];
    }
    Orientation(double rxi, double ryi, double rzi) : rx(rxi), ry(ryi), rz(rzi) {}
    double rx = 0.0;
    double ry = 0.0;
    double rz = 0.0;
};

struct Pose {
    Pose() = default;
    Pose(Position pos, Orientation ori) : position(pos), orientation(ori) {}
    Position position{};
    Orientation orientation{};
};

// Shape primitives
struct Box {
    double width;
    double height;
    double depth;
};
struct Sphere {
    double radius;
};
struct Cylinder {
    double radius;
    double height;
};

pvxs::TypeDef scene_objects_pva_type();

// PVA structure for eviz markers (see eviz docs/markers.md)
pvxs::TypeDef eviz_markers_pva_type();

using ScenePrimitive = std::variant<Box, Sphere, Cylinder>;

struct SceneShape {
    ScenePrimitive primitive;
    Pose pose;
};

// Display settings for eviz markers. Not used for planning.
struct Display {
    bool hidden = false;
    std::optional<std::array<double, 4>> color; // [r, g, b, a], each 0 to 1
};

// A scene object made up of one or more primitive shapes
struct SceneObject {
    static SceneObject from_quicktype(const std::string& name, const quicktype::SceneObjectValue& q_obj);
    static SceneObject from_pvxs_value(const pvxs::Value& value);

    std::string name;
    Pose pose;                                               // SceneObject pose in world frame
    std::vector<SceneShape> shapes;
    Display display{};

    void to_pvxs_value(pvxs::Value& value) const;
};

struct SceneDescription {
    static SceneDescription from_json(std::istream& input);
    static SceneDescription from_json(const std::string& file_path);

    // Throws std::invalid_argument if the value fails validation
    static SceneDescription from_pvxs_value(const pvxs::Value& value);

    pvxs::Value to_pvxs_value(uint64_t revision) const;

    // Adds an object to the world. If an object with the same name is already
    // present, it is overwritten.
    void add_object(SceneObject obj);

    // Adds object to the world specified in a json file
    void add_from_json(const std::string& file_path);

    // Removes an object from the world
    void remove_object(const std::string& name);

    // Checks if a point collides with any of the objects in the world
    // If there was a collision, the returned optional will contain the
    // string name of the object we collided with.
    std::optional<std::string> ee_check_point(const Position& point) const;

    // Map of the objects in the world, keyed by name
    std::unordered_map<std::string, SceneObject> objects;
};

// Converts a scene to an eviz_markers_pva_type() value.
// Each shape becomes one marker named "<object>_<n>" (n starting at 1) with its
// pose composed with the object pose.
pvxs::Value to_eviz_marker_value(const SceneDescription& scene);

// Same as above from a scene_objects_pva_type() value.
// Throws std::invalid_argument on invalid input.
pvxs::Value to_eviz_marker_value(const pvxs::Value& value);

} // namespace mple
