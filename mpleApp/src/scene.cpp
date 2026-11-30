#include <algorithm>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <stdexcept>
#include <type_traits>
#include <unordered_set>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <nlohmann/json.hpp>
#include "scene.hpp"

namespace mple {

namespace {

// An empty color means no color
template <typename Array>
Display make_display(bool hidden, const Array& color, const std::string& context) {
    Display display{hidden, std::nullopt};
    if (color.size() == 0) {
        return display;
    }
    if (color.size() != 4) {
        throw std::invalid_argument(context + ": display color must contain 4 values");
    }
    if (!std::all_of(color.begin(), color.end(), [](double c) { return c >= 0.0 && c <= 1.0; })) {
        throw std::invalid_argument(context + ": display color values must be in [0, 1]");
    }
    display.color = std::array<double, 4>{color[0], color[1], color[2], color[3]};
    return display;
}

Display display_from_quicktype(const std::optional<quicktype::Display>& q_display, const std::string& name) {
    if (!q_display) {
        return Display{};
    }
    return make_display(q_display->hidden.value_or(false), q_display->color.value_or(std::vector<double>{}),
                        "Object '" + name + "'");
}

} // namespace

SceneObject SceneObject::from_quicktype(const std::string& name, const quicktype::SceneObjectValue& q_obj) {

    std::vector<SceneShape> shapes;
    for (auto& qshape : q_obj.shapes) {
        SceneShape shape;
        switch (qshape.type) {
            case quicktype::Type::BOX:
                shape.primitive = Box{
                    qshape.dimensions[0],
                    qshape.dimensions[1],
                    qshape.dimensions[2],
                };
                break;
            case quicktype::Type::SPHERE:
                shape.primitive = Sphere{
                    qshape.dimensions[0],
                };
                break;
            case quicktype::Type::CYLINDER:
                shape.primitive = Cylinder {
                    qshape.dimensions[0],
                    qshape.dimensions[1],
                };
                break;
        }

        if (qshape.pose) {
            if (auto pos = qshape.pose.value().position) {
                shape.pose.position = *pos;
            }
            if (auto ori = qshape.pose.value().orientation) {
                shape.pose.orientation = *ori;
            }
        } else {
            shape.pose.position = {0, 0, 0};
            shape.pose.orientation = {0, 0, 0};
        }
        shapes.push_back(std::move(shape));
    }

    return SceneObject {
        name,
        Pose{
            Position(q_obj.pose.position),
            Orientation(q_obj.pose.orientation)
        },
        shapes,
        display_from_quicktype(q_obj.display, name),
    };
}

// PVA structure to define objects in the planning scene.
// Each object is composed of one or more primitive shapes.
pvxs::TypeDef scene_objects_pva_type() {
    namespace M = pvxs::members;
    static const pvxs::TypeDef type{pvxs::TypeCode::Struct, {
        M::StructA("objects", {
            M::String("name"),
            M::Float64A("position"),
            M::Float64A("orientation"),
            M::StructA("shapes", {
                M::String("type"),
                M::Float64A("position"),
                M::Float64A("orientation"),
                M::Float64A("dimensions"),
            }),
            M::Struct("display", {
                M::Bool("hidden"),
                M::Float64A("color"),
            }),
        }),
        M::UInt64("revision")
    }};
    return type;
}

pvxs::TypeDef eviz_markers_pva_type() {
    namespace M = pvxs::members;
    static const pvxs::TypeDef type{pvxs::TypeCode::Struct, {
        M::StructA("markers", {
            M::String("name"),
            M::String("type"),
            M::Float64A("position"),
            M::Float64A("orientation"),
            M::Float64A("dimensions"),
            M::Float64A("color"),
        }),
    }};
    return type;
}

namespace {

pvxs::shared_array<const double> read_array(const pvxs::Value& value, const char* field,
                                            const std::string& context) {
    auto arr = value[field].as<pvxs::shared_array<const double>>();
    for (const double v : arr) {
        if (!std::isfinite(v)) {
            throw std::invalid_argument(context + ": " + field + " contains a non-finite value");
        }
    }
    return arr;
}

Pose read_pose(const pvxs::Value& value, const std::string& context) {
    auto pos = read_array(value, "position", context);
    auto ori = read_array(value, "orientation", context);
    if (pos.size() != 3) {
        throw std::invalid_argument(context + ": position must contain 3 values");
    }
    if (ori.size() != 3) {
        throw std::invalid_argument(context + ": orientation must contain 3 values");
    }
    return Pose{Position{pos[0], pos[1], pos[2]}, Orientation{ori[0], ori[1], ori[2]}};
}

ScenePrimitive read_primitive(const pvxs::Value& value, const std::string& context) {
    const auto type = value["type"].as<std::string>();
    auto dims = read_array(value, "dimensions", context);

    size_t expected = 0;
    if (type == "sphere") {
        expected = 1;
    } else if (type == "box") {
        expected = 3;
    } else if (type == "cylinder") {
        expected = 2;
    } else {
        throw std::invalid_argument(context + ": unknown shape type '" + type + "'");
    }

    if (dims.size() != expected) {
        throw std::invalid_argument(context + ": " + type + " requires " + std::to_string(expected) +
                                    " dimensions, got " + std::to_string(dims.size()));
    }
    for (const double d : dims) {
        if (d <= 0.0) {
            throw std::invalid_argument(context + ": dimensions must be positive");
        }
    }

    if (type == "sphere") {
        return Sphere{dims[0]};
    } else if (type == "box") {
        return Box{dims[0], dims[1], dims[2]};
    }
    return Cylinder{dims[0], dims[1]};
}

Eigen::Isometry3d pose_to_isometry(const Pose& pose) {
    const Eigen::Matrix3d rotation =
        (Eigen::AngleAxisd(pose.orientation.rz, Eigen::Vector3d::UnitZ())
         * Eigen::AngleAxisd(pose.orientation.ry, Eigen::Vector3d::UnitY())
         * Eigen::AngleAxisd(pose.orientation.rx, Eigen::Vector3d::UnitX())).toRotationMatrix();
    Eigen::Isometry3d g = Eigen::Isometry3d::Identity();
    g.linear() = rotation;
    g.translation() = Eigen::Vector3d(pose.position.x, pose.position.y, pose.position.z);
    return g;
}

// Inverse of pose_to_isometry: R = Rz(rz) * Ry(ry) * Rx(rx)
Orientation rotation_to_rpy(const Eigen::Matrix3d& r) {
    const double ry = std::asin(std::clamp(-r(2, 0), -1.0, 1.0));
    if (std::abs(r(2, 0)) < 1.0 - 1e-9) {
        return Orientation{std::atan2(r(2, 1), r(2, 2)), ry, std::atan2(r(1, 0), r(0, 0))};
    }
    // Gimbal lock: only rz - rx (or rz + rx) is defined, so set rx = 0
    return Orientation{0.0, ry, std::atan2(-r(0, 1), r(1, 1))};
}

} // namespace

SceneObject SceneObject::from_pvxs_value(const pvxs::Value& value) {
    SceneObject obj;

    obj.name = value["name"].as<std::string>();
    if (obj.name.empty()) {
        throw std::invalid_argument("Scene object name must not be empty");
    }
    const std::string context = "Object '" + obj.name + "'";

    obj.pose = read_pose(value, context);

    auto shapes = value["shapes"].as<pvxs::shared_array<const pvxs::Value>>();
    if (shapes.empty()) {
        throw std::invalid_argument(context + ": must contain at least one shape");
    }

    obj.shapes.reserve(shapes.size());
    for (size_t i = 0; i < shapes.size(); ++i) {
        const std::string shape_context = context + " shape " + std::to_string(i);
        if (!shapes[i].valid()) {
            throw std::invalid_argument(shape_context + ": missing shape");
        }
        obj.shapes.push_back(SceneShape{
            read_primitive(shapes[i], shape_context),
            read_pose(shapes[i], shape_context),
        });
    }

    obj.display = make_display(value["display.hidden"].as<bool>(),
                               value["display.color"].as<pvxs::shared_array<const double>>(), context);

    return obj;
}

SceneDescription SceneDescription::from_pvxs_value(const pvxs::Value& value) {
    SceneDescription scene;
    std::unordered_set<std::string> names;

    auto objects = value["objects"].as<pvxs::shared_array<const pvxs::Value>>();
    for (const auto& obj_value : objects) {
        if (!obj_value.valid()) {
            throw std::invalid_argument("Missing scene object");
        }
        auto obj = SceneObject::from_pvxs_value(obj_value);
        if (!names.insert(obj.name).second) {
            throw std::invalid_argument("Duplicate scene object name '" + obj.name + "'");
        }
        scene.add_object(std::move(obj));
    }

    return scene;
}

pvxs::Value to_eviz_marker_value(const pvxs::Value& value) {
    return to_eviz_marker_value(SceneDescription::from_pvxs_value(value));
}

pvxs::Value to_eviz_marker_value(const SceneDescription& scene) {
    auto top = eviz_markers_pva_type().create();

    std::vector<pvxs::Value> markers;
    for (const auto& [_, obj] : scene.objects) {
        if (obj.display.hidden) {
            continue;
        }
        const Eigen::Isometry3d g_wo = pose_to_isometry(obj.pose);

        for (size_t i = 0; i < obj.shapes.size(); ++i) {
            const auto& shape = obj.shapes[i];
            const Eigen::Isometry3d g_ws = g_wo * pose_to_isometry(shape.pose);
            const Eigen::Vector3d p = g_ws.translation();
            const Orientation o = rotation_to_rpy(g_ws.linear());

            auto marker = top["markers"].allocMember();
            marker["name"] = obj.name + "_" + std::to_string(i + 1);
            marker["position"] = pvxs::shared_array<const double>{p.x(), p.y(), p.z()};
            marker["orientation"] = pvxs::shared_array<const double>{o.rx, o.ry, o.rz};
            if (const auto& c = obj.display.color) {
                marker["color"] = pvxs::shared_array<const double>(c->begin(), c->end());
            }

            std::visit([&marker](const auto& primitive) {
                using T = std::decay_t<decltype(primitive)>;
                if constexpr (std::is_same_v<T, Sphere>) {
                    marker["type"] = "sphere";
                    marker["dimensions"] = pvxs::shared_array<const double>{primitive.radius};
                } else if constexpr (std::is_same_v<T, Box>) {
                    marker["type"] = "box";
                    marker["dimensions"] = pvxs::shared_array<const double>{
                        primitive.width,
                        primitive.height,
                        primitive.depth
                    };
                } else if constexpr (std::is_same_v<T, Cylinder>) {
                    marker["type"] = "cylinder";
                    marker["dimensions"] = pvxs::shared_array<const double>{
                        primitive.radius,
                        primitive.height
                    };
                }
            }, shape.primitive);

            markers.push_back(std::move(marker));
        }
    }

    pvxs::shared_array<pvxs::Value> marker_array(markers.size());
    std::move(markers.begin(), markers.end(), marker_array.begin());
    top["markers"] = marker_array.freeze();
    return top;
}

void SceneObject::to_pvxs_value(pvxs::Value& value) const {
    value["name"] = name;
    value["position"] = pvxs::shared_array<const double>{
        pose.position.x,
        pose.position.y,
        pose.position.z
    };
    value["orientation"] = pvxs::shared_array<const double>{
        pose.orientation.rx,
        pose.orientation.ry,
        pose.orientation.rz
    };

    pvxs::shared_array<pvxs::Value> shape_values(shapes.size());
    for (size_t i = 0; i < shapes.size(); ++i) {
        const auto& shape = shapes[i];
        auto& shape_value = shape_values[i];
        shape_value = value["shapes"].allocMember();
        shape_value["position"] = pvxs::shared_array<const double>{
            shape.pose.position.x,
            shape.pose.position.y,
            shape.pose.position.z
        };
        shape_value["orientation"] = pvxs::shared_array<const double>{
            shape.pose.orientation.rx,
            shape.pose.orientation.ry,
            shape.pose.orientation.rz
        };

        std::visit([&shape_value](const auto& primitive) {
            using T = std::decay_t<decltype(primitive)>;
            if constexpr (std::is_same_v<T, Sphere>) {
                shape_value["type"] = "sphere";
                shape_value["dimensions"] = pvxs::shared_array<const double>{primitive.radius};
            } else if constexpr (std::is_same_v<T, Box>) {
                shape_value["type"] = "box";
                shape_value["dimensions"] = pvxs::shared_array<const double>{
                    primitive.width,
                    primitive.height,
                    primitive.depth
                };
            } else if constexpr (std::is_same_v<T, Cylinder>) {
                shape_value["type"] = "cylinder";
                shape_value["dimensions"] = pvxs::shared_array<const double>{
                    primitive.radius,
                    primitive.height
                };
            }
        }, shape.primitive);
    }
    value["shapes"] = shape_values.freeze();

    value["display.hidden"] = display.hidden;
    if (display.color) {
        value["display.color"] = pvxs::shared_array<const double>(display.color->begin(), display.color->end());
    }
}

pvxs::Value SceneDescription::to_pvxs_value(uint64_t revision) const {
    auto top = scene_objects_pva_type().create();

    pvxs::shared_array<pvxs::Value> objects(this->objects.size());
    size_t i = 0;
    for (const auto& [name, obj] : this->objects) {
        objects[i] = top["objects"].allocMember();
        obj.to_pvxs_value(objects[i]);
        ++i;
    }
    top["objects"] = objects.freeze();
    top["revision"] = revision;

    return top;
}

SceneDescription SceneDescription::from_json(std::istream& input) {
    using json = nlohmann::json;
    SceneDescription world{};
    quicktype::SceneObjects objects = json::parse(input);
    for (auto& ob : objects) {
        world.add_object(SceneObject::from_quicktype(ob.first, ob.second));
    }
    return world;
}

SceneDescription SceneDescription::from_json(const std::string& file_path) {
    std::ifstream file(file_path);
    if (!file) {
        throw std::invalid_argument("Invalid file path provided " + file_path);
    }
    return from_json(file);
}

void SceneDescription::add_from_json(const std::string& file_path) {
    using json = nlohmann::json;
    std::ifstream file(file_path);
    if (!file) {
        throw std::invalid_argument("Invalid file path provided " + file_path);
    }
    quicktype::SceneObjects objects = json::parse(file);
    for (auto& ob : objects) {
        add_object(SceneObject::from_quicktype(ob.first, ob.second));
    }
}

void SceneDescription::add_object(SceneObject obj) {
    std::string name = obj.name;
    objects.insert_or_assign(std::move(name), std::move(obj));
}

void SceneDescription::remove_object(const std::string& name) {
    objects.erase(name);
}

std::optional<std::string> SceneDescription::ee_check_point(const Position& point) const {
    for (auto& [_, obj] : objects) {
        for (size_t i = 0; i < obj.shapes.size(); i++) {

            auto& pose_wo = obj.pose;
            auto& shape = obj.shapes[i];
            auto& pose_os = obj.shapes[i].pose;

            // Transformation matrix from the world to the SceneObject frame
            Eigen::Isometry3d g_wo;
            {
                auto position = Eigen::Vector3d(pose_wo.position.x,pose_wo.position.y,pose_wo.position.z);
                Eigen::Matrix3d rotation;
                rotation = Eigen::AngleAxisd(pose_wo.orientation.rz, Eigen::Vector3d::UnitZ())
                    * Eigen::AngleAxisd(pose_wo.orientation.ry, Eigen::Vector3d::UnitY())
                    * Eigen::AngleAxisd(pose_wo.orientation.rx, Eigen::Vector3d::UnitX());
                g_wo = (Eigen::Translation3d(position) * rotation).matrix();
            }

            // Transformation matrix from SceneObject frame to this shape's frame
            Eigen::Isometry3d g_os;
            {
                auto position = Eigen::Vector3d(pose_os.position.x,pose_os.position.y,pose_os.position.z);
                Eigen::Matrix3d rotation;
                rotation = Eigen::AngleAxisd(pose_os.orientation.rz, Eigen::Vector3d::UnitZ())
                    * Eigen::AngleAxisd(pose_os.orientation.ry, Eigen::Vector3d::UnitY())
                    * Eigen::AngleAxisd(pose_os.orientation.rx, Eigen::Vector3d::UnitX());
                g_os = (Eigen::Translation3d(position) * rotation).matrix();
            }

            // Transformation matrix from the world to this shape's frame
            Eigen::Isometry3d g_ws = g_wo * g_os;
            Eigen::Vector3d pw(point.x, point.y, point.z);
            Eigen::Vector3d ps = g_ws.inverse() * pw;
            // printf("[%s]Point in shape frame: (%lf,%lf,%lf)\n", obj.name.c_str(), ps.x(), ps.y(), ps.z());
            // printf("[%s]Point in world frame: (%lf,%lf,%lf)\n", obj.name.c_str(), pw.x(), pw.y(), pw.z());

            if (auto* box = std::get_if<Box>(&shape.primitive)) {
                Eigen::Vector3d half_extents(box->width / 2.0, box->height / 2.0, box->depth / 2.0);
                if ((ps.array().abs() <= half_extents.array()).all()) {
                    return obj.name;
                }
            } else if (auto* sphere = std::get_if<Sphere>(&shape.primitive)) {
                if (ps.squaredNorm() <= (sphere->radius*sphere->radius)) {
                    return obj.name;
                }
            } else if (auto* cylinder = std::get_if<Cylinder>(&shape.primitive)) {
                // FIX:
                (void)cylinder;
                printf("[ee_check_point] cylinder check not implemented yet\n");
            }
        }
    }
    return std::nullopt;
}

} // namespace mple
