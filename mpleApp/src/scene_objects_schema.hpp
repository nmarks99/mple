//  To parse this JSON data, first install
//
//      json.hpp  https://github.com/nlohmann/json
//
//  Then include this file, and then do
//
//     SceneObjects data = nlohmann::json::parse(jsonString);

// Changing the schema:
// - Open https://app.quicktype.io/
// - At the top left, select From: JSON Schema, To: C++
// - Edit scene_objects_schema.json as needed and paste it in the left window on app.quicktype.io
// - At the top right under Options, set the first option to be "With Struct". Leave the rest unchanged.
// - Copy/paste the generated C++ below this comment

#pragma once

#include <optional>
#include <nlohmann/json.hpp>

#ifndef NLOHMANN_OPT_HELPER
#define NLOHMANN_OPT_HELPER
namespace nlohmann {
    template <typename T>
    struct adl_serializer<std::shared_ptr<T>> {
        static void to_json(json & j, const std::shared_ptr<T> & opt) {
            if (!opt) j = nullptr; else j = *opt;
        }

        static std::shared_ptr<T> from_json(const json & j) {
            if (j.is_null()) return std::shared_ptr<T>(); else return std::make_shared<T>(j.get<T>());
        }
    };
    template <typename T>
    struct adl_serializer<std::optional<T>> {
        static void to_json(json & j, const std::optional<T> & opt) {
            if (!opt) j = nullptr; else j = *opt;
        }

        static std::optional<T> from_json(const json & j) {
            if (j.is_null()) return std::optional<T>(); else return std::make_optional<T>(j.get<T>());
        }
    };
}
#endif

namespace quicktype {
    using nlohmann::json;

    #ifndef NLOHMANN_UNTYPED_quicktype_HELPER
    #define NLOHMANN_UNTYPED_quicktype_HELPER
    inline json get_untyped(const json & j, const char * property) {
        if (j.find(property) != j.end()) {
            return j.at(property).get<json>();
        }
        return json();
    }

    inline json get_untyped(const json & j, std::string property) {
        return get_untyped(j, property.data());
    }
    #endif

    #ifndef NLOHMANN_OPTIONAL_quicktype_HELPER
    #define NLOHMANN_OPTIONAL_quicktype_HELPER
    template <typename T>
    inline std::shared_ptr<T> get_heap_optional(const json & j, const char * property) {
        auto it = j.find(property);
        if (it != j.end() && !it->is_null()) {
            return j.at(property).get<std::shared_ptr<T>>();
        }
        return std::shared_ptr<T>();
    }

    template <typename T>
    inline std::shared_ptr<T> get_heap_optional(const json & j, std::string property) {
        return get_heap_optional<T>(j, property.data());
    }
    template <typename T>
    inline std::optional<T> get_stack_optional(const json & j, const char * property) {
        auto it = j.find(property);
        if (it != j.end() && !it->is_null()) {
            return j.at(property).get<std::optional<T>>();
        }
        return std::optional<T>();
    }

    template <typename T>
    inline std::optional<T> get_stack_optional(const json & j, std::string property) {
        return get_stack_optional<T>(j, property.data());
    }
    #endif

    struct Display {
        std::optional<std::vector<double>> color;
        std::optional<bool> hidden;
    };

    struct SceneObjectPose {
        std::vector<double> orientation;
        std::vector<double> position;
    };

    struct ShapePose {
        std::optional<std::vector<double>> orientation;
        std::optional<std::vector<double>> position;
    };

    enum class Type : int { BOX, CYLINDER, SPHERE };

    struct ShapeElement {
        std::vector<double> dimensions;
        std::optional<ShapePose> pose;
        Type type;
    };

    struct SceneObjectValue {
        std::optional<Display> display;
        SceneObjectPose pose;
        std::vector<ShapeElement> shapes;
    };

    using SceneObjects = std::map<std::string, SceneObjectValue>;
}

namespace quicktype {
    void from_json(const json & j, Display & x);
    void to_json(json & j, const Display & x);

    void from_json(const json & j, SceneObjectPose & x);
    void to_json(json & j, const SceneObjectPose & x);

    void from_json(const json & j, ShapePose & x);
    void to_json(json & j, const ShapePose & x);

    void from_json(const json & j, ShapeElement & x);
    void to_json(json & j, const ShapeElement & x);

    void from_json(const json & j, SceneObjectValue & x);
    void to_json(json & j, const SceneObjectValue & x);

    void from_json(const json & j, Type & x);
    void to_json(json & j, const Type & x);

    inline void from_json(const json & j, Display& x) {
        x.color = get_stack_optional<std::vector<double>>(j, "color");
        x.hidden = get_stack_optional<bool>(j, "hidden");
    }

    inline void to_json(json & j, const Display & x) {
        j = json::object();
        j["color"] = x.color;
        j["hidden"] = x.hidden;
    }

    inline void from_json(const json & j, SceneObjectPose& x) {
        x.orientation = j.at("orientation").get<std::vector<double>>();
        x.position = j.at("position").get<std::vector<double>>();
    }

    inline void to_json(json & j, const SceneObjectPose & x) {
        j = json::object();
        j["orientation"] = x.orientation;
        j["position"] = x.position;
    }

    inline void from_json(const json & j, ShapePose& x) {
        x.orientation = get_stack_optional<std::vector<double>>(j, "orientation");
        x.position = get_stack_optional<std::vector<double>>(j, "position");
    }

    inline void to_json(json & j, const ShapePose & x) {
        j = json::object();
        j["orientation"] = x.orientation;
        j["position"] = x.position;
    }

    inline void from_json(const json & j, ShapeElement& x) {
        x.dimensions = j.at("dimensions").get<std::vector<double>>();
        x.pose = get_stack_optional<ShapePose>(j, "pose");
        x.type = j.at("type").get<Type>();
    }

    inline void to_json(json & j, const ShapeElement & x) {
        j = json::object();
        j["dimensions"] = x.dimensions;
        j["pose"] = x.pose;
        j["type"] = x.type;
    }

    inline void from_json(const json & j, SceneObjectValue& x) {
        x.display = get_stack_optional<Display>(j, "display");
        x.pose = j.at("pose").get<SceneObjectPose>();
        x.shapes = j.at("shapes").get<std::vector<ShapeElement>>();
    }

    inline void to_json(json & j, const SceneObjectValue & x) {
        j = json::object();
        j["display"] = x.display;
        j["pose"] = x.pose;
        j["shapes"] = x.shapes;
    }

    inline void from_json(const json & j, Type & x) {
        if (j == "box") x = Type::BOX;
        else if (j == "cylinder") x = Type::CYLINDER;
        else if (j == "sphere") x = Type::SPHERE;
        else { throw std::runtime_error("Cannot deserialize to enumeration \"Type\""); }
    }

    inline void to_json(json & j, const Type & x) {
        switch (x) {
            case Type::BOX: j = "box"; break;
            case Type::CYLINDER: j = "cylinder"; break;
            case Type::SPHERE: j = "sphere"; break;
            default: throw std::runtime_error("Unexpected value in enumeration \"Type\": " + std::to_string(static_cast<int>(x)));
        }
    }
}
