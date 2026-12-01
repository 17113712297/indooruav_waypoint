#include "indooruav_waypoint/cruise_route.hpp"

#include <cmath>
#include <stdexcept>
#include <unordered_set>

namespace indooruav_waypoint {
namespace {

void ValidateMapping(const YAML::Node& node) {
    if (!node.IsMap()) throw std::runtime_error("expected a YAML mapping");
    std::unordered_set<std::string> names;
    for (const auto& field : node) {
        if (!field.first.IsScalar()) throw std::runtime_error("expected a scalar YAML key");
        const std::string name = field.first.Scalar();
        if (name == "<<") throw std::runtime_error("YAML merge keys are unsupported in staged routes");
        if (!names.insert(name).second) throw std::runtime_error("duplicate YAML key: " + name);
    }
}

bool HasMovement(const std::vector<RoutePoint>& points, std::size_t first, std::size_t last) {
    for (std::size_t i = first + 1; i <= last; ++i) {
        const auto& from = points[i - 1];
        const auto& to = points[i];
        if (from.x != to.x || from.y != to.y || from.z != to.z) return true;
    }
    return false;
}

}  // namespace

std::string AvoidanceSettings::ModeCode() const {
    std::string s;for(auto mode:modes)s+=static_cast<char>('0'+static_cast<int>(mode));return s;
}
bool AvoidanceSettings::SetModeCode(const std::string& code,std::string* error) {
    if(code.size()!=3 || code.find_first_not_of("012")!=std::string::npos || code[2]=='2') {
        *error="invalid or unsupported Core stage modes";return false;
    }
    const std::array<bool,3> mask{{climb,roof_cruise,descend}};
    for(unsigned i=0;i<3;++i) if(mask[i]!=(code[i]!='0')) {*error="Core mode/mask conflict";return false;}
    for(unsigned i=0;i<3;++i)modes[i]=static_cast<PolicyMode>(code[i]-'0');
    return true;
}

const char* RouteStageName(RouteStage stage) {
    switch (stage) {
        case RouteStage::Ascent: return "ASCENT";
        case RouteStage::RoofCruise: return "ROOF_CRUISE";
        case RouteStage::Descent: return "DESCENT";
        default: return "NONE";
    }
}

StagedRoute ParseStagedRoute(const YAML::Node& root) {
    ValidateMapping(root);
    const YAML::Node points = root["waypoints"];
    if (!points || !points.IsSequence()) throw std::runtime_error("missing waypoints sequence");
    StagedRoute route;
    route.points.reserve(points.size());
    route.enter = route.exit = points.size();
    for (std::size_t i = 0; i < points.size(); ++i) {
        const YAML::Node node = points[i];
        try {
            ValidateMapping(node);
            RoutePoint p{node["x"].as<double>(), node["y"].as<double>(), node["z"].as<double>(),
                         node["yaw_deg"].as<double>(), node["stop"] ? node["stop"].as<bool>() : false,
                         Transition::None, i};
            if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) || !std::isfinite(p.yaw_deg)) {
                throw std::runtime_error("nonfinite coordinates or yaw");
            }
            if (const YAML::Node transition = node["transition"]) {
                const std::string label = transition.as<std::string>();
                if ((label == "start" || label == "enter_roof_cruise") &&
                    route.enter == points.size() && route.exit == points.size()) {
                    p.transition = Transition::EnterRoof;
                    route.enter = i;
                } else if ((label == "end" || label == "exit_roof_cruise") &&
                           route.enter < i && route.exit == points.size()) {
                    p.transition = Transition::ExitRoof;
                    route.exit = i;
                } else if (label != "void" && label != "none") {
                    throw std::runtime_error("unknown, duplicate or out-of-order transition: " + label);
                }
            }
            route.points.push_back(p);
        } catch (const std::exception& e) {
            throw std::runtime_error("waypoints[" + std::to_string(i) + "]: " + e.what());
        }
    }
    if (route.enter == points.size() || route.exit == points.size()) {
        throw std::runtime_error("require exactly one start followed by one end");
    }
    if (!HasMovement(route.points, 0, route.enter)) {
        throw std::runtime_error("route needs a leading ascent leg with distinct XYZ positions");
    }
    if (!HasMovement(route.points, route.enter, route.exit)) {
        throw std::runtime_error("route needs a roof cruise leg with distinct XYZ positions");
    }
    if (!HasMovement(route.points, route.exit, route.points.size() - 1)) {
        throw std::runtime_error("route needs a trailing descent leg with distinct XYZ positions");
    }
    return route;
}

void CruiseProgress::Begin(std::size_t enter, std::size_t exit, const AvoidanceSettings& settings) {
    if (enter >= exit) throw std::invalid_argument("route boundaries out of order");
    enter_ = enter;
    exit_ = exit;
    settings_ = settings;
    stage_ = RouteStage::Ascent;
}

bool CruiseProgress::enabled() const {
    switch (stage_) {
        case RouteStage::Ascent: return settings_.climb;
        case RouteStage::RoofCruise: return settings_.roof_cruise;
        case RouteStage::Descent: return settings_.descend;
        default: return false;
    }
}

TargetResult CruiseProgress::ObserveTarget(std::size_t index, bool arrived,
                                         double xy_error, double z_error,
                                         double xy_tolerance, double z_tolerance) {
    if (!arrived) return TargetResult::Waiting;
    const bool entering = stage_ == RouteStage::Ascent && index == enter_;
    const bool leaving = stage_ == RouteStage::RoofCruise && index == exit_;
    if (!entering && !leaving) return TargetResult::Advanced;
    if (!(std::isfinite(xy_tolerance) && std::isfinite(z_tolerance) &&
          std::isfinite(xy_error) && xy_error >= 0 && xy_error <= xy_tolerance &&
          std::isfinite(z_error) && std::abs(z_error) <= z_tolerance)) {
        if (enabled()) return TargetResult::Waiting;
        // Off runs its normal command/advance. Once it passes this target,
        // exact boundary arrival is unknowable for the remainder of this run.
        End();
        return TargetResult::Incompatible;
    }
    stage_ = entering ? RouteStage::RoofCruise : RouteStage::Descent;
    return TargetResult::Advanced;
}

}  // namespace indooruav_waypoint
