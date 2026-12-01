#pragma once

#include <cstddef>
#include <string>
#include <vector>
#include <yaml-cpp/yaml.h>

#include <indooruav_avoidance/framework.hpp>

namespace indooruav_waypoint {

// Retained wire snapshot for the optional injected strategy framework.
using PolicyMode = indooruav_avoidance::PolicyMode;

struct AvoidanceSettings {
    bool climb = false;
    bool roof_cruise = false;
    bool descend = false;

    std::array<PolicyMode,3> modes;
    AvoidanceSettings(bool c=false, bool r=false, bool d=false)
        : climb(c), roof_cruise(r), descend(d), modes{{c?PolicyMode::StageAvoidance:PolicyMode::Off,
          r?PolicyMode::StageAvoidance:PolicyMode::Off, d?PolicyMode::HoverOnly:PolicyMode::Off}} {}
    std::string ModeCode() const;
    bool SetModeCode(const std::string& code, std::string* error);
    bool any() const { return climb || roof_cruise || descend; }
};

enum class Transition { None, EnterRoof, ExitRoof };
enum class RouteStage { None, Ascent, RoofCruise, Descent };
const char* RouteStageName(RouteStage stage);

struct RoutePoint {
    double x, y, z, yaw_deg;
    bool stop;
    Transition transition;
    std::size_t source_index;
};

struct StagedRoute {
    std::vector<RoutePoint> points;
    std::size_t enter, exit;
};

// Throws on malformed geometry or boundaries. Runtime indices in a staged
// route equal source indices. No leg is removed for lack of a photo stop.
StagedRoute ParseStagedRoute(const YAML::Node& root);

enum class TargetResult { Waiting, Advanced, Incompatible };

// Called on the actual forward original target, after computing normal Tracker
// arrival. HOLD, reverse, paused and temporary goals do not commit this cursor.
class CruiseProgress {
public:
    void Begin(std::size_t enter, std::size_t exit, const AvoidanceSettings& settings);
    void End() { stage_ = RouteStage::None; }
    RouteStage stage() const { return stage_; }
    bool enabled() const;
    TargetResult ObserveTarget(std::size_t source_index, bool tracker_arrived,
                               double xy_error, double z_error,
                               double xy_tolerance, double z_tolerance);
private:
    std::size_t enter_ = 0, exit_ = 0;
    RouteStage stage_ = RouteStage::None;
    AvoidanceSettings settings_;
};

}  // namespace indooruav_waypoint
