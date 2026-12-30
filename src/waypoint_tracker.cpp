#include "indooruav_waypoint/waypoint_tracker.hpp"
#include "indooruav_waypoint/return_budget_observation.hpp"

#include <algorithm>
#include <boost/uuid/random_generator.hpp>
#include <boost/uuid/uuid_io.hpp>
#include <boost/uuid/string_generator.hpp>
#include <indooruav_msgs/CruiseStage.h>
#include <indooruav_avoidance/RouteProgress.h>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <ros/package.h>
#include <std_msgs/String.h>
#include <yaml-cpp/yaml.h>

namespace indooruav_waypoint {

// C++14：static constexpr 成员被 std::min 以 const 引用 ODR 使用时需要类外定义。
constexpr double WaypointTracker::kDetourOdometryTimeoutSeconds;

namespace {

// 将 deg 安全转换到 rad
inline double DegToRad(double deg) {
    return deg * (3.14159265358979323846 / 180.0);
}

// 取符号；零返回 0
inline double SignOf(double v) {
    if (v > 0.0) return 1.0;
    if (v < 0.0) return -1.0;
    return 0.0;
}

// Only the Core mission orchestrator supplies these per-call headers. Old
// callers omit both. A received snapshot can never authorize an enabled flight.
bool ReadMissionHeaders(const ros::M_string& headers, std::string* id,
                        AvoidanceSettings* options, std::string* diagnostic) {
    const auto task = headers.find("indooruav_task_id");
    const auto mask = headers.find("indooruav_avoidance_mask");
    const auto modes = headers.find("indooruav_avoidance_modes");
    if (task == headers.end() && mask == headers.end() && modes == headers.end()) return true;
    if (task == headers.end() || mask == headers.end() || mask->second.size() != 3 ||
        mask->second.find_first_not_of("01") != std::string::npos) {
        *diagnostic = "incomplete or invalid Core mission snapshot";
        return false;
    }
    try {
        const auto uuid = boost::uuids::string_generator()(task->second);
        *id = boost::uuids::to_string(uuid);
        if (task->second.size() != id->size() || uuid.is_nil() ||
            task->second[8] != '-' || task->second[13] != '-' ||
            task->second[18] != '-' || task->second[23] != '-') {
            throw std::invalid_argument("UUID");
        }
    } catch (const std::exception&) {
        *diagnostic = "invalid Core task UUID";
        return false;
    }
    *options = {mask->second[0] == '1', mask->second[1] == '1', mask->second[2] == '1'};
    return modes == headers.end() || options->SetModeCode(modes->second, diagnostic);
}

bool MatchesSnapshot(const AvoidanceSettings& a, const AvoidanceSettings& b) {
    return a.climb == b.climb && a.roof_cruise == b.roof_cruise && a.descend == b.descend && a.modes == b.modes;
}

std::string Mask(const AvoidanceSettings& options) {
    return {options.climb ? '1' : '0', options.roof_cruise ? '1' : '0', options.descend ? '1' : '0'};
}

std::uint64_t ReadCruiseRun(const ros::M_string& headers) {
    const auto run = headers.find("indooruav_cruise_run");
    if (run == headers.end() || run->second.empty() || run->second[0] == '0' ||
        run->second.find_first_not_of("0123456789") != std::string::npos) return 0;
    try {
        return std::stoull(run->second);
    } catch (const std::out_of_range&) {
        return 0;
    }
}

}  // namespace

// =============================================================================
// 构造与析构
// =============================================================================

WaypointTracker::WaypointTracker(std::array<indooruav_avoidance::Strategy*, 3> strategies,
                                 indooruav_avoidance::Guard* guard,
                                 CruiseMotionOutput* motion_output)
    : nh_(),
      pnh_("~"),
      motion_output_(motion_output),
      avoidance_limits_(indooruav_avoidance::LoadFrameworkLimits(nh_,
          "/indooruav_waypoint/waypoint_tracker/parameters/avoidance_max_sample_skew_ms",
          "/indooruav_waypoint/waypoint_tracker/parameters/avoidance_max_qualification_age_ms")),
      avoidance_framework_(strategies, guard, *this, avoidance_limits_) {
    ROS_INFO_STREAM("[WaypointTracker] effective avoidance_max_sample_skew_ms="
        << std::chrono::duration_cast<std::chrono::milliseconds>(avoidance_limits_.sample_skew).count()
        << " avoidance_max_qualification_age_ms="
        << std::chrono::duration_cast<std::chrono::milliseconds>(avoidance_limits_.qualification_age).count()
        << " (init-only; sample source and receipt freshness limits unchanged)");
    LoadParameters(pnh_);

    // 加载航点 YAML
    if (!LoadWaypointsFromYaml()) {
        ROS_ERROR(
            "[WaypointTracker] Failed to load waypoints. Node will keep "
            "running but tracking is disabled until a valid file is provided "
            "(restart required).");
        // 仍然搭建 ROS 接口，但状态保持 IDLE
    }

    SetupDetour();
    SetupRosInterfaces();
    PublishAvoidanceStatusLocked("inactive");

    // 初始化限幅器
    xy_vx_limiter_.SetLimits(config_.xy_limits);
    xy_vy_limiter_.SetLimits(config_.xy_limits);
    z_limiter_.SetLimits(config_.z_limits);
    yaw_limiter_.SetLimits(config_.yaw_limits);

    initialized_ = true;
    state_ = State::IDLE;

    if (config_.autostart) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!waypoints_.empty()) {
            EnterRunningLocked();
            BeginCruiseObservation("", {});
            ROS_INFO("[WaypointTracker] autostart=true, entered RUNNING state.");
        }
    } else {
        ROS_INFO(
            "[WaypointTracker] Initialized. Waiting for /start service call. "
            "(loaded waypoints=%zu)",
            waypoints_.size());
    }
}

WaypointTracker::~WaypointTracker() {
    // 析构时尝试发一次零速指令保持安全
    if (protected_owned_) {
        motion_output_->Hold();
    } else if (velocity_command_publisher_) {
        PublishZeroVelocityCommand();
    }
}

// =============================================================================
// 参数加载
// =============================================================================

void WaypointTracker::LoadParameters(ros::NodeHandle& pnh) {
    (void)pnh;  // 全部参数走绝对路径，从全局命名空间读取
    const std::string p = "/indooruav_waypoint/waypoint_tracker/";

    // topics
    nh_.param<std::string>(p + "topics/current_odometry",
                           config_.current_odometry_topic,
                           std::string("/Odometry_global_rotate"));
    nh_.param<std::string>(p + "topics/desired_odometry",
                           config_.desired_odometry_topic,
                           std::string("indooruav_controller/waypoint_tracker/odom_goal"));
    nh_.param<std::string>(p + "topics/velocity_command",
                           config_.velocity_command_topic,
                           std::string("indooruav_controller/waypoint_tracker/cmd_vel"));
    nh_.param<std::string>(p + "topics/stop_arrived",
                           config_.stop_arrived_topic,
                           std::string("/Odometry_waypointsid"));
    nh_.param<std::string>(p + "topics/status",
                           config_.status_topic,
                           std::string("indooruav_controller/waypoint_tracker/status"));

    nh_.param<bool>(p + "publish_memory_route", config_.publish_memory_route, false);
    nh_.param<std::string>(p + "topics/avoidance_cloud", config_.avoidance_cloud_topic, "");
    nh_.param<std::string>(p + "avoidance_route_frame", config_.avoidance_route_frame, "");

    // services
    nh_.param<std::string>(p + "services/start",
                           config_.start_service_name,
                           std::string("indooruav_controller/waypoint_tracker/start"));
    nh_.param<std::string>(p + "services/pause",
                           config_.pause_service_name,
                           std::string("indooruav_controller/waypoint_tracker/pause"));
    nh_.param<std::string>(p + "services/stop",
                           config_.stop_service_name,
                           std::string("indooruav_controller/waypoint_tracker/stop"));
    nh_.param<std::string>(p + "services/cruise_complete",
                           config_.cruise_complete_service_name,
                           std::string("indooruav_core/state_machine_event/cruise_complete"));
    nh_.param<std::string>(p + "services/return",
                           config_.return_service_name,
                           std::string("indooruav_controller/waypoint_tracker/return"));
    nh_.param<std::string>(p + "services/return_complete",
                           config_.return_complete_service_name,
                           std::string("indooruav_core/state_machine_event/return_complete"));

    // file
    nh_.param<std::string>(p + "waypoints_package_name",
                           config_.waypoints_package_name,
                           std::string("indooruav_waypoint"));
    nh_.param<std::string>(p + "waypoints_file_path",
                           config_.waypoints_file_path,
                           std::string("waypoints/waypoints.yaml"));

    // parameters
    nh_.param<double>(p + "parameters/control_rate_hz",
                      config_.control_rate_hz, 30.0);
    nh_.param<double>(p + "parameters/odometry_timeout_s",
                      config_.odometry_timeout_s, 0.2);
    nh_.param<bool>(p + "parameters/detour_pause_on_stale_odometry",
                    config_.detour_pause_on_stale_odometry, true);
    nh_.param<bool>(p + "parameters/autostart",
                    config_.autostart, false);

    nh_.param<double>(p + "parameters/xy_speed_mps",
                      config_.xy_speed_mps, 0.5);
    nh_.param<double>(p + "parameters/z_speed_mps",
                      config_.z_speed_mps, 0.3);

    double yaw_speed_dps = 30.0;
    nh_.param<double>(p + "parameters/yaw_speed_dps", yaw_speed_dps, 30.0);
    config_.yaw_speed_radps = DegToRad(yaw_speed_dps);

    // XY 限幅
    config_.xy_limits.v_max = config_.xy_speed_mps;
    nh_.param<double>(p + "parameters/xy_accel_max_mps2",
                      config_.xy_limits.a_max, 0.5);
    nh_.param<double>(p + "parameters/xy_jerk_max_mps3",
                      config_.xy_limits.j_max, 2.0);
    nh_.param<double>(p + "parameters/xy_snap_max_mps4",
                      config_.xy_limits.s_max, 1.0e6);

    // Z 限幅
    config_.z_limits.v_max = config_.z_speed_mps;
    nh_.param<double>(p + "parameters/z_accel_max_mps2",
                      config_.z_limits.a_max, 0.4);
    nh_.param<double>(p + "parameters/z_jerk_max_mps3",
                      config_.z_limits.j_max, 2.0);
    nh_.param<double>(p + "parameters/z_snap_max_mps4",
                      config_.z_limits.s_max, 1.0e6);

    // Yaw 限幅（参数读取为度，内部转弧度）
    config_.yaw_limits.v_max = config_.yaw_speed_radps;

    double yaw_accel_dps2 = 60.0;
    double yaw_jerk_dps3 = 300.0;
    double yaw_snap_dps4 = 1.0e6;
    nh_.param<double>(p + "parameters/yaw_accel_max_dps2", yaw_accel_dps2, 60.0);
    nh_.param<double>(p + "parameters/yaw_jerk_max_dps3", yaw_jerk_dps3, 300.0);
    nh_.param<double>(p + "parameters/yaw_snap_max_dps4", yaw_snap_dps4, 1.0e6);
    config_.yaw_limits.a_max = DegToRad(yaw_accel_dps2);
    config_.yaw_limits.j_max = DegToRad(yaw_jerk_dps3);
    config_.yaw_limits.s_max = DegToRad(yaw_snap_dps4);

    // 位置 P 反馈增益
    nh_.param<double>(p + "parameters/kp_xy", config_.kp_xy, 2.0);
    nh_.param<double>(p + "parameters/kp_z", config_.kp_z, 1.5);
    nh_.param<double>(p + "parameters/kp_yaw_rotate",
                      config_.kp_yaw_rotate, 3.0);
    nh_.param<double>(p + "parameters/kp_yaw_hold",
                      config_.kp_yaw_hold, 0.5);

    // 到达 / 切换阈值
    nh_.param<double>(p + "parameters/xy_arrival_tolerance_m",
                      config_.xy_arrival_tolerance_m, 0.15);
    nh_.param<double>(p + "parameters/z_arrival_tolerance_m",
                      config_.z_arrival_tolerance_m, 0.15);
    nh_.param<double>(p + "parameters/xy_switch_radius_m",
                      config_.xy_switch_radius_m, 0.3);

    double yaw_rotation_tol_deg = 5.0;
    double yaw_arrival_tol_deg = 5.0;
    nh_.param<double>(p + "parameters/yaw_rotation_tolerance_deg",
                      yaw_rotation_tol_deg, 5.0);
    nh_.param<double>(p + "parameters/yaw_arrival_tolerance_deg",
                      yaw_arrival_tol_deg, 5.0);
    config_.yaw_rotation_tolerance_rad = DegToRad(yaw_rotation_tol_deg);
    config_.yaw_arrival_tolerance_rad = DegToRad(yaw_arrival_tol_deg);

    nh_.param<bool>(p + "parameters/ignore_arrival_yaw",
                    config_.ignore_arrival_yaw, true);

    nh_.param<bool>(p + "parameters/reverse_flip_yaw",
                    config_.reverse_flip_yaw, true);

    // 返航回到第一个停留点后、切 Land 之前的额外原地旋转（deg）
    nh_.param<double>(p + "parameters/return_align_extra_yaw_deg",
                      config_.return_align_extra_yaw_deg, 180.0);
    // 该旋转允许的角速度（deg/s）；<=0 表示沿用 yaw_speed_dps
    nh_.param<double>(p + "parameters/return_align_yaw_speed_dps",
                      config_.return_align_yaw_speed_dps, 0.0);
    // 该旋转的目标时长（s）；>0 时优先按“角度 / 时长”反算角速度，实现对“约 N 秒转完”的控制
    nh_.param<double>(p + "parameters/return_align_duration_s",
                      config_.return_align_duration_s, 10.0);

    if (config_.return_align_duration_s > 0.1 &&
        std::fabs(config_.return_align_extra_yaw_deg) > 1e-3) {
        // 按目标时长反算：180° / 10s = 18°/s
        const double align_angle_rad =
            std::fabs(DegToRad(config_.return_align_extra_yaw_deg));
        config_.return_align_yaw_speed_radps =
            align_angle_rad / config_.return_align_duration_s;
    } else if (config_.return_align_yaw_speed_dps > 0.0) {
        config_.return_align_yaw_speed_radps =
            DegToRad(config_.return_align_yaw_speed_dps);
    } else {
        config_.return_align_yaw_speed_radps = config_.yaw_speed_radps;
    }

    // 数值兜底：增益必须非负
    config_.kp_xy = std::max(config_.kp_xy, 0.0);
    config_.kp_z = std::max(config_.kp_z, 0.0);
    config_.kp_yaw_rotate = std::max(config_.kp_yaw_rotate, 0.0);
    config_.kp_yaw_hold = std::max(config_.kp_yaw_hold, 0.0);
    // 数值兜底
    config_.control_rate_hz = std::max(config_.control_rate_hz, 1.0);
    config_.odometry_timeout_s = std::max(config_.odometry_timeout_s, 0.01);

    ROS_INFO_STREAM("[WaypointTracker] current_odometry_topic: "
                    << config_.current_odometry_topic);
    ROS_INFO_STREAM("[WaypointTracker] desired_odometry_topic: "
                    << config_.desired_odometry_topic);
    ROS_INFO_STREAM("[WaypointTracker] velocity_command_topic: "
                    << config_.velocity_command_topic);
    ROS_INFO("[WaypointTracker] xy_speed=%.2f m/s, z_speed=%.2f m/s, yaw_speed=%.1f deg/s",
             config_.xy_speed_mps, config_.z_speed_mps, yaw_speed_dps);
    ROS_INFO("[WaypointTracker] arrival tol: xy=%.2fm, z=%.2fm, "
             "yaw_rotation=%.1fdeg, yaw_arrival=%.1fdeg, ignore_arrival_yaw=%s",
             config_.xy_arrival_tolerance_m,
             config_.z_arrival_tolerance_m,
             yaw_rotation_tol_deg,
             yaw_arrival_tol_deg,
             config_.ignore_arrival_yaw ? "true" : "false");
    ROS_INFO("[WaypointTracker] Kp xy=%.2f, z=%.2f, yaw_rotate=%.2f, yaw_hold=%.2f (1/s)",
             config_.kp_xy, config_.kp_z,
             config_.kp_yaw_rotate, config_.kp_yaw_hold);
    ROS_INFO("[WaypointTracker] control_rate=%.1f Hz, odom_timeout=%.3f s, autostart=%s",
             config_.control_rate_hz,
             config_.odometry_timeout_s,
             config_.autostart ? "true" : "false");
    ROS_INFO("[WaypointTracker] return service=%s, return_complete=%s, reverse_flip_yaw=%s",
             config_.return_service_name.c_str(),
             config_.return_complete_service_name.c_str(),
             config_.reverse_flip_yaw ? "true" : "false");
    const double align_nominal_s =
        config_.return_align_yaw_speed_radps > 1e-6
            ? std::fabs(DegToRad(config_.return_align_extra_yaw_deg)) /
                  config_.return_align_yaw_speed_radps
            : 0.0;
    ROS_INFO("[WaypointTracker] return_align_extra_yaw=%.1f deg (before landing, <=0 disables), "
             "align_yaw_speed=%.1f deg/s (nominal %.1f s)",
             config_.return_align_extra_yaw_deg,
             config_.return_align_yaw_speed_radps * 180.0 / kPi,
             align_nominal_s);
}

// =============================================================================
// 航点 YAML 加载
// =============================================================================

bool WaypointTracker::ResolveWaypointFilePath(std::string* resolved_path) const {
    if (resolved_path == nullptr) {
        return false;
    }

    if (config_.waypoints_file_path.empty()) {
        ROS_ERROR("[WaypointTracker] waypoints_file_path is empty.");
        return false;
    }

    if (config_.waypoints_file_path.front() == '/') {
        *resolved_path = config_.waypoints_file_path;
        return true;
    }

    if (config_.waypoints_package_name.empty()) {
        ROS_ERROR_STREAM(
            "[WaypointTracker] Relative waypoints_file_path requires a "
            "non-empty waypoints_package_name. path="
            << config_.waypoints_file_path);
        return false;
    }

    const std::string package_path =
        ros::package::getPath(config_.waypoints_package_name);
    if (package_path.empty()) {
        ROS_ERROR_STREAM("[WaypointTracker] Cannot resolve package: "
                         << config_.waypoints_package_name);
        return false;
    }

    *resolved_path = package_path + "/" + config_.waypoints_file_path;
    return true;
}

bool WaypointTracker::LoadWaypointsFromYaml() {
    std::string resolved_path;
    if (!ResolveWaypointFilePath(&resolved_path)) {
        return false;
    }

    std::ifstream ifs(resolved_path);
    if (!ifs.is_open()) {
        ROS_ERROR_STREAM("[WaypointTracker] Cannot open waypoint file: "
                         << resolved_path);
        return false;
    }

    std::ostringstream contents;
    contents << ifs.rdbuf();
    YAML::Node root;
    try {
        root = YAML::Load(contents.str());
    } catch (const YAML::Exception& e) {
        ROS_ERROR_STREAM("[WaypointTracker] YAML parse error in "
                         << resolved_path << ": " << e.what());
        return false;
    }

    if (!root["waypoints"] || !root["waypoints"].IsSequence()) {
        ROS_ERROR_STREAM(
            "[WaypointTracker] Missing or non-sequence 'waypoints' field in: "
            << resolved_path);
        return false;
    }

    observable_boundaries_ = false;
    staged_waypoints_.clear();
    staged_route_error_ = "require exactly one start followed by one end";
    ++route_revision_;
    bool has_transition_field = false;
    waypoints_.clear();
    waypoints_.reserve(root["waypoints"].size());
    try {
        for (std::size_t i = 0; i < root["waypoints"].size(); ++i) {
            const YAML::Node& node = root["waypoints"][i];
            Waypoint wp;
            wp.source_index = i;
            if (const YAML::Node transition = node["transition"]) {
                has_transition_field = has_transition_field || !transition.IsScalar() ||
                    (transition.Scalar() != "void" && transition.Scalar() != "none");
            }
            wp.x_m = node["x"].as<double>();
            wp.y_m = node["y"].as<double>();
            wp.z_m = node["z"].as<double>();
            const double yaw_deg = node["yaw_deg"].as<double>();
            if (!std::isfinite(yaw_deg)) throw YAML::BadConversion(node["yaw_deg"].Mark());
            wp.yaw_rad = NormalizeAngleRad(DegToRad(yaw_deg));
            wp.stop = node["stop"] ? node["stop"].as<bool>() : false;
            wp.has_gimbal_pitch = static_cast<bool>(node["gimbal_pitch"]);
            if (wp.has_gimbal_pitch) {
                wp.gimbal_pitch = node["gimbal_pitch"].as<double>();
                if (!std::isfinite(wp.gimbal_pitch) || wp.gimbal_pitch < -180.0 || wp.gimbal_pitch > 180.0) {
                    ROS_WARN("[WaypointTracker] invalid gimbal_pitch at index %zu; using current angle", i);
                    wp.has_gimbal_pitch = false;
                }
            }
            waypoints_.push_back(wp);
        }
    } catch (const YAML::Exception& e) {
        ROS_ERROR_STREAM("[WaypointTracker] Malformed waypoint entry: "
                         << e.what());
        waypoints_.clear();
        return false;
    }

    if (has_transition_field) {
        try {
            const StagedRoute observed = ParseStagedRoute(root);
            enter_source_index_ = observed.enter;
            exit_source_index_ = observed.exit;
            const auto documents = YAML::LoadAll(contents.str());
            if (documents.size() != 1) throw std::runtime_error("expected exactly one YAML document");
            observable_boundaries_ = true;
            // The strict staged route keeps the parsed source ordering and all
            // task points. Only the all-off copy is filtered below.
            staged_waypoints_ = waypoints_;
            int stop_number = 0;
            for (auto& point : staged_waypoints_) {
                if (point.stop) point.stop_number = ++stop_number;
            }
            staged_route_error_.clear();
        } catch (const std::exception& e) {
            staged_route_error_ = e.what();
            ROS_WARN_STREAM("[WaypointTracker] Staged route unavailable: " << e.what());
        }
    }
    if (waypoints_.empty()) {
        ROS_WARN_STREAM("[WaypointTracker] Waypoint list is empty in: "
                        << resolved_path);
    } else {
        // 找到第一个和最后一个停留点
        int first_stop = -1;
        int last_stop = -1;
        for (int i = 0; i < static_cast<int>(waypoints_.size()); ++i) {
            if (!waypoints_[i].stop) continue;
            if (first_stop < 0) first_stop = i;
            last_stop = i;
        }

        // 没有停留点 → 全部为穿越点，不执行跟踪
        if (last_stop < 0) {
            if (observable_boundaries_) {
                ROS_WARN("[WaypointTracker] Stage observation unavailable: legacy no-stop route is empty.");
                observable_boundaries_ = false;
            }
            ROS_WARN("[WaypointTracker] No stop waypoint found. All waypoints are pass-through, nothing to track.");
            waypoints_.clear();
            return true;
        }

        // 截掉第一个停留点之前的穿越点（对称于后端的 resize）
        if (!observable_boundaries_ && first_stop > 0) {
            waypoints_.erase(waypoints_.begin(), waypoints_.begin() + first_stop);
            last_stop -= first_stop;
            ROS_INFO("[WaypointTracker] Trimmed %d pass-through waypoints before first stop.",
                     first_stop);
            first_stop = 0;
        }

        // 截掉最后一个停留点之后的穿越点
        if (!observable_boundaries_ && last_stop + 1 < static_cast<int>(waypoints_.size())) {
            const std::size_t removed = waypoints_.size() - (last_stop + 1);
            waypoints_.resize(last_stop + 1);
            ROS_INFO("[WaypointTracker] Trimmed %zu pass-through waypoints after last stop.",
                     removed);
        }

        // 屏蔽停留点 1m 半径内的穿越点
        constexpr double kStopShieldRadius = 1.0;
        std::vector<Waypoint> filtered;
        filtered.reserve(waypoints_.size());
        for (const auto& wp : waypoints_) {
            const bool stage_geometry = observable_boundaries_ &&
                (wp.source_index == waypoints_.front().source_index ||
                 wp.source_index == enter_source_index_ || wp.source_index == exit_source_index_ ||
                 wp.source_index == waypoints_.back().source_index);
            if (wp.stop || stage_geometry) {
                filtered.push_back(wp);
                continue;
            }
            bool near_stop = false;
            for (const auto& sw : waypoints_) {
                if (!sw.stop) continue;
                const double ddx = wp.x_m - sw.x_m;
                const double ddy = wp.y_m - sw.y_m;
                if (std::sqrt(ddx * ddx + ddy * ddy) < kStopShieldRadius) {
                    near_stop = true;
                    break;
                }
            }
            if (!near_stop) {
                filtered.push_back(wp);
            }
        }
        if (filtered.size() < waypoints_.size()) {
            ROS_INFO("[WaypointTracker] Filtered %zu pass-through waypoints near stop waypoints.",
                     waypoints_.size() - filtered.size());
            waypoints_ = std::move(filtered);
        }

        // 给 stop=true 的航点编序号（1-based），按航线顺序
        {
            int seq = 0;
            for (auto& wp : waypoints_) {
                if (wp.stop) {
                    wp.stop_number = ++seq;
                }
            }
            ROS_INFO("[WaypointTracker] Numbered %d stop waypoints for frontend.", seq);
        }

        ROS_INFO_STREAM("[WaypointTracker] Loaded " << waypoints_.size()
                        << " waypoints from " << resolved_path);
    }
    return true;
}

// =============================================================================
// ROS 接口
// =============================================================================

void WaypointTracker::SetupRosInterfaces() {
    odometry_subscriber_ = nh_.subscribe(
        config_.current_odometry_topic, 20,
        &WaypointTracker::OdometryEvent, this);

    velocity_command_publisher_ =
        nh_.advertise<geometry_msgs::Twist>(config_.velocity_command_topic, 5, false);
    desired_odometry_publisher_ =
        nh_.advertise<nav_msgs::Odometry>(config_.desired_odometry_topic, 5, false);
    stop_arrived_publisher_ =
        nh_.advertise<std_msgs::UInt32>(config_.stop_arrived_topic, 5, false);
    stop_action_publisher_ = nh_.advertise<std_msgs::String>(
        "indooruav_controller/waypoint_tracker/stop_action", 5, false);
    stop_action_done_subscriber_ = nh_.subscribe<std_msgs::UInt32>(
        "indooruav_controller/waypoint_tracker/stop_action_done", 5,
        &WaypointTracker::StopActionDoneCallback, this);
    status_publisher_ =
        nh_.advertise<std_msgs::String>(config_.status_topic, 5, false);
    return_budget_publisher_=nh_.advertise<std_msgs::String>("/indooruav/inspection/return_budget",1,false);

    ui_obstacle_pub_ = nh_.advertise<std_msgs::UInt64MultiArray>("/indooruav/inspection/obstacle_notice", 1, false);
    ui_obstacle_source_ = nh_.subscribe("/indooruav/inspection/hover_obstacle_source", 2,
                                        &WaypointTracker::OnObstacleNoticeSource, this);
    ui_obstacle_timer_ = nh_.createWallTimer(ros::WallDuration(1.0), &WaypointTracker::PublishObstacleNotice, this);
    avoidance_status_publisher_ = nh_.advertise<std_msgs::String>(
        "/indooruav_controller/waypoint_tracker/avoidance_status", 1, true);
    if(config_.publish_memory_route)memory_route_publisher_=nh_.advertise<indooruav_avoidance::RouteProgress>(
        "/indooruav_controller/waypoint_tracker/route_progress",1,false);
    bool detector_enabled = false;
    nh_.getParam("/indooruav_waypoint/waypoint_tracker/forward_fault_monitor_enabled", detector_enabled);
    if (detector_enabled && config_.publish_memory_route) {
        const std::string detector = "/forward_obstacle_pause/";
        const std::array<std::string, 3> stages{{"climb", "roof_cruise", "descend"}};
        for (std::size_t i = 0; i < stages.size(); ++i) {
            const auto mode = nh_.param(detector + "forward_pause_modes/" + stages[i], std::string("off"));
            return_hover_stages_[i] = mode == "hover_only" || (mode == "stage_avoidance" &&
                nh_.param("/indooruav_waypoint/waypoint_tracker/forward_detour_enabled", false));
        }
        nh_.param(detector + "max_source_age_s", return_scan_max_age_s_, .5);
        return_corridor_subscriber_ = nh_.subscribe("/indooruav/avoidance/forward_pause/status", 1,
                                                    &WaypointTracker::OnReturnCorridorStatus, this);
    }
    cruise_stage_publisher_ = nh_.advertise<indooruav_msgs::CruiseStage>(
        "/indooruav_controller/waypoint_tracker/cruise_stage", 10, false);
    start_service_ = nh_.advertiseService(
        config_.start_service_name,
        &WaypointTracker::StartServiceCallback, this);
    pause_service_ = nh_.advertiseService(
        config_.pause_service_name,
        &WaypointTracker::PauseServiceCallback, this);
    stop_service_ = nh_.advertiseService(
        config_.stop_service_name,
        &WaypointTracker::StopServiceCallback, this);
    return_service_ = nh_.advertiseService(
        config_.return_service_name,
        &WaypointTracker::ReturnServiceCallback, this);

    cruise_complete_client_ = nh_.serviceClient<std_srvs::Empty>(
        config_.cruise_complete_service_name);

    cruise_complete_timer_ = nh_.createTimer(
        ros::Duration(0.001),
        &WaypointTracker::CruiseCompleteTimerCallback,
        this, true /* oneshot */);
    cruise_complete_timer_.stop();

    return_complete_client_ = nh_.serviceClient<std_srvs::Empty>(
        config_.return_complete_service_name);

    return_complete_timer_ = nh_.createTimer(
        ros::Duration(0.001),
        &WaypointTracker::ReturnCompleteTimerCallback,
        this, true /* oneshot */);
    return_complete_timer_.stop();

    control_timer_ = nh_.createTimer(
        ros::Duration(1.0 / config_.control_rate_hz),
        &WaypointTracker::ControlTimerCallback, this);
}

void WaypointTracker::OdometryCallback(const nav_msgs::Odometry::ConstPtr& msg) {
    std::lock_guard<std::mutex> lock(mutex_);
    IngestOdometryLocked(msg, false, "", {});
}
void WaypointTracker::OdometryEvent(const ros::MessageEvent<nav_msgs::Odometry const>& event) {
    // Message, connection identity, original receipt and publish decision share
    // the Tracker lock; another callback cannot attach its peer to this input.
    const auto received = indooruav_avoidance::Clock::now();
    std::lock_guard<std::mutex> lock(mutex_);
    const auto header=event.getConnectionHeaderPtr();
    const auto peer=event.getPublisherName();
    const bool trusted=header&&peer.size()>1&&peer.front()=='/'&&
        peer.find_first_of(std::string{char(32),char(9),char(13),char(10)})==std::string::npos;
    memory_input_received_=received;
    IngestOdometryLocked(event.getMessage(), trusted, peer, header?*header:ros::M_string{});
}
void WaypointTracker::IngestOdometryLocked(const nav_msgs::Odometry::ConstPtr& msg,
                                          bool trusted_event,const std::string& publisher,
                                          const ros::M_string& connection) {
    // Repeated control ticks may use a source sample, but a callback cannot
    // renew that sample's receipt lease or mutate its pose under the same stamp.
    const auto received_at = ros::Time::now();
    const bool detour_route = ProductionRoute();
    const bool clock_rolled_back = detour_route && received_at < detour_ros_time_high_;
    if (detour_route) detour_ros_time_high_ = std::max(detour_ros_time_high_, received_at);
    const bool same_source_stamp = has_odometry_ && msg->header.stamp == latest_odometry_.header.stamp;
    if (ProductionStage() && same_source_stamp) {
        if (clock_rolled_back) {
            ValidateDetourOdometry(received_at);
            return;
        }
        if (*msg==latest_odometry_) return;
        DetourHumanPause("detour_odometry_duplicate_changed");
        return;
    }
    // Old arrivals do not replace an accepted pose or advance the control tick counter.
    if (ProductionStage() && state_==State::RUNNING &&
        ClassifyDetourOdometry(*msg,received_at,received_at).health==DetourOdometryHealth::Stale &&
        !detour_near_rejections_.Contains(msg->header.stamp) &&
        !detour_far_rejections_.Contains(msg->header.stamp)) return;
    memory_input_trusted_=trusted_event;
    if(!trusted_event){memory_initial_disabled_=true;memory_initial_pending_=false;}
    else {
        const auto uid=msg->header.stamp.toNSec();
        if(memory_initial_peer_.empty()){
            memory_initial_peer_=publisher;memory_initial_connection_=connection;
            memory_initial_frame_=msg->header.frame_id;memory_initial_child_=msg->child_frame_id;
        }else if(publisher!=memory_initial_peer_||connection!=memory_initial_connection_||
                 msg->header.frame_id!=memory_initial_frame_||msg->child_frame_id!=memory_initial_child_){
            memory_initial_disabled_=true;memory_initial_pending_=false;
        }
        if(!uid||(memory_initial_pose_high_&&uid<=memory_initial_pose_high_)){
            memory_initial_disabled_=true;memory_initial_pending_=false;
        }
        memory_initial_pose_high_=std::max(memory_initial_pose_high_,uid);
    }
    if (avoidance_input_) avoidance_input_->ObserveOdometry(msg);
    latest_odometry_ = *msg;
    latest_odometry_stamp_ = received_at;
    has_odometry_ = true;
    if (!same_source_stamp) detour_odometry_rejected_ = false;
    if (detour_route) {
        const auto source_stamp = msg->header.stamp;
        const auto time_floor = detour_ros_time_high_;
        const double max_age = std::min(kDetourOdometryTimeoutSeconds, detour_source_age_);
        const bool expired = source_stamp < time_floor &&
            (time_floor.toNSec() - source_stamp.toNSec()) * 1e-9 > max_age;
        detour_near_rejections_.Expire(time_floor, max_age);
        detour_far_rejections_.Expire(time_floor, max_age);
        const bool rejected_stamp = source_stamp.isZero() ||
            detour_near_rejections_.Contains(source_stamp) || detour_far_rejections_.Contains(source_stamp);
        detour_odometry_rejected_ = detour_odometry_rejected_ || rejected_stamp || clock_rolled_back;
        if (ProductionStage()) {
            detour_odometry_rejected_ = !ValidateDetourOdometry(received_at);
            if (detour_odometry_rejected_ && !rejected_stamp && !expired) {
                // A distant stamp has its own bounded store; it must not
                // stretch the recent overflow range into normal odometry.
                const bool far = source_stamp > time_floor &&
                    (source_stamp.toNSec() - time_floor.toNSec()) * 1e-9 > max_age;
                (far ? detour_far_rejections_ : detour_near_rejections_).Remember(source_stamp);
            }
            if (!detour_odometry_rejected_ && detour_branch_ && (!detour_return_ || detour_return_collecting_))
                RecordDetourPosition(received_at);
        }
    }
    stale_zero_command_sent_ = false;
    PublishMemoryRouteLocked();
}

void WaypointTracker::OnObstacleNoticeSource(
    const ros::MessageEvent<diagnostic_msgs::DiagnosticArray const>& event) {
    if (event.getPublisherName() != "/forward_obstacle_pause") return;
    auto report = event.getMessage();
    if (!report || report->status.size()!=1) return;
    const auto& d=report->status.front();
    if (d.name!="indooruav_avoidance/forward_pause" || d.hardware_id!="/forward_obstacle_pause") return;
    const auto at=report->header.stamp, now=ros::Time::now();
    if(at.isZero() || at>now || (now-at).toSec()>2.) return;
    std::map<std::string,std::string> f;
    for(const auto& v:d.values) if(!f.emplace(v.key,v.value).second) return;
    std::unique_lock<std::mutex> lock(mutex_,std::try_to_lock); // never wait on the control loop
    if(!lock || task_id_.empty() || f["task_id"]!=task_id_ || f["observation_valid"]!="true" ||
       f["stage"]!=RouteStageName(cruise_progress_.stage()) || f["direction"]!=(reverse_?"return":"forward") ||
       at<=ui_source_stamp_ || f["ui_obstacle_pause_run"]!=std::to_string(tracking_run_) ||
       f["ui_obstacle_pause_source"].empty() || f["ui_obstacle_pause_source"]=="0") return;
    ui_source_stamp_=at; ui_obstacle_.scope(task_id_);
    if (f["paused"]=="true" && state_==State::PAUSED &&
        (d.message=="forward_obstacle_while_paused" || d.message=="forward_obstacle_pause_accepted"))
        ui_obstacle_.hover(ros::WallTime::now().toNSec()/1000000);
    else if(d.message=="no_forward_hit_in_scan" && !f["ui_clear_scan_source"].empty() &&
            f["ui_clear_scan_source"]!="0" && f["ui_clear_scan_source"]==f["source_stamp_ns"]) {
        try { ui_obstacle_.clearHover(std::stoull(f["ui_clear_scan_source"])); }
        catch(const std::exception&) { ui_obstacle_.clearHover(0); }
    } else ui_obstacle_.clearHover(0);
}

void WaypointTracker::PublishObstacleNotice(const ros::WallTimerEvent&) {
    std_msgs::UInt64MultiArray msg;
    {
        std::unique_lock<std::mutex> lock(mutex_,std::try_to_lock);
        if(!lock) return;
        ui_obstacle_.scope(task_id_);
        if(!ui_obstacle_.event()) return; // no obstacle alert has ever been confirmed
        const auto wall=ros::WallTime::now().toNSec()/1000000;
        msg.data={1,ui_session_,++ui_sequence_,ui_obstacle_.event(),ui_obstacle_.state(wall),wall};
    }
    ui_obstacle_pub_.publish(msg);
}

void WaypointTracker::OnReturnCorridorStatus(
    const ros::MessageEvent<diagnostic_msgs::DiagnosticArray const>& event) {
    if (event.getPublisherName() != "/forward_obstacle_pause") return;
    std::lock_guard<std::mutex> lock(mutex_);
    if (state_ != State::RETURNING || phase_ != Phase::PHASE_WAIT_RETURN_CLEAR) return;
    const auto report = event.getMessage();
    if (report->status.size() != 1) return;
    const auto& status = report->status.front();
    if (status.name != "indooruav_avoidance/forward_pause" ||
        status.hardware_id != "/forward_obstacle_pause" ||
        report->header.stamp <= return_aligned_at_ || report->header.stamp > ros::Time::now()) return;

    std::map<std::string, std::string> fields;
    for (const auto& entry : status.values) {
        if (!fields.emplace(entry.key, entry.value).second) return;
    }
    if (fields["direction"] != "return" || fields["task_id"] != task_id_ ||
        fields["run_revision"] != std::to_string(tracking_run_) ||
        fields["route_revision"] != std::to_string(route_revision_) ||
        fields["path_version"] != std::to_string(memory_path_version_) ||
        current_index_ > memory_return_start_ ||
        fields["segment_index"] != std::to_string(memory_return_start_ - current_index_)) return;

    if (fields["return_corridor_clear"] != "true" || fields["observation_valid"] != "true" ||
        status.level != diagnostic_msgs::DiagnosticStatus::OK) {
        // Heartbeats between two scans do not revoke the last clear frame.
        if (fields["observation_valid"] != "true" || status.message != "no_forward_hit_in_scan") {
            return_clear_scan_ = ros::Time();
        }
        return;
    }
    const auto& stamp = fields["source_stamp_ns"];
    if (stamp.empty() || stamp.find_first_not_of("0123456789") != std::string::npos) return;
    try {
        ros::Time scan;
        scan.fromNSec(std::stoull(stamp));
        if (scan > return_aligned_at_ && scan <= report->header.stamp && scan > return_clear_scan_) {
            return_clear_scan_ = scan;
        }
    } catch (const std::exception&) {
        // Invalid timestamp cannot release the hold.
    }
}

void WaypointTracker::StopActionDoneCallback(const std_msgs::UInt32::ConstPtr& msg) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (stop_action_pending_ && msg->data == stop_action_sequence_) stop_action_done_ = true;
}

// =============================================================================
// 服务回调
// =============================================================================

bool WaypointTracker::CheckCruiseRequest(const std::string& task_id, const AvoidanceSettings& options,
                                         std::string* diagnostic) const {
    if (!options.any() && ProductionRoute() && staged_waypoints_.empty()) {
        *diagnostic = "production detour requires valid stage boundaries";
        return false;
    }
    if (!options.any()) {
        *diagnostic = "legacy cruise; all avoidance stages disabled";
        return true;
    }

    std::string route_error;
    const bool compatible = CompatibleStagedRoute(options, &route_error);
    if (!motion_output_ || !motion_output_->Ready(task_id) ||
        (options.climb && !avoidance_framework_.HasDependencies(indooruav_avoidance::Stage::Ascent)) ||
        (options.roof_cruise && !avoidance_framework_.HasDependencies(indooruav_avoidance::Stage::RoofCruise)) ||
        (options.descend && !avoidance_framework_.HasDependencies(indooruav_avoidance::Stage::Descent))) {
        *diagnostic = "avoidance not ready: stage strategy, trusted evidence or protected motion output unavailable";
        if (!compatible) *diagnostic += "; staged route rejected: " + route_error;
        return false;
    }
    if (task_id.empty()) {
        *diagnostic = "avoidance not ready: a Core Cruise task snapshot is required";
        return false;
    }
    if (!compatible) {
        *diagnostic = "avoidance not ready: staged route rejected: " + route_error;
        return false;
    }
    if (config_.avoidance_route_frame.empty() || config_.avoidance_cloud_topic.empty()) {
        *diagnostic = "avoidance not ready: configure route frame and PointCloud2 input";
        return false;
    }
    *diagnostic = "avoidance interfaces available; runtime evidence and control authorization required; stage_modes=" + options.ModeCode();
    return true;
}

void WaypointTracker::BuildMemoryRouteLocked() {
    if(!config_.publish_memory_route)return;
    ++memory_path_version_;
    memory_path_.poses.clear();memory_path_.header.frame_id=latest_odometry_.header.frame_id;
    geometry_msgs::PoseStamped start;start.pose=latest_odometry_.pose.pose;memory_path_.poses.push_back(start);
    const auto& route=ActiveRoute();memory_return_start_=current_index_;
    const auto add=[&](const Waypoint& point){
        geometry_msgs::PoseStamped p;p.pose.position.x=point.x_m;p.pose.position.y=point.y_m;p.pose.position.z=point.z_m;
        const double yaw = point.yaw_rad + (reverse_ && config_.reverse_flip_yaw ? kPi : 0.0);
        p.pose.orientation.z=std::sin(yaw*.5);p.pose.orientation.w=std::cos(yaw*.5);
        memory_path_.poses.push_back(p);
    };
    if(reverse_) {for(std::size_t i=current_index_+1;i>0;--i)add(route[i-1]);}
    else for(const auto& point:route)add(point);
}
void WaypointTracker::PublishMemoryRouteLocked() {
    if(!config_.publish_memory_route)return;
    const auto publication_now=ros::Time::now();
    const bool current_active=has_odometry_&&!task_id_.empty()&&
        (state_==State::RUNNING||state_==State::RETURNING||state_==State::RETURN_ALIGN||state_==State::PAUSED);
    const auto& pose=latest_odometry_.pose.pose;const auto& velocity=latest_odometry_.twist.twist;
    const double norm=pose.orientation.x*pose.orientation.x+pose.orientation.y*pose.orientation.y+
        pose.orientation.z*pose.orientation.z+pose.orientation.w*pose.orientation.w;
    const bool source_good=!latest_odometry_.header.stamp.isZero()&&!latest_odometry_.header.frame_id.empty()&&
        !latest_odometry_.child_frame_id.empty()&&std::isfinite(pose.position.x)&&std::isfinite(pose.position.y)&&std::isfinite(pose.position.z)&&
        std::isfinite(norm)&&std::abs(norm-1)<=.01&&std::isfinite(velocity.linear.x)&&std::isfinite(velocity.linear.y)&&std::isfinite(velocity.linear.z)&&
        std::isfinite(velocity.angular.x)&&std::isfinite(velocity.angular.y)&&std::isfinite(velocity.angular.z);
    const bool revoke_intent=memory_last_publication_resume_&&!resume_requested_;
    const auto steady_now=indooruav_avoidance::Clock::now();
    const bool rollback=publication_now<memory_last_publication_stamp_;
    const bool original_source_fresh=source_good&&memory_input_received_!=indooruav_avoidance::TimePoint{}&&steady_now>=memory_input_received_&&
        std::chrono::duration<double>(steady_now-memory_input_received_).count()<=config_.odometry_timeout_s;
    if(!source_good||rollback||(memory_initial_pending_&&steady_now>=memory_initial_deadline_)){
        memory_initial_disabled_=true;memory_initial_pending_=false;
    }
    if(current_active){memory_ever_active_=true;memory_initial_pending_=false;}
    const bool initial_idle=!memory_ever_active_&&!memory_initial_disabled_&&memory_input_trusted_&&
        task_id_.empty()&&tracking_run_==0&&memory_path_version_==0&&!current_active&&
        memory_last_publication_task_.empty()&&!memory_last_publication_active_&&
        memory_last_publication_good_&&original_source_fresh&&!revoke_intent&&
        latest_odometry_.header.frame_id==memory_last_publication_frame_&&latest_odometry_.child_frame_id==memory_last_publication_child_;
    if(initial_idle&&!publication_now.isZero()&&publication_now==memory_last_publication_stamp_){
        if(!memory_initial_pending_){
            memory_initial_pending_=true;
            memory_initial_deadline_=memory_input_received_+std::chrono::duration_cast<indooruav_avoidance::Clock::duration>(
                std::chrono::duration<double>(config_.odometry_timeout_s));
        }
        return;
    }
    memory_initial_pending_=false;

    // Only a same-task positive heartbeat can wait for the next actual ROS tick.
    // No message or source measurement is retained/re-stamped here: the next
    // invocation rebuilds CURRENT scope, intent, source stamp and expiry inputs.
    // Stop, task replacement and rollback are emitted immediately and preserve
    // their original clock so the existing consumer can revoke/fail closed.
    if(!publication_now.isZero()&&publication_now==memory_last_publication_stamp_&&
       task_id_==memory_last_publication_task_&&current_active&&memory_last_publication_active_&&
       source_good&&memory_last_publication_good_&&!revoke_intent&&
       latest_odometry_.header.frame_id==memory_last_publication_frame_&&latest_odometry_.child_frame_id==memory_last_publication_child_)return;
    indooruav_avoidance::RouteProgress msg;msg.header.stamp=publication_now;msg.header.seq=++memory_sequence_;
    msg.task_id=task_id_;msg.run_revision=tracking_run_;msg.route_revision=route_revision_;msg.path_version=memory_path_version_;
    msg.cruise_stage=static_cast<unsigned>(ObservedRouteStageLocked());msg.resume_requested=resume_requested_;msg.rotating_to_target=phase_==Phase::PHASE_ROTATE;
    msg.reverse=reverse_;msg.policy_modes=task_avoidance_.ModeCode();msg.odometry=latest_odometry_;msg.effective_path=memory_path_;
    msg.active=has_odometry_&&!task_id_.empty()&&(state_==State::RUNNING||state_==State::RETURNING||state_==State::RETURN_ALIGN||state_==State::PAUSED);
    msg.segment_index=reverse_&&current_index_<=memory_return_start_?memory_return_start_-current_index_:current_index_;
    const auto& route=ActiveRoute();if(current_index_<route.size())msg.source_index=route[current_index_].source_index;
    if(msg.segment_index+1>=memory_path_.poses.size())msg.active=false;
    memory_last_publication_stamp_=msg.header.stamp;memory_last_publication_task_=msg.task_id;memory_last_publication_active_=msg.active;memory_last_publication_resume_=msg.resume_requested;memory_last_publication_good_=source_good;memory_last_publication_frame_=latest_odometry_.header.frame_id;memory_last_publication_child_=latest_odometry_.child_frame_id;
    memory_route_publisher_.publish(msg);
}

RouteStage WaypointTracker::ObservedRouteStageLocked() const {
    if (!reverse_) return cruise_progress_.stage();
    const auto& route = ActiveRoute();
    if (!observable_boundaries_ || current_index_ >= route.size()) return RouteStage::None;
    // In reverse, the leg ending at the old end is still ascent. The stage
    // changes when the Tracker advances to the next target in return order.
    const auto target = route[current_index_].source_index;
    if (target >= exit_source_index_) return RouteStage::Ascent;
    if (target >= enter_source_index_) return RouteStage::RoofCruise;
    return RouteStage::Descent;
}

void WaypointTracker::PublishCruiseStageLocked() {
    PublishMemoryRouteLocked();
    if (task_id_.empty()) return;
    indooruav_msgs::CruiseStage message;
    message.header.stamp = ros::Time::now();
    message.task_id = task_id_;
    const bool running = state_ == State::RUNNING;
    const bool returning = state_ == State::RETURNING || state_ == State::RETURN_ALIGN;
    const auto stage = ObservedRouteStageLocked();
    message.stage = RouteStageName(!detour_return_ && (running || returning) ? stage : RouteStage::None);
    message.avoidance_enabled = running && cruise_progress_.enabled();
    message.avoidance_mode = indooruav_avoidance::PolicyModeName(!running ? PolicyMode::Off :
        stage == RouteStage::Ascent ? task_avoidance_.modes[0] :
        stage == RouteStage::RoofCruise ? task_avoidance_.modes[1] :
        stage == RouteStage::Descent ? task_avoidance_.modes[2] : PolicyMode::Off);
    cruise_stage_publisher_.publish(message);
}

void WaypointTracker::BeginCruiseObservation(const std::string& task_id, const AvoidanceSettings& options) {
    ResetCompletionNotificationsLocked();
    ResetAvoidanceExecutionLocked();
    ResetDetour();
    if (task_id_ != task_id) RetireTaskLocked();
    core_task_ = !task_id.empty();
    task_id_ = core_task_ ? task_id : boost::uuids::to_string(boost::uuids::random_generator()());
    SetTaskRouteLocked(options);
    BuildMemoryRouteLocked();
    cruise_progress_.End();
    if (options.any() || observable_boundaries_) {
        cruise_progress_.Begin(enter_source_index_, exit_source_index_, options);
    }
    PublishCruiseStageLocked();
    if (options.any()) PublishAvoidanceStatusLocked("awaiting_input");
}

void WaypointTracker::EndCruiseObservation() {
    ResetDetour();
    if (task_avoidance_.any()) {
        RequestProtectedHoldLocked();
        ResetAvoidanceExecutionLocked();
        avoidance_input_.reset();
    }
    cruise_progress_.End();
    if (task_avoidance_.any()) PublishAvoidanceStatusLocked("inactive");
    PublishCruiseStageLocked();
}

void WaypointTracker::RetireTaskLocked() {
    if (core_task_) retired_core_tasks_.insert(task_id_);
    task_id_.clear();
    core_task_ = false;
    core_run_ = 0;
    task_avoidance_ = {};
    mission_waypoints_.clear();
}

void WaypointTracker::ResetCompletionNotificationsLocked() {
    ++tracking_run_;
    cruise_complete_timer_.stop();
    cruise_complete_pending_ = false;
    cruise_complete_retry_count_ = 0;
    return_complete_timer_.stop();
    return_complete_pending_ = false;
    return_complete_retry_count_ = 0;
}

bool WaypointTracker::StartServiceCallback(
    ros::ServiceEvent<std_srvs::Empty::Request, std_srvs::Empty::Response>& event) {
    std::lock_guard<std::mutex> lock(mutex_);
    AvoidanceSettings options;
    std::string id, diagnostic;
    if (!ReadMissionHeaders(event.getConnectionHeader(), &id, &options, &diagnostic)) {
        ROS_ERROR_STREAM("[WaypointTracker] Start rejected: " << diagnostic);
        return false;
    }
    const bool active = state_ == State::RUNNING || state_ == State::RETURNING ||
                        state_ == State::RETURN_ALIGN || state_ == State::PAUSED;
    const bool completed = state_ == State::FINISHED || state_ == State::RETURN_FINISHED;
    if (!id.empty()) {
        if (retired_core_tasks_.count(id) || (completed && id == task_id_)) {
            ROS_ERROR("[WaypointTracker] Start rejected: the Core task has ended.");
            return false;
        }
        if (core_task_ && !completed && id != task_id_) {
            ROS_ERROR("[WaypointTracker] Start rejected: a different Core task is already assigned.");
            return false;
        }
    }
    const auto core_run = options.any() ? ReadCruiseRun(event.getConnectionHeader()) : 0;
    if (task_avoidance_.any() && !completed) {
        const bool matching_run = active ? core_run == core_run_ : core_run > core_run_;
        if (id != task_id_ || !MatchesSnapshot(options, task_avoidance_) || !matching_run) {
            ROS_ERROR("[WaypointTracker] Start rejected: avoidance task snapshot or run does not match.");
            return false;
        }
    } else if (active && options.any()) {
        ROS_ERROR("[WaypointTracker] Start rejected: cannot enable avoidance mid-run.");
        return false;
    }
    if (options.any() && !core_run) {
        ROS_ERROR("[WaypointTracker] Start rejected: enabled Cruise requires a run identity.");
        return false;
    }
    if (!active && protected_owned_ && !ReleaseProtectedLocked()) {
        ROS_ERROR("[WaypointTracker] Start rejected: protected control handoff pending.");
        return false;
    }
    if (state_ != State::PAUSED) {
        nh_.param<bool>("/indooruav_waypoint/waypoint_tracker/global_pitch_override",
                        global_pitch_override_, false);
        nh_.param<double>("/indooruav_waypoint/waypoint_tracker/global_pitch_deg",
                          global_pitch_deg_, -45.0);
        ROS_INFO("[WaypointTracker] global gimbal pitch config: override=%d pitch=%.2f",
                 global_pitch_override_ ? 1 : 0, global_pitch_deg_);
    }

    if (!CheckCruiseRequest(id, options, &diagnostic)) {
        ROS_ERROR_STREAM("[WaypointTracker] Start rejected: " << diagnostic);
        return false;
    }

    if (!initialized_ || (options.any() ? staged_waypoints_.empty() : waypoints_.empty())) {
        ROS_WARN("[WaypointTracker] Start rejected: not initialized or no waypoints.");
        return false;
    }

    if (!has_odometry_) {
        ROS_WARN("[WaypointTracker] Start rejected: no odometry received yet on %s",
                 config_.current_odometry_topic.c_str());
        return false;
    }

    if (active && !core_task_ && !id.empty()) {
        // Preserve the old no-op/resume behavior when Core calls an already
        // active standalone Tracker. Pair the observation without moving its cursor.
        task_id_ = id;
        core_task_ = true;
        PublishCruiseStageLocked();
    }

    switch (state_) {
        case State::RUNNING:
            ROS_INFO("[WaypointTracker] Already RUNNING, no change.");
            return true;
        case State::RETURNING:
            ROS_INFO("[WaypointTracker] Already RETURNING, no change.");
            return true;
        case State::RETURN_ALIGN:
            ROS_INFO("[WaypointTracker] Already RETURN_ALIGN, keeping its yaw target.");
            return true;
        case State::PAUSED:
            if (ProductionRoute() && !reverse_ && (detour_branch_ || detour_pending_)) {
                if (ProductionStage() && !ValidateDetourOdometry(ros::Time::now())) return false;
                EnterRunningLocked();
                detour_human_ = false;
                resume_requested_ = true;
                using Request=indooruav_avoidance::DetourRequest;
                RequestDetour(detour_request_.action==Request::ASCEND ? Request::ASCEND :
                    detour_branch_ ? Request::VERIFY : Request::TRACK);
                PublishCruiseStageLocked();
                return true;
            }
            if (return_align_pending_) {
                ResumeReturnAlignLocked();
                PublishCruiseStageLocked();
                return true;
            }
            // 暂停时保留了方向：从返航暂停恢复必须回到 RETURNING，而不是从头开始巡航
            if (reverse_) {
                ResumeReturningLocked();
                ROS_INFO_STREAM("[WaypointTracker] Resumed RETURNING from PAUSED at index "
                                << current_index_);
            } else {
                EnterRunningLocked();
                if (task_avoidance_.any() &&
                    execution_progress_.mode == indooruav_avoidance::Mode::Suspended) {
                    resume_requested_ = true;
                }
                ROS_INFO_STREAM("[WaypointTracker] Resumed from PAUSED at index "
                                << current_index_);
            }
            PublishCruiseStageLocked();
            return true;
        case State::FINISHED:
        case State::RETURN_FINISHED:
            current_index_ = 0;
            EnterRunningLocked();
            BeginCruiseObservation(id, options);
            core_run_ = core_run;
            ROS_INFO("[WaypointTracker] Restarted from index 0 (was finished).");
            return true;
        case State::IDLE:
        default:
            current_index_ = 0;
            EnterRunningLocked();
            BeginCruiseObservation(id, options);
            core_run_ = core_run;
            ROS_INFO("[WaypointTracker] Started from index 0.");
            return true;
    }
}

bool WaypointTracker::PauseServiceCallback(std_srvs::Empty::Request& req,
                                           std_srvs::Empty::Response& res) {
    (void)req;
    (void)res;
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_) {
        ROS_WARN("[WaypointTracker] Pause rejected: not initialized.");
        return false;
    }

    if (state_ == State::PAUSED) {
        ROS_INFO("[WaypointTracker] Already PAUSED.");
        return true;
    }

    if (state_ != State::RUNNING && state_ != State::RETURNING && state_ != State::RETURN_ALIGN) {
        ROS_WARN("[WaypointTracker] Pause rejected: state=%s (only RUNNING/RETURNING/RETURN_ALIGN can pause).",
                 StateName());
        return false;
    }

    EnterPausedLocked();
    ROS_INFO_STREAM("[WaypointTracker] Paused at index " << current_index_
                    << " (direction=" << (reverse_ ? "RETURN" : "FORWARD") << ")");
    return true;
}

bool WaypointTracker::StopServiceCallback(
    ros::ServiceEvent<std_srvs::Empty::Request, std_srvs::Empty::Response>& event) {
    std::lock_guard<std::mutex> lock(mutex_);
    AvoidanceSettings options;
    std::string id, diagnostic;
    if (!ReadMissionHeaders(event.getConnectionHeader(), &id, &options, &diagnostic)) {
        ROS_ERROR_STREAM("[WaypointTracker] Stop rejected: " << diagnostic);
        return false;
    }
    // Core's DataCollection action stops the tracker but keeps the task alive
    // so the subsequent start can restart index zero with the same snapshot.
    const bool preserve_core_task = !id.empty();
    if (preserve_core_task &&
        ((core_task_ && (id != task_id_ || !MatchesSnapshot(options, task_avoidance_) ||
           (options.any() && ReadCruiseRun(event.getConnectionHeader()) != core_run_))) ||
         (!core_task_ && options.any()) || retired_core_tasks_.count(id))) {
        ROS_ERROR("[WaypointTracker] Stop rejected: Core task snapshot does not match.");
        return false;
    }

    if (!initialized_) {
        ROS_WARN("[WaypointTracker] Stop rejected: not initialized.");
        return true;
    }

    // If an earlier start found no odometry, there may be no paired task yet.
    // A valid DataCollection stop still has the legacy effect of stopping.
    EnterIdleLocked(preserve_core_task && core_task_);
    ROS_INFO("[WaypointTracker] Stopped and reset to index 0.");
    return true;
}

// 返航：从当前航点开始，沿航点序列反方向逐个回退，最终回到 index 0。
// 只允许在 PAUSED（或已到达末点的 FINISHED）状态下发起——上层状态机也只会
// 在 Paused 时下发 ReturnCommand，这里做第二道闸门，
// 避免飞行中（RUNNING）被直接切入返航。
bool WaypointTracker::ReturnServiceCallback(std_srvs::Empty::Request& req,
                                            std_srvs::Empty::Response& res) {
    (void)req;
    (void)res;
    std::lock_guard<std::mutex> lock(mutex_);

    if (ProductionRoute() && (detour_branch_ || detour_return_)) return DetourReturn();

    if (task_avoidance_.any() || protected_owned_) {
        ROS_WARN("[WaypointTracker] Return rejected: avoidance task still owns the route.");
        return false;
    }

    if (!initialized_ || waypoints_.empty()) {
        ROS_WARN("[WaypointTracker] Return rejected: not initialized or no waypoints.");
        return false;
    }

    if (state_ == State::RETURNING || state_ == State::RETURN_ALIGN) {
        ROS_INFO("[WaypointTracker] Already returning; keeping its current target.");
        return true;
    }

    if (state_ != State::PAUSED && state_ != State::FINISHED) {
        ROS_WARN("[WaypointTracker] Return rejected: state=%s. 必须在暂停状态返航"
                 "（飞行中不允许直接返航）；若飞行已结束请先 pause 或 stop。",
                 StateName());
        return false;
    }

    if (return_align_pending_) {
        ResumeReturnAlignLocked();
        PublishCruiseStageLocked();
        return true;
    }
    if (state_ == State::PAUSED && reverse_) {
        ResumeReturningLocked();
        PublishCruiseStageLocked();
        return true;
    }
    EnterReturningLocked();
    ROS_INFO("[WaypointTracker] RETURNING started at index %zu/%zu.",
             current_index_, waypoints_.size());
    return true;
}

// =============================================================================
// 状态机内部转换（locked 版本，调用方需持有 mutex_）
// =============================================================================

void WaypointTracker::EnterIdleLocked(bool preserve_core_task) {
    return_align_pending_ = false;
    return_align_target_yaw_ = 0.0;
    EndCruiseObservation();
    ResetCompletionNotificationsLocked();
    if (!preserve_core_task) RetireTaskLocked();
    current_index_ = 0;
    state_ = State::IDLE;
    stop_action_pending_ = false;
    phase_ = Phase::PHASE_ROTATE;
    reverse_ = false;
    yaw_limiter_.SetLimits(config_.yaw_limits);  // 恢复默认 yaw 限幅
    ResetLimiters();
    last_control_time_ = ros::Time();
}

void WaypointTracker::EnterRunningLocked() {
    ui_obstacle_.scope(task_id_);
    if (state_==State::PAUSED) ui_obstacle_.resumed();
    return_align_pending_ = false;
    return_align_target_yaw_ = 0.0;
    state_ = State::RUNNING;
    reverse_ = false;
    // 每次进入 RUNNING 都从当前航点的“原地旋转”阶段开始；
    // 限幅器一律清零，保证旋转从静止起步，避免 pause/stop 残留状态污染。
    phase_ = Phase::PHASE_ROTATE;
    yaw_limiter_.SetLimits(config_.yaw_limits);  // 恢复默认 yaw 限幅
    ResetLimiters();
    last_control_time_ = ros::Time();
}

void WaypointTracker::EnterPausedLocked() {
    const bool ui_confirmed_detour_fault=detour_human_; // capture before the existing reset
    if (ProductionRoute() && !reverse_) {
        if (detour_branch_ && !detour_return_) RecordDetourPosition(ros::Time::now());
        detour_have_result_ = false;
        detour_departure_selected_ = false;
        deferred_detour_result_.reset();
        detour_human_ = false;
        detour_pending_ = true;
        PublishZeroVelocityCommand();
        PublishDetourStatus("paused");
    }
    state_ = State::PAUSED;
    ui_obstacle_.scope(task_id_); ui_obstacle_.paused(ui_confirmed_detour_fault,ros::WallTime::now().toNSec()/1000000);
    SuspendAvoidanceLocked();
    PublishCruiseStageLocked();
    // reverse_ 刻意不清零：暂停只是冻结，方向要留到 resume 时使用
    phase_ = Phase::PHASE_ROTATE;
    yaw_limiter_.SetLimits(config_.yaw_limits);  // 恢复默认 yaw 限幅
    ResetLimiters();
    last_control_time_ = ros::Time();
}

void WaypointTracker::EnterFinishedLocked() {
    return_align_pending_ = false;
    return_align_target_yaw_ = 0.0;
    EndCruiseObservation();
    state_ = State::FINISHED;
    phase_ = Phase::PHASE_ROTATE;
    reverse_ = false;
    ResetGlobalPitchConfig();
    yaw_limiter_.SetLimits(config_.yaw_limits);  // 恢复默认 yaw 限幅
    ResetLimiters();
    last_control_time_ = ros::Time();
    ROS_INFO("[WaypointTracker] All waypoints completed. Holding position.");
}

// 进入返航：把当前目标索引回退一个，然后从该航点开始反方向逐个回退。
// 之所以回退一个，是因为 current_index_ 表示"正在飞往的目标"，
// 返航的第一步应当回到"上一个已经离开的航点"。
void WaypointTracker::EnterReturningLocked() {
    return_align_pending_ = false;
    return_align_target_yaw_ = 0.0;
    EndCruiseObservation();
    ResetCompletionNotificationsLocked();
    stop_action_pending_ = false;
    if (ActiveRoute().empty()) {
        EnterIdleLocked();
        return;
    }

    reverse_ = true;
    ResumeReturningLocked();

    if (current_index_ > 0) {
        --current_index_;
    }
    if (current_index_ >= ActiveRoute().size()) {
        current_index_ = ActiveRoute().size() - 1;
    }
    BuildMemoryRouteLocked();
}

void WaypointTracker::ResumeReturningLocked() {
    ui_obstacle_.scope(task_id_); if(state_==State::PAUSED) ui_obstacle_.resumed();
    state_ = State::RETURNING;
    phase_ = Phase::PHASE_ROTATE;
    ResetLimiters();
    last_control_time_ = ros::Time();
}

// 返航到达第一个停留点（index 0）后、进入 RETURN_FINISHED 之前的“降落前对准”：
// 在原地再旋转 return_align_extra_yaw_deg（默认 180°），让机头朝向回到便于降落的方向，
// 转到位后再进入 RETURN_FINISHED（由它通知状态机切 Land）。
// 返回 false 表示参数 <=0（不做额外旋转），调用方直接走 RETURN_FINISHED。
bool WaypointTracker::EnterReturnAlignLocked() {
    if (ActiveRoute().empty()) {
        return false;
    }

    const double extra_rad = DegToRad(config_.return_align_extra_yaw_deg);
    if (std::fabs(extra_rad) < 1e-6) {
        return false;
    }

    // 返航末段本来的指令朝向：反方向飞行时已翻转 180°（与 ComputeDesiredWorldVelocities 一致）
    const double base_yaw = config_.reverse_flip_yaw
                                ? ActiveRoute().front().yaw_rad + kPi
                                : ActiveRoute().front().yaw_rad;
    return_align_target_yaw_ = NormalizeAngleRad(base_yaw + extra_rad);

    return_align_pending_ = true;
    ResumeReturnAlignLocked();

    ROS_INFO("[WaypointTracker] Return reached first waypoint (index 0). "
             "Rotating %.1f deg in place for landing alignment "
             "(target yaw=%.1f deg, tolerance=%.1f deg, yaw_speed=%.1f deg/s, ~%.1f s).",
             config_.return_align_extra_yaw_deg,
             return_align_target_yaw_ * 180.0 / kPi,
             config_.yaw_rotation_tolerance_rad * 180.0 / kPi,
             config_.return_align_yaw_speed_radps * 180.0 / kPi,
             config_.return_align_yaw_speed_radps > 1e-6
                 ? std::fabs(extra_rad) / config_.return_align_yaw_speed_radps
                 : 0.0);
    return true;
}

// Resume the existing absolute yaw goal; never derive a new 180-degree turn
// from the intermediate pose. The pause path has already reset the tick clock.
void WaypointTracker::ResumeReturnAlignLocked() {
    state_ = State::RETURN_ALIGN;
    phase_ = Phase::PHASE_ROTATE;
    reverse_ = true;
    auto limits = config_.yaw_limits;
    if (config_.return_align_yaw_speed_radps > limits.v_max + 1e-9) {
        limits.v_max = config_.return_align_yaw_speed_radps;
    }
    yaw_limiter_.SetLimits(limits);
    ResetLimiters();
}

void WaypointTracker::EnterReturnFinishedLocked() {
    return_align_pending_ = false;
    return_align_target_yaw_ = 0.0;
    state_ = State::RETURN_FINISHED;
    phase_ = Phase::PHASE_ROTATE;
    reverse_ = false;
    ResetGlobalPitchConfig();
    yaw_limiter_.SetLimits(config_.yaw_limits);  // 对准阶段若改过限幅，这里恢复
    ResetLimiters();
    last_control_time_ = ros::Time();
    ROS_INFO("[WaypointTracker] Return finished at first waypoint. Holding position, "
             "waiting for upper layer to switch to Land.");
}

void WaypointTracker::ResetGlobalPitchConfig() {
    // 本次巡航结束：清除参数服务器上的全局云台配置，避免残留到下一次任务。
    // 下一次巡航若遥控器未重新下发 0x78，则按各航点自身记录的 gimbal_pitch 执行。
    if (!global_pitch_override_ && std::fabs(global_pitch_deg_ - (-45.0)) < 1e-6) {
        return;
    }
    global_pitch_override_ = false;
    global_pitch_deg_ = -45.0;
    nh_.setParam("/indooruav_waypoint/waypoint_tracker/global_pitch_override", false);
    nh_.setParam("/indooruav_waypoint/waypoint_tracker/global_pitch_deg", -45.0);
    ROS_INFO("[WaypointTracker] global gimbal pitch config cleared after mission end");
}

const char* WaypointTracker::StateName() const {
    switch (state_) {
        case State::IDLE:            return "IDLE";
        case State::RUNNING:         return "RUNNING";
        case State::PAUSED:          return "PAUSED";
        case State::FINISHED:        return "FINISHED";
        case State::RETURNING:       return "RETURNING";
        case State::RETURN_ALIGN:    return "RETURN_ALIGN";
        case State::RETURN_FINISHED: return "RETURN_FINISHED";
        default:                     return "UNKNOWN";
    }
}

void WaypointTracker::ResetLimiters() {
    xy_vx_limiter_.Reset();
    xy_vy_limiter_.Reset();
    z_limiter_.Reset();
    yaw_limiter_.Reset();
}

// =============================================================================
// 主控制循环
// =============================================================================

void WaypointTracker::ControlTimerCallback(const ros::TimerEvent& event) {
    (void)event;
    if (!initialized_) {
        return;
    }
    RunControlStep(ros::Time::now());

    // 锁外：检查巡航完成标志，触发 oneshot timer
    if (cruise_complete_pending_) {
        cruise_complete_pending_ = false;
        cruise_complete_timer_.stop();   // 复位 started_，保证 oneshot 能被重新排程
        cruise_complete_timer_.start();
    }

    // 锁外：检查返航完成标志，同样走 oneshot timer
    if (return_complete_pending_) {
        return_complete_pending_ = false;
        return_complete_timer_.stop();
        return_complete_timer_.start();
    }
}

void WaypointTracker::CruiseCompleteTimerCallback(const ros::TimerEvent&) {
    NotifyCompletion(State::FINISHED, cruise_complete_client_, "cruise_complete",
                     kMaxCruiseCompleteRetries, cruise_complete_retry_count_, cruise_complete_pending_);
}

void WaypointTracker::ReturnCompleteTimerCallback(const ros::TimerEvent&) {
    NotifyCompletion(State::RETURN_FINISHED, return_complete_client_, "return_complete",
                     kMaxReturnCompleteRetries, return_complete_retry_count_, return_complete_pending_);
}

void WaypointTracker::NotifyCompletion(State completed_state, ros::ServiceClient& client, const char* service,
                                       int max_retries, int& retries, std::atomic<bool>& pending) {
    std::size_t run;
    ros::M_string headers;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (state_ != completed_state) return;
        run = tracking_run_;
        if (task_avoidance_.any()) {
            headers = {{"indooruav_task_id", task_id_}, {"indooruav_avoidance_mask", Mask(task_avoidance_)},
                {"indooruav_avoidance_modes", task_avoidance_.ModeCode()},
                       {"indooruav_cruise_run", std::to_string(core_run_)}};
        }
    }
    const auto& topic = completed_state == State::FINISHED ? config_.cruise_complete_service_name :
                                                            config_.return_complete_service_name;
    auto completion = headers.empty() ? client : nh_.serviceClient<std_srvs::Empty>(topic, false, headers);

    // The node uses ros::spin(). Do not hold the state mutex while waiting
    // for Core to process the completion event.
    const bool available = completion.waitForExistence(ros::Duration(2.0));
    std_srvs::Empty request;
    const bool success = available && completion.call(request);

    std::lock_guard<std::mutex> lock(mutex_);
    if (state_ != completed_state || run != tracking_run_) return;
    if (success) {
        ROS_INFO("[WaypointTracker] Called %s event successfully. Self-reset to IDLE.", service);
    } else {
        ++retries;
        if (retries < max_retries) {
            ROS_WARN_THROTTLE(1.0, "[WaypointTracker] %s service %s, retry %d/%d.",
                              service, available ? "call failed" : "unavailable", retries, max_retries);
            pending = true;
            return;
        }
        ROS_ERROR("[WaypointTracker] %s service %s after %d retries, giving up.",
                  service, available ? "call failed" : "unavailable", retries);
    }
    EnterIdleLocked();
}

void WaypointTracker::RunControlStep(const ros::Time& now) {
    geometry_msgs::Twist detour_command;
    bool detour_handled = false;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (ProductionRoute() && !stop_action_pending_) detour_handled = DetourControl(now, &detour_command);
    }
    if (detour_handled) {
        velocity_command_publisher_.publish(detour_command);
        PublishStatus();
        return;
    }
    bool handling_stop = false;
    bool publish_stop_zero = false;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (stop_action_pending_) {
            handling_stop = true;
            publish_stop_zero = !protected_owned_;
            RequestProtectedHoldLocked();
            // 停点动作期间保持绕行请求心跳：否则检测端因请求过期停止发布
            // 有效观测，Core 的绕行监视器会在 1.2s 后误判证据过期并暂停整条航线。
            if (ProductionRoute() && detour_pending_ && !detour_stopping_ &&
                !detour_human_ && !detour_request_.task_id.empty())
                PublishDetourRequest(now);
            if (state_ == State::RUNNING &&
                (stop_action_done_ || (now - stop_action_started_).toSec() >= 3.5)) {
                if (!stop_action_done_) ROS_WARN("[WaypointTracker] stop action %u timed out", stop_action_sequence_);
                stop_action_pending_ = false;
                stop_action_done_ = false;
                ++current_index_;
                if (current_index_ >= ActiveRoute().size()) EnterFinishedLocked();
                else {
                    phase_ = Phase::PHASE_ROTATE;
                    ResetLimiters();
                    last_control_time_ = ros::Time();
                }
            }
        }
    }
    if (handling_stop) {
        if (publish_stop_zero) PublishZeroVelocityCommand();
        PublishStatus();
        return;
    }
    geometry_msgs::Twist out_cmd;
    bool publish_zero_once = false;
    bool publish_cmd = false;
    bool publish_desired_step = false;
    int stop_arrived_number = 0;
    std::string stop_action_request;

    {
        std::lock_guard<std::mutex> lock(mutex_);

        // 追踪态：正方向 RUNNING 与反方向 RETURNING 共用同一套追踪逻辑，
        // 区别只在“到达后 index 怎么走”和“目标 yaw 是否翻转”。
        const bool tracking = (state_ == State::RUNNING || state_ == State::RETURNING);
        // 返航末段降落对准：只做原地 yaw 旋转，不追踪位置
        const bool aligning = (state_ == State::RETURN_ALIGN);
        const bool reverse = (state_ == State::RETURNING);
        const auto& route = ActiveRoute();
        const auto step = tracking ? SelectExecutionStepLocked(now) : ExecutionStep::Legacy;
        const bool temporary = step == ExecutionStep::Temporary;
        const bool handoff = step == ExecutionStep::FinalHandoff;
        const bool protected_step = step == ExecutionStep::Original || temporary || handoff;
        // 保持成员与当前方向一致（PAUSED 时不被覆盖，留给 resume 判断）
        if (tracking) {
            reverse_ = reverse;
        }

        // 非追踪状态：维持悬停（RETURN_ALIGN 需要在原地转 yaw，单独处理）
        if (!tracking && !aligning) {
            // 持续以低频发零速指令，避免飞控失控保护
            // （IDLE/PAUSED/FINISHED/RETURN_FINISHED 都走这里）
            ResetLimiters();
            last_control_time_ = ros::Time();
            // 直接构造零速指令（默认全 0）
            if (protected_owned_ && state_ != State::PAUSED) ReleaseProtectedLocked();
            publish_cmd = !protected_owned_;
            // 发布期望里程计（当前目标航点），方便 RViz 观察
            publish_desired_step = !route.empty();
            // 检测 FINISHED 状态，设置巡航完成标志
            if (state_ == State::FINISHED && !cruise_complete_pending_) {
                cruise_complete_pending_ = true;
            }
            // 检测 RETURN_FINISHED 状态，设置返航完成标志
            if (state_ == State::RETURN_FINISHED && !return_complete_pending_) {
                return_complete_pending_ = true;
            }
        } else if (step == ExecutionStep::Hold) {
            last_control_time_ = ros::Time();
            publish_desired_step = !route.empty();
        } else {
            // RUNNING / RETURNING / RETURN_ALIGN：需要里程计的控制逻辑

            if (!has_odometry_) {
                ROS_WARN_THROTTLE(
                    1.0,
                    "[WaypointTracker] RUNNING but no odometry received on %s",
                    config_.current_odometry_topic.c_str());
                publish_cmd = true;  // 发零速保持安全
                publish_desired_step = !route.empty();
            } else {
                const double odometry_age =
                    (now - latest_odometry_stamp_).toSec();
                // Original-route detour tracking has already checked its own
                // odometry and the current detour permit in DetourControl.
                if (!ProductionStage() && odometry_age > config_.odometry_timeout_s) {
                    ROS_WARN_THROTTLE(
                        1.0,
                        "[WaypointTracker] Odometry stale (age=%.3f s > %.3f s), "
                        "holding position.",
                        odometry_age, config_.odometry_timeout_s);
                    ResetLimiters();
                    last_control_time_ = ros::Time();
                    if (!stale_zero_command_sent_ && !protected_step) {
                        publish_zero_once = true;
                        stale_zero_command_sent_ = true;
                    }
                    if (protected_step) RejectProtectedOutputLocked("stale_tracker_odometry");
                    publish_desired_step = !route.empty();
                } else {
                    stale_zero_command_sent_ = false;

                    // 计算 dt
                    double dt = 0.0;
                    if (!last_control_time_.isZero()) {
                        dt = (now - last_control_time_).toSec();
                    }
                    if (dt < 0.0 || dt > kMaxStepDtSeconds) {
                        ResetLimiters();
                        dt = 0.0;
                    }
                    last_control_time_ = now;

                    if (aligning) {
                        // ── 返航末段：降前对准，原地再转 return_align_extra_yaw_deg ──
                        const double current_yaw = GetYawFromQuaternion(
                            latest_odometry_.pose.pose.orientation);
                        const double yaw_err = NormalizeAngleRad(
                            return_align_target_yaw_ - current_yaw);
                        const double abs_yaw_err = std::fabs(yaw_err);

                        if (abs_yaw_err <= config_.yaw_rotation_tolerance_rad) {
                            // 对准完成：进入 RETURN_FINISHED，由它通知上层切 Land
                            EnterReturnFinishedLocked();
                            publish_cmd = true;
                            publish_desired_step = false;
                        } else {
                            const double v_stop_yaw = std::sqrt(
                                2.0 * config_.yaw_limits.a_max * abs_yaw_err);
                            const double v_p_yaw =
                                config_.kp_yaw_rotate * abs_yaw_err;
                            const double yaw_speed_mag = std::min(
                                {config_.return_align_yaw_speed_radps,
                                 v_stop_yaw, v_p_yaw});
                            out_cmd.linear.x = 0.0;
                            out_cmd.linear.y = 0.0;
                            out_cmd.linear.z = 0.0;
                            out_cmd.angular.z = yaw_limiter_.Update(
                                SignOf(yaw_err) * yaw_speed_mag, dt);
                            publish_cmd = true;
                            publish_desired_step = true;
                            ROS_INFO_THROTTLE(
                                1.0,
                                "[WaypointTracker] Return landing alignment: "
                                "yaw_err=%.1f deg, yaw_rate=%.2f rad/s",
                                abs_yaw_err * 180.0 / kPi, out_cmd.angular.z);
                        }
                    } else if (route.empty() ||
                        current_index_ >= route.size()) {
                        EnterFinishedLocked();
                        publish_cmd = true;
                        publish_desired_step = false;
                    } else {
                        // 计算期望世界系速度并执行限幅
                        double vx_world = 0.0;
                        double vy_world = 0.0;
                        double vz_world = 0.0;
                        double vyaw = 0.0;
                        bool arrived = false;

                        // 提取当前 yaw（用于机体系转换）
                        const double current_yaw = GetYawFromQuaternion(
                            latest_odometry_.pose.pose.orientation);

                        // 限幅器内部对 dt<=0 已做防御（保持 v_cmd 不变）
                        const auto& original = route[current_index_];
                        const auto stage = ObservedRouteStageLocked();
                        const bool boundary = reverse
                            ? config_.publish_memory_route && observable_boundaries_ &&
                                (original.source_index == exit_source_index_ || original.source_index == enter_source_index_)
                            : (stage == RouteStage::Ascent && original.source_index == enter_source_index_) ||
                                (stage == RouteStage::RoofCruise && original.source_index == exit_source_index_);
                        const bool approach = !reverse && !temporary && detour_departure_selected_ &&
                            detour_have_result_ && detour_request_.action==indooruav_avoidance::DetourRequest::TRACK &&
                            stage==RouteStage::Ascent;
                        const bool departure_target = approach && current_index_==detour_departure_segment_;
                        const bool departure_pass = approach && current_index_<detour_departure_segment_;
                        Waypoint target = temporary ? TemporaryTargetLocked() : original;
                        if (departure_pass) target.stop=false;
                        if (departure_target) {
                            target.stop=true;
                            target.x_m=detour_departure_goal_.x;
                            target.y_m=detour_departure_goal_.y;
                            target.z_m=detour_departure_goal_.z;
                        }
                        const bool final_original = !reverse && !temporary && current_index_ + 1 == route.size();
                        const bool precise_arrival = temporary || boundary ||
                            (observable_boundaries_ && final_original) ||
                            (protected_step && (final_original || ascent_rejoined_)) ||
                            (ProductionRoute() && detour_rejoined_);
                        if (handoff) {
                            const auto& position = latest_odometry_.pose.pose.position;
                            arrived = std::hypot(target.x_m - position.x, target.y_m - position.y)
                                          <= config_.xy_arrival_tolerance_m &&
                                      std::abs(target.z_m - position.z) <= config_.z_arrival_tolerance_m;
                        } else {
                            const auto stage_number = static_cast<std::size_t>(stage);
                            const bool check_return_corridor = reverse && stage_number > 0 &&
                                stage_number <= return_hover_stages_.size() && return_hover_stages_[stage_number - 1];
                            ComputeDesiredWorldVelocities(target, temporary ? temporary_phase_ : phase_,
                                precise_arrival, check_return_corridor, dt, current_yaw,
                                &vx_world, &vy_world, &vz_world, &vyaw, &arrived);
                            if (departure_pass && arrived) {
                                const auto& p=latest_odometry_.pose.pose.position;
                                arrived=std::hypot(original.x_m-p.x,original.y_m-p.y)<=config_.xy_arrival_tolerance_m&&
                                    std::abs(original.z_m-p.z)<=config_.z_arrival_tolerance_m;
                            }
                        }

                        bool submitted = !handoff || arrived;
                        if (protected_step && !handoff) {
                            geometry_msgs::Twist protected_command;
                            TransformWorldFluVelocityToBodyFlu(vx_world, vy_world, current_yaw,
                                &protected_command.linear.x, &protected_command.linear.y);
                            protected_command.linear.z = vz_world;
                            protected_command.angular.z = vyaw;
                            submitted = SubmitProtectedLocked(protected_command);
                        }
                        if (protected_step && final_original && submitted && arrived) {
                            final_handoff_pending_ = true;
                            submitted = ReleaseProtectedLocked();
                            if (!submitted) PublishAvoidanceStatusLocked("handoff_pending");
                        } else if (handoff) {
                            RequestProtectedHoldLocked();
                            PublishAvoidanceStatusLocked("final_target_unconfirmed");
                        }

                        if (!submitted) {
                            publish_desired_step = true;
                        } else if (temporary) {
                            if (arrived) AdvanceTemporaryLocked();
                            publish_desired_step = true;
                        } else if (arrived && !departure_target) {
                            detour_rejoined_ = false;
                            const std::size_t old_index = current_index_;
                            const bool current_is_stop = original.stop && !departure_pass;

                            if (reverse) {
                                // ── 返航方向：索引递减，到 index 0 即回到第一个停留点 ──
                                if (old_index == 0) {
                                    // 回到第一个 stop 点后，先原地再转一个角度做降落对准，
                                    // 转到位才进入 RETURN_FINISHED（再通知上层切 Land）
                                    if (EnterReturnAlignLocked()) {
                                        publish_cmd = true;  // 本 tick 先零速
                                        publish_desired_step = true;
                                    } else {
                                        ROS_INFO("[WaypointTracker] Return reached first waypoint "
                                                 "(index 0). Return finished.");
                                        EnterReturnFinishedLocked();
                                        publish_cmd = true;
                                        publish_desired_step = false;
                                    }
                                } else {
                                    --current_index_;
                                    // 反向到达一个航点后同样原地转向再前进，
                                    // 保证每一段都从静止起步、姿态可控。
                                    phase_ = Phase::PHASE_ROTATE;
                                    ResetLimiters();
                                    out_cmd.linear.x = 0.0;
                                    out_cmd.linear.y = 0.0;
                                    out_cmd.linear.z = 0.0;
                                    out_cmd.angular.z = 0.0;
                                    publish_cmd = true;
                                    publish_desired_step = true;
                                    if (stage != ObservedRouteStageLocked()) PublishCruiseStageLocked();
                                    ROS_INFO("[WaypointTracker] Return passed index %zu, "
                                             "next target index %zu.",
                                             old_index, current_index_);
                                }
                                // 返航途中刻意不发布 stop_arrived：
                                // 该话题会触发前端的航点拍照/回传逻辑，反向经过时不应重复触发。
                            } else {
                                const std::size_t next_index = old_index + 1;
                                const auto before = cruise_progress_.stage();
                                const auto& target = route[old_index];
                                if ((before == RouteStage::Ascent && target.source_index == enter_source_index_) ||
                                    (before == RouteStage::RoofCruise && target.source_index == exit_source_index_)) {
                                    const auto& position = latest_odometry_.pose.pose.position;
                                    const auto result = cruise_progress_.ObserveTarget(
                                        target.source_index, true,
                                        std::hypot(target.x_m - position.x, target.y_m - position.y),
                                        target.z_m - position.z, config_.xy_arrival_tolerance_m,
                                        config_.z_arrival_tolerance_m);
                                    if (result == TargetResult::Incompatible) {
                                        ROS_WARN("[WaypointTracker] Stage observation ended at source index %zu: "
                                                 "legacy target passed without strict XYZ arrival.", target.source_index);
                                    }
                                } else if (task_avoidance_.any() &&
                                    ((before == RouteStage::Ascent && target.source_index > enter_source_index_) ||
                                     (before == RouteStage::RoofCruise && target.source_index > exit_source_index_))) {
                                    cruise_progress_.End();
                                }

                                if (protected_step) {
                                    if (before != cruise_progress_.stage()) ResetAvoidanceExecutionLocked();
                                    ascent_rejoined_ = false;
                                }
                                stage_boundary_failed_ = task_avoidance_.any() &&
                                    cruise_progress_.stage() == RouteStage::None &&
                                    next_index < route.size() &&
                                    AvoidanceEnabledForSource(route[next_index].source_index, task_avoidance_);
                                if (!stage_boundary_failed_ && !current_is_stop) current_index_ = next_index;
                                if (before != cruise_progress_.stage()) PublishCruiseStageLocked();

                                if (stage_boundary_failed_) {
                                    // An observed XY-only legacy pass cannot commit a protected transition.
                                    ResetLimiters();
                                    publish_cmd = true;
                                    publish_desired_step = true;
                                } else if (current_is_stop) {
                                    ROS_INFO("[WaypointTracker] Arrived at stop waypoint #%d (index %zu/%zu)",
                                             target.stop_number, old_index, route.size() - 1);
                                    stop_arrived_number = target.stop_number;
                                    stop_action_pending_ = true;
                                    stop_action_done_ = false;
                                    stop_action_started_ = now;
                                    ++stop_action_sequence_;
                                    // 每次到站时重新读取全局云台参数：遥控器在巡航途中切换
                                    // “使用全局云台角度”时无需重新开始任务即可生效
                                    nh_.param<bool>("/indooruav_waypoint/waypoint_tracker/global_pitch_override",
                                                    global_pitch_override_, global_pitch_override_);
                                    nh_.param<double>("/indooruav_waypoint/waypoint_tracker/global_pitch_deg",
                                                      global_pitch_deg_, global_pitch_deg_);
                                    const bool valid = global_pitch_override_ || target.has_gimbal_pitch;
                                    const double pitch = global_pitch_override_ ? global_pitch_deg_ : target.gimbal_pitch;
                                    ROS_INFO("[WaypointTracker] stop action #%u: stop=%u index=%zu has_pitch=%u pitch=%.3f "
                                             "(global_override=%d)",
                                             static_cast<unsigned>(stop_action_sequence_),
                                             static_cast<unsigned>(target.stop_number), old_index,
                                             valid ? 1u : 0u, pitch,
                                             global_pitch_override_ ? 1 : 0);
                                    char request[128];
                                    std::snprintf(request, sizeof(request), "%u,%u,%zu,%u,%.3f",
                                                  stop_action_sequence_, static_cast<unsigned>(target.stop_number), old_index,
                                                  valid ? 1u : 0u, pitch);
                                    stop_action_request = request;
                                    ResetLimiters();
                                    RequestProtectedHoldLocked();
                                    publish_cmd = true;
                                    publish_desired_step = true;
                                } else {
                                    ROS_DEBUG("[WaypointTracker] Arrived at waypoint %zu/%zu (pass-through)",
                                              old_index, route.size() - 1);
                                    if (current_index_ >= route.size()) {
                                        EnterFinishedLocked();
                                        publish_cmd = true;
                                        publish_desired_step = false;
                                    } else {
                                        // 穿越点到达：保持 PHASE_MOVE，速度无缝衔接
                                        phase_ = Phase::PHASE_MOVE;
                                        double vx_body = 0.0;
                                        double vy_body = 0.0;
                                        TransformWorldFluVelocityToBodyFlu(
                                            vx_world, vy_world, current_yaw,
                                            &vx_body, &vy_body);
                                        out_cmd.linear.x = vx_body;
                                        out_cmd.linear.y = vy_body;
                                        out_cmd.linear.z = vz_world;
                                        out_cmd.angular.z = vyaw;
                                        publish_cmd = true;
                                        publish_desired_step = true;
                                    }
                                }
                            }
                        } else {
                            double vx_body = 0.0;
                            double vy_body = 0.0;
                            TransformWorldFluVelocityToBodyFlu(
                                vx_world, vy_world, current_yaw,
                                &vx_body, &vy_body);
                            out_cmd.linear.x = vx_body;
                            out_cmd.linear.y = vy_body;
                            out_cmd.linear.z = vz_world;
                            out_cmd.angular.z = vyaw;
                            publish_cmd = true;
                            publish_desired_step = true;
                        }
                    }
                }
            }
        }
        if (ProductionStage()) LimitDetourVelocity(&out_cmd);
        if (protected_step) publish_cmd = false;
    }  // unlock

    if (publish_zero_once) {
        PublishZeroVelocityCommand();
    } else if (publish_cmd) {
        velocity_command_publisher_.publish(out_cmd);
    }

    if (publish_desired_step) {
        PublishDesiredOdometryStep();
    }

    // 锁外发布 stop 到达编号（防止持锁调用 ROS publish）
    if (stop_arrived_number > 0) {
        std_msgs::UInt32 msg;
        msg.data = stop_arrived_number;
        stop_arrived_publisher_.publish(msg);
        ROS_INFO("[WaypointTracker] Published stop_arrived: %u", msg.data);
    }
    if (!stop_action_request.empty()) {
        std_msgs::String msg;
        msg.data = stop_action_request;
        stop_action_publisher_.publish(msg);
    }

    if (publish_cmd) {
        ROS_INFO_THROTTLE(
            1.0,
            "[WaypointTracker] cmd_vel body=[%.2f, %.2f, %.2f], yaw_rate=%.2f rad/s",
            out_cmd.linear.x, out_cmd.linear.y, out_cmd.linear.z,
            out_cmd.angular.z);
    }

    // 状态上报（内部限频 2Hz）：供遥控器/上层显示当前状态与航点索引
    PublishStatus();
}

void WaypointTracker::PublishStatus() {
    const ros::Time now = ros::Time::now();
    if (!last_status_publish_time_.isZero() &&
        (now - last_status_publish_time_).toSec() < 0.5) {
        return;
    }
    last_status_publish_time_ = now;

    const char* state_name = "UNKNOWN";
    std::size_t index = 0;
    std::size_t total = 0;
    std::size_t stop_total = 0;
    bool reverse = false;
    // Passive status; never calls ReturnService, changes path, or owns controls.
    return_budget::Observation budget;
    std::string budget_task = "-";
    std::uint64_t budget_run=0, budget_route=0, budget_seq=0;
    unsigned budget_flags=0;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        state_name = StateName();
        index = current_index_;
        // Preflight reads the loaded route before Start prepares a task route.
        const auto& route = state_ == State::IDLE ? waypoints_ : ActiveRoute();
        total = route.size();
        stop_total = std::count_if(route.begin(), route.end(), [](const Waypoint& point) {
            return point.stop;
        });
        reverse = reverse_;
        budget_seq=++return_budget_sequence_;
        const bool forward_scope=!task_id_.empty() && !reverse_ &&
            (state_==State::RUNNING || state_==State::PAUSED || state_==State::FINISHED);
        if (forward_scope) {
            budget_task=task_id_; budget_run=tracking_run_; budget_route=route_revision_;
            budget_flags=1u | ((state_==State::PAUSED || state_==State::FINISHED) ? 8u : 0u);
            // Bit 2 supplies display distances. Bit 4 independently preserves the
            // original pose and route checks for a one-click return request.
            budget=return_budget::stopDistances(route,current_index_);
            if (budget.valid) budget_flags|=2u;
            const auto steady_now=indooruav_avoidance::Clock::now();
            const auto& source=latest_odometry_.header;
            const double tolerance=std::hypot(config_.xy_arrival_tolerance_m, config_.z_arrival_tolerance_m);
            const bool fresh=has_odometry_ && memory_input_trusted_ &&
                memory_input_received_!=indooruav_avoidance::TimePoint{} &&
                steady_now>=memory_input_received_ &&
                std::chrono::duration<double>(steady_now-memory_input_received_).count()<=config_.odometry_timeout_s &&
                !source.stamp.isZero() && now>=source.stamp &&
                (now-source.stamp).toSec()<=config_.odometry_timeout_s &&
                !source.frame_id.empty() && !latest_odometry_.child_frame_id.empty();
            if (budget.valid && budget.total_m>0. && fresh && !detour_branch_ && !detour_return_ &&
                !detour_odometry_rejected_ && !protected_owned_ && !task_avoidance_.any()) {
                const auto& p=latest_odometry_.pose.pose.position;
                const auto pose=return_budget::observe(route,current_index_,p.x,p.y,p.z,tolerance);
                if (pose.valid && pose.progress_m>=1.) budget_flags|=4u;
            }
        }
        PublishCruiseStageLocked();
    }

    char buf[192];
    std::snprintf(buf, sizeof(buf),
                  "{\"state\":\"%s\",\"index\":%zu,\"total\":%zu,\"reverse\":%s,\"stop_total\":%zu}",
                  state_name, index, total, reverse ? "true" : "false", stop_total);

    std_msgs::String msg;
    msg.data = buf;
    status_publisher_.publish(msg);
    if (return_budget_publisher_) {
        // Both displayed legs use the same millimetre value.
        const auto total_mm=budget.valid ? static_cast<std::uint64_t>(std::ceil(budget.total_m*1000.)) : 0u;
        const auto done_mm=budget.valid ? static_cast<std::uint64_t>(std::ceil(budget.progress_m*1000.)) : 0u;
        const auto return_mm=done_mm;
        std_msgs::String report;
        report.data="1|"+budget_task+"|"+std::to_string(budget_run)+"|"+std::to_string(budget_route)+"|"+
                    std::to_string(budget_seq)+"|"+std::to_string(budget_flags)+"|"+
                    std::to_string(total_mm)+"|"+std::to_string(done_mm)+"|"+std::to_string(return_mm)+"|"+
                    std::to_string(ros::WallTime::now().toNSec()/1000000);
        return_budget_publisher_.publish(report);
    }
}

// 计算当前 tick 的期望世界系速度（执行限幅器 Update）
// 在 mutex_ 已锁定的前提下调用
//
// 两阶段流程：
//   PHASE_ROTATE：仅 yaw 用大 P 旋转到目标 yaw，xyz 速度恒为 0；
//                 |yaw_err| ≤ yaw_rotation_tolerance_rad 时切换到 PHASE_MOVE。
//                 切换时不重置 yaw 限幅器，让其残余角速度通过下一阶段的小 P 自然衰减。
//   PHASE_MOVE  ：xy/z 同时收敛到目标位置；yaw 用小 P 保持目标 yaw；
//                 到达判定基于 xy 与 z 容差（ignore_arrival_yaw=false 时还要求 yaw 容差）。
//                 到达后所有速度置零、所有限幅器 Reset、返回 arrived=true。
void WaypointTracker::ComputeDesiredWorldVelocities(const Waypoint& target, Phase& tracking_phase,
                                                    bool precise_arrival, bool check_return_corridor, double dt,
                                                    double current_yaw_rad,
                                                    double* vx_world,
                                                    double* vy_world,
                                                    double* vz_world,
                                                    double* vyaw,
                                                    bool* arrived) {
    *vx_world = 0.0;
    *vy_world = 0.0;
    *vz_world = 0.0;
    *vyaw = 0.0;
    *arrived = false;

    const auto& current_pos = latest_odometry_.pose.pose.position;

    // 返航时航点里记录的是"去程"朝向：翻转 180° 后机头才朝反方向的行进方向，
    // 否则会长距离倒着飞。reverse_flip_yaw=false 时保留原朝向（机头不变）。
    const double yaw_offset = (reverse_ && config_.reverse_flip_yaw) ? kPi : 0.0;
    const double target_yaw_rad = NormalizeAngleRad(target.yaw_rad + yaw_offset);

    const double yaw_err = NormalizeAngleRad(target_yaw_rad - current_yaw_rad);
    const double abs_yaw_err = std::fabs(yaw_err);

    if (tracking_phase == Phase::PHASE_WAIT_RETURN_CLEAR) {
        if (abs_yaw_err > config_.yaw_rotation_tolerance_rad) {
            tracking_phase = Phase::PHASE_ROTATE;
            PublishMemoryRouteLocked();
        } else {
            const auto now = ros::Time::now();
            if (return_clear_scan_.isZero() || return_clear_scan_ > now ||
                !std::isfinite(return_scan_max_age_s_) ||
                (now - return_clear_scan_).toSec() >= return_scan_max_age_s_) return;
            tracking_phase = Phase::PHASE_MOVE;
        }
    }

    // ---------------- 阶段 1：原地旋转 ----------------
    if (tracking_phase == Phase::PHASE_ROTATE) {
        if (abs_yaw_err <= config_.yaw_rotation_tolerance_rad) {
            if (check_return_corridor) {
                tracking_phase = Phase::PHASE_WAIT_RETURN_CLEAR;
                return_aligned_at_ = ros::Time::now();
                return_clear_scan_ = ros::Time();
                ResetLimiters();
                PublishMemoryRouteLocked();
                return;
            }
            tracking_phase = Phase::PHASE_MOVE;
        } else {
            // 仅旋转 yaw：xy 和 z 速度保持 0
            const double v_stop_yaw =
                std::sqrt(2.0 * config_.yaw_limits.a_max * abs_yaw_err);
            const double v_p_yaw = config_.kp_yaw_rotate * abs_yaw_err;
            const double yaw_speed_mag = std::min(
                {config_.yaw_speed_radps, v_stop_yaw, v_p_yaw});
            const double yaw_speed_target = SignOf(yaw_err) * yaw_speed_mag;

            *vyaw = yaw_limiter_.Update(yaw_speed_target, dt);
            // xy/z 限幅器不更新，保持上次 Reset 之后的 0 状态
            *vx_world = 0.0;
            *vy_world = 0.0;
            *vz_world = 0.0;
            return;
        }
    }

    // ---------------- 阶段 2：xy + z 移动，yaw 保持 ----------------
    const bool is_stop = target.stop || precise_arrival;

    // XY — 所有航点逻辑一致
    const double dx = target.x_m - current_pos.x;
    const double dy = target.y_m - current_pos.y;
    const double d_xy = std::sqrt(dx * dx + dy * dy);

    // 停留点：末端减速；穿越点：全程巡航速度
    const double v_stop_xy =
        std::sqrt(2.0 * config_.xy_limits.a_max * std::max(0.0, d_xy));
    const double v_p_xy = config_.kp_xy * d_xy;
    const double xy_speed_target_mag = is_stop
        ? std::min({config_.xy_speed_mps, v_stop_xy, v_p_xy})
        : config_.xy_speed_mps;

    double target_vx_world = 0.0;
    double target_vy_world = 0.0;
    if (d_xy > 1e-6) {
        const double inv_d = 1.0 / d_xy;
        target_vx_world = xy_speed_target_mag * dx * inv_d;
        target_vy_world = xy_speed_target_mag * dy * inv_d;
    }
    *vx_world = xy_vx_limiter_.Update(target_vx_world, dt);
    *vy_world = xy_vy_limiter_.Update(target_vy_world, dt);

    // Z — 停留点与 XY 同步，穿越点仅 P 控制趋势
    const double dz = target.z_m - current_pos.z;
    const double abs_dz = std::fabs(dz);

    double z_speed_target = 0.0;
    if (is_stop) {
        if (d_xy > 1e-6) {
            const double z_speed_synced = xy_speed_target_mag * (dz / d_xy);
            z_speed_target = std::max(-config_.z_speed_mps,
                                      std::min(z_speed_synced, config_.z_speed_mps));
        } else {
            const double v_p_z = config_.kp_z * abs_dz;
            const double z_speed_mag = std::min(config_.z_speed_mps, v_p_z);
            z_speed_target = SignOf(dz) * z_speed_mag;
        }
    } else {
        // 穿越点：独立 P 控制，不依赖 XY 进度
        const double v_p_z = config_.kp_z * abs_dz;
        const double z_speed_mag = std::min(config_.z_speed_mps, v_p_z);
        z_speed_target = SignOf(dz) * z_speed_mag;
    }
    *vz_world = z_limiter_.Update(z_speed_target, dt);

    // Yaw 保持：所有航点一致
    const double v_p_yaw_hold = config_.kp_yaw_hold * abs_yaw_err;
    const double yaw_hold_mag =
        std::min(config_.yaw_speed_radps, v_p_yaw_hold);
    const double yaw_hold_target = SignOf(yaw_err) * yaw_hold_mag;
    *vyaw = yaw_limiter_.Update(yaw_hold_target, dt);

    // 到达判定：停留点用严格容差，穿越点只看 XY 距离
    const double radius = is_stop ? config_.xy_arrival_tolerance_m
                                  : config_.xy_switch_radius_m;
    const bool xy_ok = (d_xy <= radius);
    const bool z_ok = is_stop ? (abs_dz <= config_.z_arrival_tolerance_m) : true;
    const bool yaw_ok = !is_stop || config_.ignore_arrival_yaw ||
                        (abs_yaw_err <= config_.yaw_arrival_tolerance_rad);
    if (xy_ok && z_ok && yaw_ok) {
        if (is_stop) {
            // 停留点：速度置零，限幅器 Reset
            xy_vx_limiter_.Reset();
            xy_vy_limiter_.Reset();
            z_limiter_.Reset();
            yaw_limiter_.Reset();
            *vx_world = 0.0;
            *vy_world = 0.0;
            *vz_world = 0.0;
            *vyaw = 0.0;
        }
        // 穿越点：保留本 tick 已算好的速度，限幅器状态原样带入下一个航点
        *arrived = true;
    }
}

// =============================================================================
// 发布
// =============================================================================

void WaypointTracker::PublishZeroVelocityCommand() {
    geometry_msgs::Twist zero;
    velocity_command_publisher_.publish(zero);
}

void WaypointTracker::PublishVelocityCommandWorldFlu(double vx_world,
                                                     double vy_world,
                                                     double vz_world,
                                                     double vyaw,
                                                     double current_yaw_rad) {
    double vx_body = 0.0;
    double vy_body = 0.0;
    TransformWorldFluVelocityToBodyFlu(vx_world, vy_world, current_yaw_rad,
                                       &vx_body, &vy_body);
    geometry_msgs::Twist cmd;
    cmd.linear.x = vx_body;
    cmd.linear.y = vy_body;
    cmd.linear.z = vz_world;
    cmd.angular.z = vyaw;
    velocity_command_publisher_.publish(cmd);
}

void WaypointTracker::PublishDesiredOdometryStep() {
    const auto& route = ActiveRoute();
    if (route.empty()) {
        return;
    }
    std::size_t idx = current_index_;
    if (idx >= route.size()) {
        idx = route.size() - 1;
    }
    const Waypoint& wp = route[idx];

    nav_msgs::Odometry msg;
    msg.header.stamp = ros::Time::now();
    msg.header.frame_id =
        latest_odometry_.header.frame_id.empty()
            ? "world"
            : latest_odometry_.header.frame_id;
    msg.child_frame_id = latest_odometry_.child_frame_id;
    msg.pose.pose.position.x = wp.x_m;
    msg.pose.pose.position.y = wp.y_m;
    msg.pose.pose.position.z = wp.z_m;

    // 从 yaw 构造仅含 yaw 的四元数
    const double half = wp.yaw_rad * 0.5;
    msg.pose.pose.orientation.x = 0.0;
    msg.pose.pose.orientation.y = 0.0;
    msg.pose.pose.orientation.z = std::sin(half);
    msg.pose.pose.orientation.w = std::cos(half);

    desired_odometry_publisher_.publish(msg);
}

// =============================================================================
// 数学工具（与 position_controller.hpp 保持一致）
// =============================================================================

double WaypointTracker::GetYawFromQuaternion(
    const geometry_msgs::Quaternion& q) {
    const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
    const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
    return std::atan2(siny_cosp, cosy_cosp);
}

double WaypointTracker::NormalizeAngleRad(double angle) {
    while (angle <= -kPi) {
        angle += 2.0 * kPi;
    }
    while (angle > kPi) {
        angle -= 2.0 * kPi;
    }
    return angle;
}

void WaypointTracker::TransformWorldFluVelocityToBodyFlu(double vx_world,
                                                          double vy_world,
                                                          double current_yaw_rad,
                                                          double* vx_body,
                                                          double* vy_body) {
    const double cy = std::cos(current_yaw_rad);
    const double sy = std::sin(current_yaw_rad);
    *vx_body = cy * vx_world + sy * vy_world;
    *vy_body = -sy * vx_world + cy * vy_world;
}

}  // namespace indooruav_waypoint
