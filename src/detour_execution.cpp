#include "indooruav_waypoint/waypoint_tracker.hpp"
#include "indooruav_waypoint/detour_evidence.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <diagnostic_msgs/KeyValue.h>
#include <indooruav_avoidance/RouteProgress.h>
#include <indooruav_avoidance/ascent_xy_correction.hpp>

namespace indooruav_waypoint {
namespace {
using Request = indooruav_avoidance::DetourRequest;
using Result = indooruav_avoidance::DetourResult;
// Fixed command cap for the isolated simulator run.
constexpr double kAscentCommandLimitMps = .30;
constexpr double kDepartureCorrectionMaxSpeedMps = .15;
constexpr unsigned kDetourOdometryStaleLimit = 5;
template<class Point> bool FinitePoint(const Point& p) {
    return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
}
double Distance(const geometry_msgs::Point& a, const geometry_msgs::Point& b) {
    return std::hypot(std::hypot(a.x-b.x,a.y-b.y),a.z-b.z);
}
// 待处理结果被新结果替换前的兼容判定，按动作语义分别判断。
// 只比较语义身份与时间戳顺序，不判新鲜度：新鲜度分别由接收侧 clock_wait_eligible
// 与执行侧 ApplyDetourResultLocked 各判一次，避免接收与执行两套矛盾规则。
enum class DetourDeferredUpdate { Ignore, Replace, Conflict };
DetourDeferredUpdate ClassifyDeferredUpdate(const Request& request,const Result& incoming,
                                            const Result& pending,const ros::Time& now,
                                            double clock_gap_s,bool ascent_shape_valid,
                                            bool lease_refresh_eligible) {
    const bool same_evidence=incoming.header.stamp==pending.header.stamp&&
        incoming.source_stamp==pending.source_stamp;
    if (same_evidence) {
        // 同一份证据：只有“内容完全一致且仅延长有效期”才算续期。同一份证据被改写
        // 或续期后越过来源时效，都必须保留冲突保护。
        const bool same_content=incoming.status==pending.status&&incoming.header==pending.header&&
            incoming.rejoin_offset==pending.rejoin_offset&&incoming.reason==pending.reason&&
            incoming.goals==pending.goals;
        if (same_content&&incoming.valid_until>pending.valid_until&&lease_refresh_eligible)
            return DetourDeferredUpdate::Replace;
        return DetourDeferredUpdate::Conflict;
    }
    // 发布时间更早：重放或乱序，既不覆盖也不判为冲突。
    if (incoming.header.stamp<pending.header.stamp) return DetourDeferredUpdate::Ignore;
    // 发布时间相同但来源时间不同：同一发布时刻给出不一致的证据，保留冲突保护。
    if (incoming.header.stamp==pending.header.stamp) return DetourDeferredUpdate::Conflict;
    // 来源时间没有随发布时间推进，顺序矛盾。
    if (incoming.source_stamp<=pending.source_stamp) return DetourDeferredUpdate::Conflict;
    // 时间戳超前超过容差属于时钟异常，不是正常更新。
    if (incoming.header.stamp.isZero()||(incoming.header.stamp-now).toSec()>clock_gap_s)
        return DetourDeferredUpdate::Conflict;
    if (incoming.status!=pending.status||incoming.header.frame_id!=pending.header.frame_id)
        return DetourDeferredUpdate::Conflict;
    switch (request.action) {
    case Request::VERIFY:
        // 水平验证的 CLEAR 只续期当前已绑定的水平路径，本身不携带几何。
        return incoming.goals.empty()&&pending.goals.empty()&&
            incoming.rejoin_offset==pending.rejoin_offset?
            DetourDeferredUpdate::Replace:DetourDeferredUpdate::Conflict;
    case Request::TRACK:
    case Request::PLAN:
        // 跟踪与规划的几何必须原样保持一致，任何变化都要重新核验。
        return incoming.goals==pending.goals&&incoming.rejoin_offset==pending.rejoin_offset&&
            incoming.reason==pending.reason?
            DetourDeferredUpdate::Replace:DetourDeferredUpdate::Conflict;
    case Request::ASCEND:
        if (incoming.status==Result::ASCENT_CLEAR)
            // 连续爬升的起升点与净空上限随实测推进而变，沿用原有的形态与上限校验。
            return ascent_shape_valid?DetourDeferredUpdate::Replace:DetourDeferredUpdate::Conflict;
        // 平飞交接的 PLAN_READY 几何必须一致。
        return incoming.goals==pending.goals&&incoming.rejoin_offset==pending.rejoin_offset&&
            incoming.reason==pending.reason?
            DetourDeferredUpdate::Replace:DetourDeferredUpdate::Conflict;
    default:
        // PREPARE 类只观测不授权运动，其余情况交回冲突保护。
        return DetourDeferredUpdate::Conflict;
    }
}
}
bool WaypointTracker::DetourRejections::Contains(const ros::Time& stamp) const {
    const auto range = std::lower_bound(ranges.begin(), ranges.end(), stamp,
        [](const Range& entry, const ros::Time& time) { return entry.last < time; });
    return range != ranges.end() && range->first <= stamp;
}

void WaypointTracker::DetourRejections::Expire(const ros::Time& time, double max_age) {
    const auto live = std::find_if(ranges.begin(), ranges.end(), [&](const Range& range) {
        return range.last >= time || (time.toNSec() - range.last.toNSec()) * 1e-9 <= max_age;
    });
    ranges.erase(ranges.begin(), live);
}

void WaypointTracker::DetourRejections::Remember(const ros::Time& stamp) {
    constexpr std::size_t kMaxRanges = 64;
    const auto position = std::lower_bound(ranges.begin(), ranges.end(), stamp,
        [](const Range& entry, const ros::Time& time) { return entry.last < time; });
    if (position != ranges.end() && position->first <= stamp) return;
    ranges.insert(position, {stamp, stamp});
    if (ranges.size() <= kMaxRanges) return;

    // Preserve all rejected stamps and cover only the smallest gap at capacity.
    auto closest = ranges.begin();
    auto smallest_gap = (closest + 1)->first.toNSec() - closest->last.toNSec();
    for (auto left = ranges.begin() + 1; left + 1 != ranges.end(); ++left) {
        const auto gap = (left + 1)->first.toNSec() - left->last.toNSec();
        if (gap < smallest_gap) {
            closest = left;
            smallest_gap = gap;
        }
    }
    closest->last = (closest + 1)->last;
    ranges.erase(closest + 1);
}

void WaypointTracker::SetupDetour() {
    nh_.param("/indooruav_waypoint/waypoint_tracker/forward_detour_enabled",detour_enabled_,false);
    nh_.param("/indooruav_waypoint/waypoint_tracker/detour_scan_ascent",detour_scan_ascent_enabled_,false);
    nh_.param("/forward_detour/sim_ascent_xy_correction",detour_ascent_xy_correction_enabled_,false);
    if (motion_output_) detour_enabled_=false; // The injected executor retains its own authority.
    if (!detour_enabled_) return;
    // 启动顺序保护：HTTP 巡检会并行拉起避障节点与 Tracker。Tracker 在构造阶段
    // 一次性读取避障模式与爬升制动预算参数，必须等避障节点完成参数加载后再读取，
    // 否则会读到默认的 off/-1，导致 detour_stages_ 全为 false、绕行永远不生效。
    const auto detour_params_ready = [&]() {
        return nh_.hasParam("/forward_obstacle_pause/forward_pause_modes/climb") &&
               nh_.hasParam("/forward_obstacle_pause/forward_pause_modes/roof_cruise") &&
               nh_.hasParam("/forward_detour/detour_ascent_braking_distance_m") &&
               nh_.hasParam("/forward_detour/risk_latency_s");
    };
    if (!detour_params_ready()) {
        ROS_WARN("[WaypointTracker] Detour parameters not loaded yet; waiting for avoidance node startup.");
        const ros::WallTime deadline = ros::WallTime::now() + ros::WallDuration(8.0);
        while (ros::ok() && !detour_params_ready() && ros::WallTime::now() < deadline)
            ros::WallDuration(0.05).sleep();
        if (!detour_params_ready())
            ROS_ERROR("[WaypointTracker] Detour parameters still unavailable after startup wait; detour remains disabled.");
        else
            ROS_INFO("[WaypointTracker] Detour parameters ready after startup wait.");
    }
    ROS_INFO_STREAM("detour_pause_on_stale_odometry="
                    << (config_.detour_pause_on_stale_odometry ? "true" : "false"));
    config_.publish_memory_route=true;
    nh_.param("/forward_obstacle_pause/map_frame",detour_map_frame_,std::string("map"));
    nh_.param("/forward_obstacle_pause/expected_route_reference_frame",detour_body_frame_,std::string(""));
    const char* stages[]={"climb","roof_cruise"};
    for (unsigned i=0;i<2;++i) detour_stages_[i]=nh_.param(
        std::string("/forward_obstacle_pause/forward_pause_modes/")+stages[i],std::string("off"))=="stage_avoidance";
    nh_.param("/forward_obstacle_pause/max_source_age_s",detour_source_age_,.5);
    nh_.param("/forward_obstacle_pause/risk_speed_bound_mps", detour_speed_bound_, -1.0);
    nh_.param("/forward_obstacle_pause/risk_latency_s", detour_response_s_, -1.0);
    nh_.param("/forward_obstacle_pause/risk_braking_distance_m", detour_braking_m_, -1.0);
    nh_.param("/forward_detour/detour_ascent_braking_distance_m",
              detour_ascent_stop_.braking_distance,-1.);
    nh_.param("/forward_detour/risk_latency_s",detour_ascent_stop_.response,-1.);
    double detector_speed=0;
    nh_.param("/forward_detour/risk_speed_bound_mps",detector_speed,-1.);
    // Isolated detour vertical braking bound. It is deliberately independent of
    // the normal climb speed so the ascent stop budget can be raised without
    // changing route climbing speed; the command cap below stays at 0.30 m/s.
    double ascent_braking_speed=0;
    nh_.param("/forward_detour/ascent_braking_speed_bound_mps",ascent_braking_speed,0.);
    const double braking_base=ascent_braking_speed>0?ascent_braking_speed:config_.z_speed_mps;
    detour_ascent_stop_.speed=detector_speed>0?std::min(braking_base,detector_speed):braking_base;
    detour_ascent_stop_.control_period=1/config_.control_rate_hz;
    detour_ascent_stop_.acceleration=config_.z_limits.a_max;
    const bool scan_ascent=detour_scan_ascent_enabled_&&detour_stages_[0];
    if (scan_ascent) {
        const auto tolerance=[&](const std::string& name,bool allow_zero) {
            const auto key="/forward_detour/"+name;
            double value=.10;
            if ((nh_.hasParam(key)&&!nh_.getParam(key,value))||!std::isfinite(value)||
                value<0||(!allow_zero&&value==0))
                throw std::runtime_error("invalid_"+name);
            return value;
        };
        detour_ascent_xy_tolerance_m_=tolerance("detour_ascent_xy_tolerance_m",false);
        detour_lift_drop_tolerance_m_=tolerance("detour_lift_drop_tolerance_m",true);
        ROS_INFO_STREAM("DETOUR_ASCENT_LIMITS xy_tolerance_m="<<detour_ascent_xy_tolerance_m_
            <<" lift_drop_tolerance_m="<<detour_lift_drop_tolerance_m_);
        nh_.param("/forward_detour/ascent_xy_pause_distance_m",detour_ascent_xy_pause_distance_m_,
            indooruav_avoidance::spatial::kDefaultAscentXYPauseDistanceM);
    }
    if (scan_ascent&&detour_ascent_xy_correction_enabled_) {
        if (!std::isfinite(config_.xy_arrival_tolerance_m)||config_.xy_arrival_tolerance_m<=0||
            !std::isfinite(detour_ascent_xy_pause_distance_m_)||
            detour_ascent_xy_pause_distance_m_<=config_.xy_arrival_tolerance_m)
            throw std::runtime_error("invalid_ascent_xy_pause_distance");
        if (!std::isfinite(config_.xy_speed_mps)||config_.xy_speed_mps<=0||
            !std::isfinite(detector_speed)||config_.xy_speed_mps>detector_speed)
            throw std::runtime_error("invalid_ascent_xy_correction_budget");
        ROS_INFO_STREAM("ASCENT_XY_CONFIG tracker speed_cap_mps="<<config_.xy_speed_mps
            <<" deadband_m="<<config_.xy_arrival_tolerance_m<<" pause_distance_m="<<detour_ascent_xy_pause_distance_m_);
    }
    if (scan_ascent) {
        const auto topic=nh_.param<std::string>(
            "/indooruav_waypoint/waypoint_tracker/ascend_mavros_odometry_topic",
            "/mavros/local_position/odom");
        detour_ascent_mavros_subscriber_=nh_.subscribe(topic,1,&WaypointTracker::OnAscentMavrosOdometry,this,
            ros::TransportHints().tcpNoDelay());
        ROS_INFO_STREAM("ASCENT_SPEED mavros_odometry_topic="<<detour_ascent_mavros_subscriber_.getTopic()
            <<" local_frame="<<detour_map_frame_<<" child_frame=base_link"
            <<" maximum_age_s="<<config_.odometry_timeout_s);
    }
    if (detour_scan_ascent_enabled_)
        ROS_INFO_STREAM("ASCENT_STOP tracker configured="<<detour_ascent_stop_.Valid()
            <<" speed_mps="<<detour_ascent_stop_.speed<<" command_cap_mps="<<kAscentCommandLimitMps<<" distance_m="<<detour_ascent_stop_.braking_distance
            <<" response_s="<<detour_ascent_stop_.response<<" period_s="<<detour_ascent_stop_.control_period
            <<" acceleration_mps2="<<detour_ascent_stop_.acceleration);
    // Detector may wait detour_plan_wait_s (2.5s) for fresh clearance evidence.
    detour_reply_timeout_=std::max(3.2,2.0*detour_source_age_);
    detour_request_publisher_=nh_.advertise<Request>("/indooruav/avoidance/detour/request",1,false);
    detour_status_publisher_=nh_.advertise<diagnostic_msgs::DiagnosticArray>(
        "/indooruav/avoidance/detour/tracker_status",1,true);
    if (detour_stages_[0]||detour_stages_[1]) detour_result_subscriber_=nh_.subscribe(
        "/indooruav/avoidance/detour/result",1,&WaypointTracker::DetourResult,this);
}
bool WaypointTracker::ProductionRoute() const {
    return detour_enabled_ && !motion_output_ && (detour_stages_[0]||detour_stages_[1]);
}
bool WaypointTracker::ProductionStage() const {
    const auto stage=static_cast<unsigned>(cruise_progress_.stage());
    return ProductionRoute() && !reverse_ && stage>=1 && stage<=2 && detour_stages_[stage-1];
}
void WaypointTracker::ResetDetour() {
    detour_pending_=detour_have_result_=detour_human_=detour_return_=false;
    detour_branch_=detour_rejoined_=detour_stopping_=detour_return_collecting_=false;
    detour_stop_samples_=0;detour_stop_stamp_=ros::Time();detour_source_high_=ros::Time();
    detour_evidence_lost_at_=ros::Time();
    detour_odometry_stale_ticks_=0;
    detour_request_={};detour_result_={};detour_lift_complete_=false;
    detour_departure_selected_=detour_departure_correcting_=detour_departure_settling_=false;
    deferred_detour_result_.reset();
    detour_goals_.clear();detour_trace_.clear();detour_goal_=0;
    detour_level_ascent_=false;
    detour_ascent_velocity_={};detour_ascent_future_velocity_={};
    detour_previous_ascent_cmd_=0;
}
void WaypointTracker::RequestDetour(std::uint8_t action, bool ascent_handoff) {
    PublishZeroVelocityCommand();
    ResetLimiters();last_control_time_=ros::Time();
    detour_have_result_=false;detour_pending_=true;
    detour_evidence_lost_at_=ros::Time();
    deferred_detour_result_.reset();
    const auto now=ros::Time::now();
    detour_started_=now;
    detour_stopping_=action==Request::PLAN||action==Request::VERIFY||action==Request::ASCEND;
    detour_stop_started_=now;detour_stop_stamp_=ros::Time();detour_stop_samples_=0;
    Request request;
    request.task_id=task_id_;request.run_revision=tracking_run_;
    request.route_revision=route_revision_;request.path_version=memory_path_version_;
    request.request_id=++detour_sequence_;request.segment_index=current_index_;
    request.stage=static_cast<std::uint8_t>(cruise_progress_.stage());
    request.action=action;request.retreat=detour_return_;request.not_before=now;
    request.arrival_z_tolerance=config_.z_arrival_tolerance_m;
    const auto& previous=detour_request_;
    const bool same_approach=detour_departure_selected_&&previous.action==Request::TRACK&&
        request.stage==1&&!request.retreat&&request.task_id==previous.task_id&&
        request.run_revision==previous.run_revision&&request.route_revision==previous.route_revision&&
        request.path_version==previous.path_version;
    const bool continuing_departure=same_approach&&action==Request::TRACK&&
        request.segment_index==previous.segment_index+1&&request.segment_index<=detour_departure_segment_;
    const bool reached_departure=same_approach&&action==Request::ASCEND&&
        request.segment_index==previous.segment_index&&request.segment_index==detour_departure_segment_;
    if (continuing_departure||reached_departure) request.rejoin_offset=detour_departure_segment_;
    if (continuing_departure) request.goals={detour_departure_goal_};
    detour_departure_selected_=continuing_departure;
    detour_departure_correcting_=detour_departure_settling_=false;
    if (action==Request::PLAN || (action==Request::ASCEND&&!detour_branch_)) {
        detour_lift_complete_=false;detour_level_ascent_=false;
        detour_original_index_=current_index_;
        detour_entry_=latest_odometry_.pose.pose.position;
        detour_cap_=staged_waypoints_.at(enter_source_index_).z_m;
        detour_roof_z_=detour_entry_.z;
    }
    detour_cap_=staged_waypoints_.at(enter_source_index_).z_m;
    request.ascent_cap=detour_cap_;
    if (detour_scan_ascent_enabled_ && request.stage==1 &&
        (action==Request::TRACK || action==Request::ASCEND))
        request.ascent_xy_tolerance=action==Request::ASCEND&&!detour_ascent_xy_correction_enabled_
            ? detour_ascent_xy_tolerance_m_ : config_.xy_arrival_tolerance_m;
    if (action==Request::ASCEND) {
        request.handoff=ascent_handoff;
        request.goals={detour_entry_};
        if (reached_departure) request.goals.push_back(detour_departure_goal_);
    }
    request.level_ascent=action==Request::VERIFY&&detour_level_ascent_&&!detour_return_;
    const auto& route=ActiveRoute();
    const auto boundary=request.stage==1?enter_source_index_:exit_source_index_;
    for (std::size_t i=current_index_;i<route.size()&&route[i].source_index<=boundary;++i) {
        geometry_msgs::Point p;p.x=route[i].x_m;p.y=route[i].y_m;p.z=route[i].z_m;
        request.candidates.push_back(p);
    }
    if (action==Request::VERIFY && !detour_return_collecting_) {
        // Stream a verified prefix of the physical trace. Long retreats keep every
        // recorded bend without exceeding the producer's bounded request size.
        const auto end = detour_return_
            ? std::min(detour_goals_.size(), detour_goal_ + std::size_t(32))
            : detour_goals_.size();
        request.goals.assign(detour_goals_.begin()+detour_goal_,detour_goals_.begin()+end);
        request.handoff=!detour_return_ && request.stage==2 && detour_goal_+1==detour_goals_.size();
        request.rejoin_offset=detour_return_ ? 0 : detour_rejoin_index_-current_index_;
    }
    detour_request_=request;
    PublishDetourRequest(now);
}
void WaypointTracker::PublishDetourRequest(const ros::Time& now) {
    if (!detour_pending_||detour_human_)return;
    if (detour_stopping_) {
        const bool ascent=!detour_return_ && (detour_request_.action==Request::ASCEND ||
                                             detour_request_.level_ascent ||
                                             detour_request_.action==Request::PLAN ||
                                             detour_request_.action==Request::VERIFY);
        if (ascent || (detour_return_ && detour_request_.action==Request::VERIFY)) {
            // Preparation keeps the scoped identity, but grants no motion proof.
            auto prepare=detour_request_;
            prepare.header.stamp=now;prepare.header.frame_id=latest_odometry_.header.frame_id;
            prepare.action=ascent ? Request::PREPARE_ASCENT : Request::PREPARE_RETREAT;
            if (ascent) {
                prepare.goals.clear();
                prepare.handoff=false;
                prepare.level_ascent=false;
            }
            detour_request_publisher_.publish(prepare);
        }
        return;
    }
    detour_request_.header.stamp=now;detour_request_.header.frame_id=latest_odometry_.header.frame_id;
    detour_request_publisher_.publish(detour_request_);
}
bool WaypointTracker::DetourStopMeasured(const ros::Time& now) {
    if (now<detour_stop_started_) return false;
    if ((now-detour_stop_started_).toSec()>5.0) {
        // Do not pause the mission when the measured stop criterion is not met
        // within the window (e.g. hover jitter above the speed threshold).
        // Continue with the current pose as the anchor after warning.
        ROS_WARN_STREAM("[WaypointTracker] Detour physical stop not confirmed within 5.0 s; continuing with current pose");
        return true;
    }
    const auto& sample=latest_odometry_;
    const auto stamp=sample.header.stamp;
    if (stamp.isZero() || stamp<=detour_stop_started_ || stamp==detour_stop_stamp_) return false;
    const char* stop_odometry_fault=nullptr;
    if (stamp>now) stop_odometry_fault="source_in_future";
    else if ((now-stamp).toSec()>config_.odometry_timeout_s) stop_odometry_fault="source_age";
    else if (!detour_stop_stamp_.isZero() && stamp<detour_stop_stamp_) stop_odometry_fault="source_rollback";
    if (stop_odometry_fault) {
        DetourHumanPause("detour_stop_odometry_invalid",stop_odometry_fault);return false;
    }
    // The physical Localizer publishes pose-only odometry. A default-zero
    // Twist therefore cannot by itself establish that the vehicle has stopped.
    const auto& pose = sample.pose.pose;
    const auto& q = pose.orientation;
    const double norm = std::hypot(std::hypot(q.x, q.y), std::hypot(q.z, q.w));
    if (!FinitePoint(pose.position) || !std::isfinite(norm) || std::abs(norm - 1.) > .01) {
        DetourHumanPause("detour_stop_pose_invalid",
            FinitePoint(pose.position) ? "invalid_orientation" : "nonfinite_position");return false;
    }
    if (detour_stop_stamp_.isZero()) {
        detour_stop_stamp_ = stamp;
        detour_stop_pose_ = pose;
        return false;
    }
    const double elapsed = (stamp - detour_stop_stamp_).toSec();
    if (elapsed < .02) return false;
    const auto& previous = detour_stop_pose_.orientation;
    const double previous_norm = std::hypot(std::hypot(previous.x, previous.y),
                                             std::hypot(previous.z, previous.w));
    const double cosine = std::abs(q.x * previous.x + q.y * previous.y +
                                   q.z * previous.z + q.w * previous.w) / (norm * previous_norm);
    const double position_speed = Distance(pose.position, detour_stop_pose_.position) / elapsed;
    const double rotation_speed = 2 * std::acos(std::min(1., cosine)) / elapsed;
    detour_stop_stamp_ = stamp;
    detour_stop_pose_ = pose;
    const auto& v=sample.twist.twist.linear;
    const auto& w=sample.twist.twist.angular;
    if (!FinitePoint(v)||!FinitePoint(w)) {DetourHumanPause("detour_stop_twist_invalid");return false;}
    const double speed = std::max(position_speed, std::hypot(std::hypot(v.x,v.y),v.z));
    const double angular = std::max(rotation_speed, std::hypot(std::hypot(w.x,w.y),w.z));
    if (speed>.20 || angular>.40 || elapsed>config_.odometry_timeout_s) {
        detour_stop_samples_=0;return false;
    }
    return ++detour_stop_samples_>=2;
}

void WaypointTracker::AwaitDetourStop(const ros::Time& now) {
    if (DetourStopMeasured(now)) CompleteDetourStop(now);
}

void WaypointTracker::CompleteDetourStop(const ros::Time& now) {
    const auto& pose=latest_odometry_.pose.pose;
    // The first accepted scan must be newer than the measured, post-zero stop.
    // Preparation sends no motion request. Only the measured stop binds
    // the stationary anchor and the new source-data barrier.
    if (detour_request_.action==Request::PLAN) {
        detour_entry_=pose.position;
        detour_roof_z_=detour_entry_.z;
    }
    if (detour_request_.action==Request::ASCEND) {
        if (!detour_branch_) {
            detour_entry_=pose.position;
            detour_trace_={detour_entry_};
            detour_request_.goals.front()=detour_entry_;
            detour_branch_=true;
        }
        detour_previous_ascent_cmd_=0;
    }
    if (detour_request_.action == Request::VERIFY && !detour_return_ && detour_lift_complete_) {
        // Only a measured stop can raise the altitude of the remaining ascent.
        // The new request must certify the resulting level or upward path.
        const double settled_z = std::max(detour_lift_z_, pose.position.z);
        if (!AscentRejoinHeightAllowed(settled_z)) {
            DetourHumanPause("detour_ascent_settled_height_incompatible");return;
        }
        detour_lift_z_ = settled_z;
        double minimum_z = settled_z;
        auto remaining = detour_goals_.begin() + detour_goal_;
        for (auto goal = remaining; goal != detour_goals_.end(); ++goal) {
            minimum_z = detour_level_ascent_ ? settled_z : std::max(minimum_z, goal->z);
            goal->z = minimum_z;
        }
        detour_request_.goals.assign(remaining, detour_goals_.end());
    }
    if (detour_return_collecting_) {
        // Include the exact stopped endpoint as well as every eligible paused
        // and braking sample. The reverse path is immutable after this barrier.
        const auto& position=pose.position;
        RecordDetourPosition(now, 1e-6);
        if (cruise_progress_.stage()==RouteStage::Ascent) {
            for (const auto& p:detour_trace_) if (p.z<position.z-1e-6) {
                DetourHumanPause("ascent_retreat_requires_descent");return;
            }
        }
        detour_goals_.assign(detour_trace_.rbegin(),detour_trace_.rend());
        detour_goal_=0;
        const auto end=std::min(detour_goals_.size(),std::size_t(32));
        detour_request_.goals.assign(detour_goals_.begin(),detour_goals_.begin()+end);
        detour_return_collecting_=false;
    }
    detour_stopping_=false;detour_request_.not_before=now;detour_started_=now;
    detour_have_result_=false;PublishDetourRequest(now);
}
void WaypointTracker::PublishDetourStatus(const char* reason) {
    if (!detour_enabled_) return;
    diagnostic_msgs::DiagnosticArray m;m.header.stamp=ros::Time::now();
    diagnostic_msgs::DiagnosticStatus status;status.name="indooruav_avoidance/detour_tracker";
    status.level=detour_human_?diagnostic_msgs::DiagnosticStatus::WARN:diagnostic_msgs::DiagnosticStatus::OK;
    status.message=reason;
    const auto add=[&](const char* key,const std::string& value){
        diagnostic_msgs::KeyValue kv;kv.key=key;kv.value=value;status.values.push_back(kv);
    };
    add("task_id",task_id_);add("stage",RouteStageName(cruise_progress_.stage()));
    add("human_pause",detour_human_?"true":"false");add("return_recovery",detour_return_?"true":"false");
    m.status.push_back(status);detour_status_publisher_.publish(m);
}
void WaypointTracker::DetourHumanPause(const char* reason, const char* detail, const Result* incoming) {
    const bool first_running_pause=state_==State::RUNNING&&!detour_human_;
    const bool had_permit=detour_have_result_;
    const auto deferred_stamp=deferred_detour_result_ ? deferred_detour_result_->header.stamp : ros::Time{};
    detour_human_=true;detour_have_result_=false;resume_requested_=false;
    detour_departure_selected_=detour_departure_correcting_=detour_departure_settling_=false;
    deferred_detour_result_.reset();
    PublishZeroVelocityCommand();ResetLimiters();last_control_time_=ros::Time();
    PublishDetourStatus(reason);
    if (first_running_pause) { ui_obstacle_.scope(task_id_); ui_obstacle_.failed(reason,ros::WallTime::now().toNSec()/1000000); }
    if (!first_running_pause) return;

    const auto now=ros::Time::now();
    const auto age=[&](const ros::Time& stamp) {
        if (stamp.isZero()) return -1.;
        return (static_cast<std::int64_t>(now.toNSec())-static_cast<std::int64_t>(stamp.toNSec()))*1e-9;
    };
    ROS_WARN_STREAM("[WaypointTracker] Detour pause requested reason="<<reason
        <<" detail="<<(detail ? detail : "-")
        <<" stage="<<RouteStageName(cruise_progress_.stage())<<" task_id="<<task_id_
        <<" index="<<current_index_<<" request_id="<<detour_request_.request_id
        <<" action="<<static_cast<unsigned>(detour_request_.action)
        <<" request_not_before="<<detour_request_.not_before
        <<" had_permit="<<had_permit<<" permit_source="<<detour_result_.source_stamp
        <<" permit_valid_until="<<detour_result_.valid_until<<" deferred_stamp="<<deferred_stamp
        <<" incoming_stamp="<<(incoming ? incoming->header.stamp : ros::Time{})
        <<" incoming_source="<<(incoming ? incoming->source_stamp : ros::Time{})
        <<" incoming_valid_until="<<(incoming ? incoming->valid_until : ros::Time{})
        <<" odom_source="<<latest_odometry_.header.stamp<<" odom_received="<<latest_odometry_stamp_
        <<" odom_source_age_s="<<age(latest_odometry_.header.stamp)
        <<" odom_receipt_age_s="<<age(latest_odometry_stamp_)
        <<" odom_frame="<<latest_odometry_.header.frame_id
        <<" odom_child_frame="<<latest_odometry_.child_frame_id);
}
void WaypointTracker::DetourResult(const ros::MessageEvent<Result const>& event) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!ProductionStage() || !detour_pending_ || detour_human_ || state_!=State::RUNNING) return;
    const auto response=event.getMessage();
    const auto& r=*response;const auto& q=detour_request_;
    const auto headers=event.getConnectionHeaderPtr();
    if (!headers || headers->find("callerid")==headers->end() || headers->at("callerid")!="/forward_detour") return;
    if (r.task_id!=q.task_id||r.run_revision!=q.run_revision||r.route_revision!=q.route_revision||
        r.path_version!=q.path_version||r.request_id!=q.request_id||r.segment_index!=q.segment_index||r.stage!=q.stage) return;
    // A matching capacity fault must stop even while PREPARE_ASCENT is braking.
    // It carries no motion lease and cannot extend or replace one.
    if (r.status==Result::INVALID&&r.reason=="detour_map_map_capacity_exceeded") {
        deferred_detour_result_.reset();
        DetourHumanPause(r.reason.c_str(),nullptr,&r);
        return;
    }
    if (detour_stopping_) return;
    const auto now=ros::Time::now();
    constexpr double kSimClockGapSeconds=.02;
    const bool clock_wait_eligible=ros::Time::isSimTime()&&!now.isZero()&&now>=detour_ros_time_high_&&
        !r.header.stamp.isZero()&&(r.header.stamp-now).toSec()<=kSimClockGapSeconds&&
        r.source_stamp>q.not_before&&r.source_stamp<=r.header.stamp&&
        r.valid_until>r.header.stamp&&r.valid_until>now&&
        (now-r.source_stamp).toSec()<=detour_source_age_&&
        (r.valid_until-r.source_stamp).toSec()<=detour_source_age_+.001;
    if (deferred_detour_result_) {
        const auto& pending=*deferred_detour_result_;
        if (r==pending) return;
        // 障碍与无效结果优先：立即撤销待处理许可，交回各动作原有的安全停止与
        // 状态转换逻辑处理，绝不等待。
        if (r.status==Result::BLOCKED||r.status==Result::INVALID) {
            deferred_detour_result_.reset();
            ApplyDetourResultLocked(r,now);return;
        }
        const bool ascent_shape_valid=q.action==Request::ASCEND&&AscentClearanceShapeIsValid(r);
        const auto verdict=ClassifyDeferredUpdate(q,r,pending,now,kSimClockGapSeconds,
            ascent_shape_valid,clock_wait_eligible);
        if (verdict==DetourDeferredUpdate::Conflict) {
            const auto age=[&](const ros::Time& t) {
                if (t.isZero()) return -1.;
                return (static_cast<std::int64_t>(now.toNSec())-
                        static_cast<std::int64_t>(t.toNSec()))*1e-9;
            };
            ROS_WARN_STREAM("DETOUR_RESULT_CONFLICT now="<<now<<" request_id="<<q.request_id
                <<" action="<<static_cast<unsigned>(q.action)
                <<" pending_status="<<static_cast<unsigned>(pending.status)
                <<" pending_stamp="<<pending.header.stamp<<" pending_source="<<pending.source_stamp
                <<" pending_valid_until="<<pending.valid_until
                <<" pending_goals="<<pending.goals.size()<<" pending_rejoin="<<pending.rejoin_offset
                <<" pending_reason="<<pending.reason
                <<" incoming_status="<<static_cast<unsigned>(r.status)
                <<" incoming_stamp="<<r.header.stamp<<" incoming_source="<<r.source_stamp
                <<" incoming_valid_until="<<r.valid_until
                <<" incoming_goals="<<r.goals.size()<<" incoming_rejoin="<<r.rejoin_offset
                <<" incoming_reason="<<r.reason
                <<" pending_age_s="<<age(pending.source_stamp)
                <<" incoming_age_s="<<age(r.source_stamp)
                <<" goals_equal="<<(r.goals==pending.goals)
                <<" reason_equal="<<(r.reason==pending.reason)
                <<" stamp_order="<<(r.header.stamp>pending.header.stamp?"newer":"not_newer")
                <<" wait_remaining_s="<<(deferred_detour_deadline_-ros::SteadyTime::now()).toSec()
                <<" ascent_shape_valid="<<ascent_shape_valid);
            DetourHumanPause("conflicting_result_while_waiting_for_sim_clock");return;
        }
        // 重复、重放、乱序：不覆盖、不延长、也不判为冲突。
        if (verdict==DetourDeferredUpdate::Ignore) return;
        // 新结果仍在未来且已经越过首次挂起时的稳态截止：不得借更新延长等待。
        if (r.header.stamp>now&&ros::SteadyTime::now()>=deferred_detour_deadline_) {
            DetourHumanPause("sim_clock_catchup_timeout");return;
        }
        // 语义兼容且顺序前进，仍要求新结果自身可用：已过期的结果不得覆盖待处理结果。
        if (r.valid_until<=now) return;
        deferred_detour_result_=response;
        ROS_INFO_STREAM_THROTTLE(.5,"DETOUR_RESULT_DEFERRED_UPDATED request_id="<<q.request_id
            <<" action="<<static_cast<unsigned>(q.action)<<" incoming_stamp="<<r.header.stamp
            <<" incoming_source="<<r.source_stamp<<" incoming_valid_until="<<r.valid_until
            <<" wait_remaining_s="<<(deferred_detour_deadline_-ros::SteadyTime::now()).toSec());
        // 新结果自身已到期：立刻按正常通道消费；仍在未来则继续占用同一等待槽，
        // 截止时间保持首次挂起时的值，不随更新延长。
        if (now>=r.header.stamp) {
            auto ready=deferred_detour_result_;
            deferred_detour_result_.reset();
            ApplyDetourResultLocked(*ready,now);
        }
        return;
    }
    if (clock_wait_eligible&&r.header.stamp>now) {
        // ROS time reaches the timestamp before the result can authorize motion.
        deferred_detour_result_=response;
        deferred_detour_deadline_=ros::SteadyTime::now()+ros::WallDuration(config_.odometry_timeout_s);
        PublishZeroVelocityCommand();
        ResetLimiters();
        ROS_DEBUG_STREAM("Deferred detour result until /clock reaches " << r.header.stamp
                         << " (receiver clock " << now << ")");
        return;
    }
    ApplyDetourResultLocked(r,now);
}

bool WaypointTracker::AscentClearanceShapeIsValid(const Result& r) const {
    const bool correcting=detour_ascent_xy_correction_enabled_&&r.goals.size()==3;
    return (r.goals.size()==2||correcting)&&FinitePoint(r.goals.front())&&FinitePoint(r.goals.back())&&
        r.goals.front().x==r.goals.back().x&&r.goals.front().y==r.goals.back().y&&
        r.goals.back().z>=r.goals.front().z&&r.goals.back().z<=detour_cap_+1e-6&&
        (!correcting||(FinitePoint(r.goals[1])&&
            std::hypot(r.goals[1].x-detour_entry_.x,r.goals[1].y-detour_entry_.y)<=1e-6&&
            std::abs(r.goals[1].z-r.goals.front().z)<=1e-6));
}

void WaypointTracker::ApplyDetourResultLocked(const Result& r, const ros::Time& now) {
    const auto& q=detour_request_;
    // Match the detector's measured-stop barrier for ascent and level handoff.
    const bool after_stop=q.action==Request::ASCEND||q.level_ascent;
    if (r.header.stamp.isZero()||r.header.stamp>now||
        (after_stop ? r.source_stamp<=q.not_before : r.source_stamp+ros::Duration(.12)<q.not_before)||
        r.source_stamp>r.header.stamp||r.valid_until<=now||
        (now-r.source_stamp).toSec()>detour_source_age_ ||
        (now-r.header.stamp).toSec()>detour_source_age_ ||
        (r.valid_until-r.source_stamp).toSec()>detour_source_age_+.001) {
        DetourHumanPause("invalid_detour_freshness",nullptr,&r);return;
    }
    if (r.status==Result::INVALID || (q.action!=Request::TRACK && r.status==Result::BLOCKED)) {
        DetourHumanPause(r.reason.c_str(),nullptr,&r);return;
    }
    if (q.action==Request::TRACK && r.status==Result::BLOCKED) {
        ui_obstacle_.scope(task_id_);
        if (r.reason=="original_route_obstacle") ui_obstacle_.blocked();
        if (detour_departure_selected_||r.reason=="ascent_departure_unavailable") {
            DetourHumanPause(r.reason.c_str());return;
        }
        const bool continuous=detour_scan_ascent_enabled_&&q.stage==1;
        RequestDetour(continuous ? Request::ASCEND : Request::PLAN);return;
    }
    if (q.action==Request::ASCEND) {
        if (detour_have_result_&&r.source_stamp<=detour_result_.source_stamp) return;
        if (r.status==Result::ASCENT_CLEAR) {
            if (!AscentClearanceShapeIsValid(r)) {
                DetourHumanPause("invalid_vertical_clearance");return;
            }
            detour_request_.handoff=false;
            detour_result_=r;detour_have_result_=true;resume_requested_=false;
            return;
        }
        if (r.status!=Result::PLAN_READY) return;
        if (r.rejoin_offset>=q.candidates.size()||r.goals.empty()||r.goals.size()>98) {
            DetourHumanPause("invalid_ascent_crossing");return;
        }
        const auto& join=q.candidates[r.rejoin_offset];
        const double level=r.goals.front().z;
        const auto& current=latest_odometry_.pose.pose.position;
        if (!std::isfinite(level)||level>detour_cap_||level>join.z+config_.z_arrival_tolerance_m||
            std::hypot(r.goals.back().x-join.x,r.goals.back().y-join.y)>config_.xy_arrival_tolerance_m||
            std::any_of(r.goals.begin(),r.goals.end(),[&](const geometry_msgs::Point& p) {
                return !FinitePoint(p)||std::abs(p.z-level)>1e-6;
            })) {
            DetourHumanPause("invalid_ascent_crossing");return;
        }
        if (!q.handoff) {RequestDetour(Request::ASCEND,true);return;}
        if (std::abs(level-current.z)>config_.z_arrival_tolerance_m) {
            DetourHumanPause("ascent_crossing_pose_changed");return;
        }
        detour_rejoin_index_=current_index_+r.rejoin_offset;
        detour_goals_=r.goals;detour_goal_=0;detour_level_ascent_=true;
        detour_lift_complete_=true;detour_lift_z_=current.z;
        detour_yaw_=GetYawFromQuaternion(latest_odometry_.pose.pose.orientation);
        RequestDetour(Request::VERIFY);return;
    }
    if (q.action==Request::PLAN) {
        if (r.status!=Result::PLAN_READY) return;
        if (r.rejoin_offset>=q.candidates.size()||r.goals.empty()||r.goals.size()>98) {
            DetourHumanPause("invalid_detour_plan");return;
        }
        if (q.stage==1 && std::hypot(r.goals.front().x-detour_entry_.x,
                                    r.goals.front().y-detour_entry_.y)>0.10) {
            DetourHumanPause("invalid_detour_lift_geometry");return;
        }
        const double roof_plane = r.goals.front().z;
        if (q.stage == 2 && (!std::isfinite(roof_plane) ||
            std::abs(roof_plane - detour_roof_z_) > config_.z_arrival_tolerance_m)) {
            DetourHumanPause("invalid_detour_roof_plane");return;
        }
        double previous=detour_entry_.z;
        for (const auto& p:r.goals) {
            // Allow small height fluctuation between the measured stop pose
            // and the scan pose the planner used for the first goal.
            constexpr double kDetourGeometryZToleranceM = 0.05;
            if (!FinitePoint(p)||(q.stage==1 && (p.z<previous-kDetourGeometryZToleranceM ||
                                                 p.z>detour_cap_)) ||
                (q.stage==2 && std::abs(p.z-roof_plane)>1e-6)) {
                DetourHumanPause("invalid_detour_geometry");return;
            }
            previous=p.z;
        }
        const auto& goal=r.goals.back();const auto& target=q.candidates[r.rejoin_offset];
        if (std::hypot(goal.x-target.x,goal.y-target.y)>config_.xy_arrival_tolerance_m ||
            (q.stage==1 && target.z+config_.z_arrival_tolerance_m<goal.z)) {
            DetourHumanPause("invalid_detour_rejoin");return;
        }
        detour_branch_=true;detour_rejoined_=false;detour_rejoin_index_=current_index_+r.rejoin_offset;
        detour_goals_=r.goals;detour_goal_=0;detour_trace_={detour_entry_};
        detour_lift_complete_=false;detour_lift_z_=r.goals.front().z;
        detour_phase_=Phase::PHASE_ROTATE;
        detour_yaw_=GetYawFromQuaternion(latest_odometry_.pose.pose.orientation);
        // A PLAN is permission to bind geometry only. Verify fresh evidence from the stopped pose.
        RequestDetour(Request::VERIFY);return;
    }
    if (r.status!=Result::CLEAR) return;
    if (q.action==Request::TRACK&&q.stage==1&&detour_scan_ascent_enabled_) {
        if (detour_have_result_&&(r.source_stamp<detour_result_.source_stamp||
            (r.source_stamp==detour_result_.source_stamp&&r.header.stamp<detour_result_.header.stamp))) return;
        if (r.reason=="ascent_departure_approach") {
            if (r.header.frame_id!=q.header.frame_id||r.goals.size()!=1||
                !DetourDepartureOnRoute(r.rejoin_offset,r.goals.front())||
                (detour_departure_selected_&&(r.rejoin_offset!=detour_departure_segment_||
                    r.goals.front()!=detour_departure_goal_))) {
                DetourHumanPause("invalid_ascent_departure_approach");return;
            }
            detour_departure_selected_=true;
            detour_departure_segment_=r.rejoin_offset;
            detour_departure_goal_=r.goals.front();
            detour_request_.goals=r.goals;
            detour_request_.rejoin_offset=r.rejoin_offset;
        } else {
            detour_departure_selected_=detour_departure_correcting_=detour_departure_settling_=false;
            detour_request_.goals.clear();
            detour_request_.rejoin_offset=0;
        }
    }
    detour_result_=r;detour_have_result_=true;
    resume_requested_=false;
}
bool WaypointTracker::DetourDepartureOnRoute(std::size_t segment, const geometry_msgs::Point& goal) const {
    const auto& route=ActiveRoute();
    if (!FinitePoint(goal)||segment<current_index_||segment>=route.size()||
        route[segment].source_index>enter_source_index_||(segment==0&&memory_path_.poses.empty())) return false;
    const auto point=[](const Waypoint& w) {
        geometry_msgs::Point p;p.x=w.x_m;p.y=w.y_m;p.z=w.z_m;return p;
    };
    const auto start=segment==0?memory_path_.poses.front().pose.position:point(route[segment-1]);
    const auto end=point(route[segment]);
    const double dx=end.x-start.x,dy=end.y-start.y,dz=end.z-start.z;
    const double length2=dx*dx+dy*dy+dz*dz;
    if (length2<1e-12) return false;
    const double fraction=((goal.x-start.x)*dx+(goal.y-start.y)*dy+(goal.z-start.z)*dz)/length2;
    return fraction>0&&fraction<1&&std::hypot(std::hypot(goal.x-start.x-fraction*dx,
        goal.y-start.y-fraction*dy),goal.z-start.z-fraction*dz)<=1e-6;
}

void WaypointTracker::RecordDetourPosition(const ros::Time& now, double minimum_distance) {
    if (!DetourOdometryIsValid(now)) return;
    const auto& p = latest_odometry_.pose.pose.position;
    if (detour_trace_.empty() || Distance(p, detour_trace_.back()) > minimum_distance)
        detour_trace_.push_back(p);
}
bool WaypointTracker::DetourReturn() {
    if (state_!=State::PAUSED) return detour_return_ && state_==State::RUNNING;
    const auto now = ros::Time::now();
    if (!ValidateDetourOdometry(now)) return false;
    if (!detour_return_) {
        RecordDetourPosition(now);
        if (cruise_progress_.stage()==RouteStage::Ascent) {
            const auto z=latest_odometry_.pose.pose.position.z;
            for (const auto& p:detour_trace_) if (p.z<z-1e-6) {
                DetourHumanPause("ascent_retreat_requires_descent");return false;
            }
        }
        detour_return_=true;detour_return_collecting_=true;
    }
    detour_human_=false;
    EnterRunningLocked();resume_requested_=true;
    RequestDetour(Request::VERIFY);PublishCruiseStageLocked();
    PublishDetourStatus("retreat_verification");return true;
}
void WaypointTracker::FinishDetourReturn() {
    current_index_=detour_original_index_;
    detour_return_=false;detour_branch_=false;detour_level_ascent_=false;
    detour_pending_=detour_have_result_=false;
    PublishZeroVelocityCommand();PublishDetourStatus("retreat_rejoined");
    EnterReturningLocked();PublishCruiseStageLocked();
}
bool WaypointTracker::AscentRejoinHeightAllowed(double height) const {
    const auto& route = ActiveRoute();
    return height <= detour_cap_ && detour_rejoin_index_ < route.size() &&
        height - route[detour_rejoin_index_].z_m <= config_.z_arrival_tolerance_m;
}

void WaypointTracker::ClampProductionAscent(geometry_msgs::Twist* command) {
    const double cap=staged_waypoints_.at(enter_source_index_).z_m;
    const double headroom=std::max(0.0,cap-latest_odometry_.pose.pose.position.z);
    if (!std::isfinite(detour_response_s_) || detour_response_s_ <= 0 ||
        !std::isfinite(detour_braking_m_) || detour_braking_m_ <= 0 ||
        !std::isfinite(detour_speed_bound_) || detour_speed_bound_ <= 0 ||
        !std::isfinite(config_.z_limits.a_max) || config_.z_limits.a_max <= 0 ||
        !std::isfinite(config_.control_rate_hz) || config_.control_rate_hz <= 0) {
        *command = {};
        return;
    }
    const double deceleration = std::min(config_.z_limits.a_max,
        detour_speed_bound_ * detour_speed_bound_ / (2 * detour_braking_m_));
    const double response = detour_response_s_ + 1 / config_.control_rate_hz;
    // Solve the upward stopping envelope v * response + v^2 / (2a) <= headroom.
    const double allowed = 2 * headroom / (response + std::sqrt(response * response + 2 * headroom / deceleration));
    // 只限制向上的速度以防超过爬升上限；向下的正常下降（例如到低于起飞高度的
    // 停点）必须保留，否则会在停点上方悬停且永远无法满足到达的 Z 容差。
    command->linear.z = std::min(command->linear.z, allowed);
}

void WaypointTracker::LimitDetourVelocity(geometry_msgs::Twist* command) {
    if (!std::isfinite(detour_speed_bound_) || detour_speed_bound_ <= 0 ||
        !FinitePoint(command->linear) || !std::isfinite(command->angular.z)) {
        *command = {};
        return;
    }
    if (cruise_progress_.stage() == RouteStage::Ascent) ClampProductionAscent(command);
    auto& v = command->linear;
    const double speed = std::hypot(std::hypot(v.x, v.y), v.z);
    if (speed > detour_speed_bound_) {
        const double scale = detour_speed_bound_ / speed;
        v.x *= scale;
        v.y *= scale;
        v.z *= scale;
    }
}

WaypointTracker::DetourOdometryCheck WaypointTracker::ClassifyDetourOdometry(
    const nav_msgs::Odometry& sample, const ros::Time& received, const ros::Time& now) const {
    const auto stamp=sample.header.stamp;
    const auto& q=sample.pose.pose.orientation;
    const double norm=std::hypot(std::hypot(q.x,q.y),std::hypot(q.z,q.w));
    using Health=DetourOdometryHealth;
    if (stamp.isZero()) return {Health::Invalid,"zero_source_stamp"};
    if (now<detour_ros_time_high_) return {Health::Invalid,"ros_clock_rollback"};
    if (now<received) return {Health::Invalid,"receipt_in_future"};
    if (stamp>received) return {Health::Invalid,"source_newer_than_receipt"};
    if (!detour_source_high_.isZero() && stamp<detour_source_high_)
        return {Health::Invalid,"source_rollback"};
    if (detour_map_frame_.empty() || detour_body_frame_.empty())
        return {Health::Invalid,"missing_expected_frames"};
    if (sample.header.frame_id!=detour_map_frame_) return {Health::Invalid,"parent_frame_mismatch"};
    if (sample.child_frame_id!=detour_body_frame_) return {Health::Invalid,"child_frame_mismatch"};
    if (!FinitePoint(sample.pose.pose.position)) return {Health::Invalid,"nonfinite_position"};
    if (!std::isfinite(norm) || std::abs(norm-1.)>.01) return {Health::Invalid,"invalid_orientation"};
    const auto source_timeout=std::min(kDetourOdometryTimeoutSeconds,detour_source_age_);
    const bool source_stale=now.toNSec()-stamp.toNSec()>source_timeout*1e9;
    const bool receipt_stale=now.toNSec()-received.toNSec()>kDetourOdometryTimeoutSeconds*1e9;
    if (source_stale && receipt_stale) return {Health::Stale,"source_and_receipt_age"};
    if (source_stale) return {Health::Stale,"source_age"};
    if (receipt_stale) return {Health::Stale,"receipt_age"};
    return {Health::Fresh,nullptr};
}

bool WaypointTracker::DetourOdometryIsValid(const ros::Time& now) const {
    return has_odometry_ && !detour_odometry_rejected_ &&
        ClassifyDetourOdometry(latest_odometry_,latest_odometry_stamp_,now).health==DetourOdometryHealth::Fresh;
}

bool WaypointTracker::ValidateDetourOdometry(const ros::Time& now, bool control_tick) {
    if (now < detour_ros_time_high_) {
        detour_odometry_rejected_ = true;
        DetourHumanPause("detour_odometry_clock_rollback");return false;
    }
    detour_ros_time_high_ = now;
    auto odometry=DetourOdometryCheck{DetourOdometryHealth::Invalid,"missing_odometry"};
    if (detour_odometry_rejected_) odometry.detail="rejected_source_stamp";
    else if (has_odometry_) odometry=ClassifyDetourOdometry(latest_odometry_,latest_odometry_stamp_,now);
    if (odometry.health==DetourOdometryHealth::Fresh) {
        detour_odometry_stale_ticks_=0;
        detour_source_high_=latest_odometry_.header.stamp;
        return true;
    }
    if (odometry.health==DetourOdometryHealth::Stale && control_tick && state_==State::RUNNING && !detour_human_) {
        if (!config_.detour_pause_on_stale_odometry ||
            ++detour_odometry_stale_ticks_<kDetourOdometryStaleLimit) return true;
        ROS_WARN("[WaypointTracker] Detour odometry stale for %u control ticks (source age %.3f s, receipt age %.3f s)",
                 detour_odometry_stale_ticks_,(now-latest_odometry_.header.stamp).toSec(),
                 (now-latest_odometry_stamp_).toSec());
    }
    DetourHumanPause(odometry.health==DetourOdometryHealth::Stale ?
        "detour_odometry_stale" : "detour_odometry_invalid",odometry.detail);
    return false;
}
void WaypointTracker::AcceptReadyAscentVelocity(const ros::Time& now) {
    if (!detour_ascent_future_velocity_.stamp.isZero()&&detour_ascent_future_velocity_.stamp<=now) {
        detour_ascent_velocity_=detour_ascent_future_velocity_;
        detour_ascent_future_velocity_={};
    }
}

void WaypointTracker::OnAscentMavrosOdometry(const nav_msgs::Odometry::ConstPtr& message) {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto now=ros::Time::now();
    AcceptReadyAscentVelocity(now);
    const auto stamp=message->header.stamp;
    const auto& linear=message->twist.twist.linear;
    const auto& q=message->pose.pose.orientation;
    const double norm=std::hypot(std::hypot(q.x,q.y),std::hypot(q.z,q.w));
    const auto latest=std::max(detour_ascent_velocity_.stamp,detour_ascent_future_velocity_.stamp);
    const bool future=stamp>now;
    const auto invalidate=[&]() {
        detour_ascent_velocity_={};detour_ascent_future_velocity_={};
        if (ProductionStage()&&state_==State::RUNNING&&detour_pending_&&!detour_stopping_&&
            detour_have_result_&&!detour_human_&&detour_request_.action==Request::ASCEND)
            DetourHumanPause("ascent_mavros_velocity_invalid");
    };
    // SITL can deliver an FCU timestamp up to one /clock step early.
    // Keep the last qualified speed until the pending sample is current.
    constexpr double kSimClockLeadSeconds=.02;
    if (now.isZero()||stamp.isZero()||stamp<latest||
        message->header.frame_id!=detour_map_frame_||message->child_frame_id!="base_link"||
        !FinitePoint(linear)||!std::isfinite(norm)||std::abs(norm-1.)>.01||
        (future ? !ros::Time::isSimTime()||(stamp-now).toSec()>kSimClockLeadSeconds
                : (now-stamp).toSec()>config_.odometry_timeout_s)) {
        invalidate();return;
    }
    // MAVROS Odometry reports body FLU velocity. Its pose quaternion
    // maps body FLU into the local ENU frame, whose Z is up.
    const double scale=2/(norm*norm);
    const double upward=scale*((q.x*q.z-q.w*q.y)*linear.x+(q.y*q.z+q.w*q.x)*linear.y)+
        (1-scale*(q.x*q.x+q.y*q.y))*linear.z;
    if (!std::isfinite(upward)) {invalidate();return;}
    if (stamp==latest) {
        const auto& previous=future?detour_ascent_future_velocity_:detour_ascent_velocity_;
        if (upward!=previous.upward) invalidate();
        return;
    }
    auto& destination=future?detour_ascent_future_velocity_:detour_ascent_velocity_;
    destination={stamp,upward};
}

void WaypointTracker::ControlContinuousAscent(const ros::Time& now, geometry_msgs::Twist* command) {
    *command={};
    const auto& pose=latest_odometry_.pose.pose.position;
    const auto stamp=latest_odometry_.header.stamp;
    const auto& scan=detour_result_.goals.front();
    const double dx=detour_entry_.x-pose.x,dy=detour_entry_.y-pose.y;
    const double error=std::hypot(dx,dy);
    if (!detour_ascent_xy_correction_enabled_&&error>detour_request_.ascent_xy_tolerance) {
        DetourHumanPause("ascent_vertical_pose_invalid");return;
    }
    AcceptReadyAscentVelocity(now);
    const auto& measured=detour_ascent_velocity_;
    if (measured.stamp.isZero()||measured.stamp>now) {
        DetourHumanPause("ascent_mavros_velocity_unavailable");return;
    }
    const double velocity_age=(now-measured.stamp).toSec();
    if (velocity_age>config_.odometry_timeout_s) {
        DetourHumanPause("ascent_mavros_velocity_stale");return;
    }
    const double speed=std::max(measured.upward,detour_previous_ascent_cmd_);
    const auto& budget=detour_ascent_stop_;
    if (!budget.Valid()||!std::isfinite(speed)||speed>budget.speed) {
        DetourHumanPause("ascent_stopping_bound_invalid");return;
    }
    const double ceiling=std::min(detour_cap_,detour_result_.goals.back().z);
    const double room=ceiling-pose.z-1e-3;
    const double age=std::max((now-stamp).toSec(),velocity_age);
    if (room < -1e-3) {
        DetourHumanPause("ascent_vertical_stopping_space_lost");return;
    }
    using namespace indooruav_avoidance::spatial;
    const bool correcting=detour_ascent_xy_correction_enabled_&&detour_result_.goals.size()==3;
    const bool hold_z=correcting&&detour_result_.reason==kAscentXYHoldZReason;
    if (room<=0 || (!hold_z&&pose.z<scan.z-1e-6)) {
        detour_previous_ascent_cmd_=0;
        if (room<=0 && ceiling<detour_cap_-.002) DetourHumanPause("ascent_clearance_boundary_reached");
        return;
    }
    if (hold_z) {
        z_limiter_.Reset();
        detour_previous_ascent_cmd_=0;
        last_control_time_=now;
        // The horizontal-only grant is local to the certified height. Wait
        // for measured vertical speed to settle before moving XY.
        if (std::abs(measured.upward)>kAscentXYHoldZSpeedMps||
            std::abs(pose.z-scan.z)>kAscentXYCorrectionPoseSlackM) return;
    } else {
        const double target=std::min(kAscentCommandLimitMps,budget.SpeedForDistance(room,age));
        double dt=last_control_time_.isZero()?0.0:(now-last_control_time_).toSec();
        if (dt<0||dt>kMaxStepDtSeconds) {dt=0;ResetLimiters();}
        last_control_time_=now;
        command->linear.z=std::max(0.,std::min(target,z_limiter_.Update(target,dt)));
        detour_previous_ascent_cmd_=command->linear.z;
    }
    if (correcting&&error>config_.xy_arrival_tolerance_m&&
        std::hypot(pose.x-scan.x,pose.y-scan.y)<=kAscentXYCorrectionPoseSlackM) {
        const double correction_speed=std::min(config_.xy_speed_mps,
            kAscentXYCorrectionGain*(error-config_.xy_arrival_tolerance_m));
        const double yaw=GetYawFromQuaternion(latest_odometry_.pose.pose.orientation);
        TransformWorldFluVelocityToBodyFlu(correction_speed*dx/error,correction_speed*dy/error,yaw,
            &command->linear.x,&command->linear.y);
    }
}

bool WaypointTracker::DetourControl(const ros::Time& now,geometry_msgs::Twist* command) {
    const bool in_detour_stage=ProductionStage();
    if (!in_detour_stage || state_!=State::RUNNING) detour_odometry_stale_ticks_=0;
    if (!in_detour_stage || (state_!=State::RUNNING && state_!=State::PAUSED)) return false;
    if (!ValidateDetourOdometry(now,true)) return true;
    if (detour_branch_ && (!detour_return_ || detour_return_collecting_)) RecordDetourPosition(now);
    if (state_==State::PAUSED) return false;
    if (detour_human_) {PublishDetourStatus("awaiting_operator");return true;}
    if (cruise_progress_.stage()==RouteStage::Ascent &&
        latest_odometry_.pose.pose.position.z>staged_waypoints_.at(enter_source_index_).z_m+
            detour_lift_drop_tolerance_m_) {
        DetourHumanPause("ascent_cap_exceeded");return true;
    }
    if (!detour_pending_||detour_request_.segment_index!=current_index_||
        detour_request_.stage!=static_cast<std::uint8_t>(cruise_progress_.stage())) {
        RequestDetour(Request::TRACK);return true;
    }
    // Legacy lift plans use the same configured drop tolerance; 1e-6 m is
    // impossible to hold with real flight altitude jitter.
    const double allowed_drop=detour_lift_drop_tolerance_m_;
    if (detour_branch_ && !detour_return_ && detour_lift_complete_ &&
        cruise_progress_.stage()==RouteStage::Ascent &&
        latest_odometry_.pose.pose.position.z<detour_lift_z_-allowed_drop) {
        DetourHumanPause("detour_lift_height_lost");return true;
    }
    if (detour_ascent_xy_correction_enabled_&&!detour_stopping_&&detour_request_.action==Request::ASCEND) {
        const auto& p=latest_odometry_.pose.pose.position;
        if (std::hypot(p.x-detour_entry_.x,p.y-detour_entry_.y)>=detour_ascent_xy_pause_distance_m_) {
            DetourHumanPause("ascent_vertical_pose_invalid");return true;
        }
    }
    if (deferred_detour_result_) {
        // Catch-up decides before the steady deadline: once ROS time covers the
        // queued stamp the result goes through the ordinary validity checks. Only a
        // wait that is still owed when the deadline passes is a catch-up timeout.
        if (now<deferred_detour_result_->header.stamp) {
            if (ros::SteadyTime::now()<deferred_detour_deadline_) return true;
            DetourHumanPause("sim_clock_catchup_timeout");
            return true;
        }
        auto response=std::move(deferred_detour_result_);
        const auto request_id=detour_request_.request_id;
        ApplyDetourResultLocked(*response,now);
        if (detour_human_ || request_id!=detour_request_.request_id) return true;
        ROS_DEBUG_STREAM("Handled deferred detour result for request " << request_id << " at " << now);
    }
    if (detour_stopping_) {
        // CompleteDetourStop publishes the motion request itself. Never send
        // a preparation with the same stamp immediately before it.
        AwaitDetourStop(now);
        if (detour_stopping_) PublishDetourRequest(now);
        return true;
    }
    PublishDetourRequest(now);
    DetourEvidenceInput evidence;
    evidence.have_permit=detour_have_result_;
    evidence.now_ns=now.toNSec();
    evidence.not_before_ns=detour_request_.not_before.toNSec();
    evidence.valid_until_ns=detour_result_.valid_until.toNSec();
    evidence.source_stamp_ns=detour_result_.source_stamp.toNSec();
    evidence.source_age_limit_s=detour_source_age_;
    const char* evidence_cause=nullptr;
    if (ClassifyDetourEvidence(evidence,&evidence_cause)!=DetourEvidence::Usable) {
        // 瞬时缺证据：本轮不输出任何运动，许可保持原状绝不续期。数据恢复后照常走
        // ApplyDetourResultLocked 的完整几何与位姿复校验；持续超时才转人工暂停。
        *command={};
        ResetLimiters();
        last_control_time_=ros::Time();
        if (detour_evidence_lost_at_.isZero()) {
            detour_evidence_lost_at_=now;
            ROS_WARN_STREAM("[WaypointTracker] Detour evidence wait reason="<<evidence_cause
                <<" stage="<<RouteStageName(cruise_progress_.stage())
                <<" request_id="<<detour_request_.request_id
                <<" action="<<static_cast<unsigned>(detour_request_.action)
                <<" permit_source="<<detour_result_.source_stamp
                <<" permit_valid_until="<<detour_result_.valid_until
                <<" odom_source="<<latest_odometry_.header.stamp
                <<" odom_source_age_s="<<(now-latest_odometry_.header.stamp).toSec()
                <<" wait_limit_s="<<detour_reply_timeout_);
        }
        if ((now-detour_evidence_lost_at_).toSec()>detour_reply_timeout_)
            DetourHumanPause(detour_have_result_?"detour_evidence_expired":"detour_reply_timeout",
                evidence_cause);
        return true;
    }
    if (!detour_evidence_lost_at_.isZero()) {
        ROS_INFO_STREAM("[WaypointTracker] Detour evidence resumed after "
            <<(now-detour_evidence_lost_at_).toSec()<<" s");
        detour_evidence_lost_at_=ros::Time();
    }
    if (detour_request_.action==Request::ASCEND) {
        ControlContinuousAscent(now,command);
        if (!detour_human_ && command->linear.z>0) {
            ui_obstacle_.scope(task_id_); ui_obstacle_.executing(ros::WallTime::now().toNSec()/1000000);
        }
        return true;
    }
    if (!detour_branch_) {
        if (detour_departure_selected_&&detour_request_.action==Request::TRACK&&
            current_index_==detour_departure_segment_) {
            const auto& position=latest_odometry_.pose.pose.position;
            const auto& goal=detour_departure_goal_;
            const double dx=position.x-goal.x,dy=position.y-goal.y,dz=position.z-goal.z;
            const double xy_error=std::hypot(dx,dy);
            const bool altitude_reached=std::abs(dz)<=config_.z_arrival_tolerance_m;
            if (xy_error<=config_.xy_arrival_tolerance_m&&altitude_reached) {
                if (!detour_departure_settling_) {
                    detour_departure_settling_=true;
                    detour_stop_started_=now;
                    detour_stop_stamp_=ros::Time();
                    detour_stop_samples_=0;
                    ResetLimiters();
                    last_control_time_=ros::Time();
                }
                if (DetourStopMeasured(now)) {
                    RequestDetour(Request::ASCEND);
                    CompleteDetourStop(now);
                    PublishDetourStatus("ascent_departure_arrived");
                }
                return true;
            }
            const auto& next=ActiveRoute().at(current_index_);
            const bool past_goal=dx*(next.x_m-goal.x)+dy*(next.y_m-goal.y)+dz*(next.z_m-goal.z)>0;
            if (detour_departure_settling_||detour_departure_correcting_||past_goal) {
                detour_departure_settling_=false;
                if (!altitude_reached||!(xy_error<detour_ascent_xy_pause_distance_m_)) {
                    DetourHumanPause("ascent_departure_overshot");return true;
                }
                if (!detour_departure_correcting_) {
                    detour_departure_correcting_=true;
                    PublishDetourStatus("ascent_departure_correcting");
                }
                // Correct horizontally under the current TRACK permit. Stay
                // in correction until arrival even if we recross the plane.
                const double speed=std::min({kDepartureCorrectionMaxSpeedMps,config_.xy_speed_mps,
                    config_.kp_xy*xy_error});
                const double yaw=GetYawFromQuaternion(latest_odometry_.pose.pose.orientation);
                TransformWorldFluVelocityToBodyFlu(-speed*dx/xy_error,-speed*dy/xy_error,yaw,
                    &command->linear.x,&command->linear.y);
                return true;
            }
        }
        return false;
    }
    if (detour_goal_>=detour_goals_.size()) {DetourHumanPause("detour_goal_missing");return true;}
    const auto& p=latest_odometry_.pose.pose.position;
    const auto& goal=detour_goals_[detour_goal_];
    if (!detour_return_) {
        ui_obstacle_.scope(task_id_); ui_obstacle_.executing(ros::WallTime::now().toNSec()/1000000);
    }
    const bool roof=cruise_progress_.stage()==RouteStage::RoofCruise;
    const bool lift=!roof && !detour_return_ && !detour_level_ascent_ && detour_goal_==0;
    constexpr double kLiftArrivalToleranceM = 0.05;
    const bool height_reached = lift ? p.z >= goal.z - kLiftArrivalToleranceM &&
            p.z <= detour_cap_ + detour_lift_drop_tolerance_m_ :
        roof || std::abs(goal.z-p.z) <= config_.z_arrival_tolerance_m;
    const bool arrived=std::hypot(goal.x-p.x,goal.y-p.y)<=config_.xy_arrival_tolerance_m &&
        height_reached;
    if (arrived) {
        if (!detour_return_) RecordDetourPosition(now, 1e-6);
        if (!roof && !detour_return_ && detour_goal_ + 1 == detour_goals_.size() &&
            !AscentRejoinHeightAllowed(p.z)) {
            DetourHumanPause("detour_ascent_rejoin_height_incompatible");return true;
        }
        if (lift) detour_lift_complete_=true;
        ++detour_goal_;ResetLimiters();detour_phase_=Phase::PHASE_ROTATE;
        if (detour_goal_==detour_goals_.size()) {
            if (detour_return_) {FinishDetourReturn();return true;}
            // Only XY rejoin commits the selected original cursor. Ordinary original
            // arrival still owns photos and all boundary/stop side effects.
            current_index_=detour_rejoin_index_;
            detour_branch_=false;detour_rejoined_=true;detour_level_ascent_=false;
        ui_obstacle_.scope(task_id_); ui_obstacle_.rejoined();
            detour_goals_.clear();detour_trace_.clear();
            phase_=Phase::PHASE_ROTATE;
            RequestDetour(Request::TRACK);return true;
        }
        RequestDetour(Request::VERIFY);return true;
    }
    double dt=last_control_time_.isZero()?0.0:(now-last_control_time_).toSec();
    if (dt<0||dt>kMaxStepDtSeconds) {dt=0;ResetLimiters();}
    last_control_time_=now;
    Waypoint target;target.x_m=goal.x;target.y_m=goal.y;target.z_m=goal.z;target.yaw_rad=detour_yaw_;
    double vx=0,vy=0,vz=0,yaw=0;bool ignored=false;
    const double current_yaw=GetYawFromQuaternion(latest_odometry_.pose.pose.orientation);
    detour_phase_=Phase::PHASE_MOVE;
    if (lift) {
        // Generic arrival clears its limiters inside the ordinary Z tolerance.
        // Keep this certified pure lift moving up until the stricter height gate.
        const double remaining = std::max(0., goal.z - p.z);
        const double braking_speed = std::sqrt(2 * config_.z_limits.a_max * remaining);
        const double target_speed = std::min({config_.z_speed_mps, config_.kp_z * remaining, braking_speed});
        vz = z_limiter_.Update(target_speed, dt);
    } else {
        ComputeDesiredWorldVelocities(target,detour_phase_,true,false,dt,current_yaw,&vx,&vy,&vz,&yaw,&ignored);
    }
    TransformWorldFluVelocityToBodyFlu(vx,vy,current_yaw,&command->linear.x,&command->linear.y);
    command->linear.z=(roof||(detour_level_ascent_&&!detour_return_))?0.0:vz;command->angular.z=0.0;
    LimitDetourVelocity(command);
    if (!FinitePoint(command->linear)||!std::isfinite(command->angular.z)) {
        *command={};DetourHumanPause("detour_nonfinite_command");
    }
    return true;
}
} // namespace indooruav_waypoint
