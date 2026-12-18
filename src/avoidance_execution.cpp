#include "indooruav_waypoint/waypoint_tracker.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>

#include <std_msgs/String.h>

namespace indooruav_waypoint {
namespace avoidance = indooruav_avoidance;
namespace {

avoidance::Stage ToAvoidanceStage(RouteStage stage) {
    switch (stage) {
        case RouteStage::Ascent: return avoidance::Stage::Ascent;
        case RouteStage::RoofCruise: return avoidance::Stage::RoofCruise;
        case RouteStage::Descent: return avoidance::Stage::Descent;
        default: return avoidance::Stage::None;
    }
}

bool SameRouteTarget(const avoidance::Scope& a, const avoidance::Scope& b) {
    return a.task_id == b.task_id && a.run_revision == b.run_revision &&
        a.route_revision == b.route_revision && a.stage == b.stage &&
        a.original_index == b.original_index && a.source_index == b.source_index;
}

bool SameMap(const avoidance::Scope& a, const avoidance::Scope& b) {
    return a.map_revision == b.map_revision && a.calibration_revision == b.calibration_revision;
}

bool Finite(const avoidance::Point& point) {
    return std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z);
}

double SegmentFraction(const avoidance::Point& from, const avoidance::Point& to,
                       const avoidance::Point& position) {
    const avoidance::Point d{to.x - from.x, to.y - from.y, to.z - from.z};
    const double length_squared = d.x * d.x + d.y * d.y + d.z * d.z;
    if (!(length_squared > 0.0) || !std::isfinite(length_squared)) return 1.0;
    const double dot = d.x * (position.x - from.x) + d.y * (position.y - from.y) +
                       d.z * (position.z - from.z);
    return std::max(0.0, dot / length_squared);
}

}  // namespace

const std::vector<WaypointTracker::Waypoint>& WaypointTracker::ActiveRoute() const {
    return ProductionRoute() || task_avoidance_.any() ? mission_waypoints_ : waypoints_;
}

bool WaypointTracker::CompatibleStagedRoute(const AvoidanceSettings& options,
                                            std::string* diagnostic) const {
    if (staged_waypoints_.empty()) {
        *diagnostic = staged_route_error_.empty() ? "no staged route loaded" : staged_route_error_;
        return false;
    }
    const auto legacy_retains = [&](std::size_t source_index) {
        return std::any_of(waypoints_.begin(), waypoints_.end(),
            [source_index](const Waypoint& point) { return point.source_index == source_index; });
    };
    if (!options.climb && (options.roof_cruise || options.descend) &&
        !legacy_retains(enter_source_index_)) {
        *diagnostic = "legacy ascent filtering removed enter_roof_cruise before a protected stage";
        return false;
    }
    if (!options.roof_cruise && options.descend && !legacy_retains(exit_source_index_)) {
        *diagnostic = "legacy roof cruise filtering removed exit_roof_cruise before a protected stage";
        return false;
    }
    return true;
}

bool WaypointTracker::AvoidanceEnabledForSource(std::size_t source_index,
                                                const AvoidanceSettings& options) const {
    if (source_index <= enter_source_index_) return options.climb;
    if (source_index <= exit_source_index_) return options.roof_cruise;
    return options.descend;
}

void WaypointTracker::SetTaskRouteLocked(const AvoidanceSettings& options) {
    task_avoidance_ = options;
    mission_waypoints_.clear();
    if (ProductionRoute()) {
        auto legacy = waypoints_.begin();
        mission_waypoints_.reserve(staged_waypoints_.size());
        // 与旧航点加载一致：屏蔽停点 1m 半径内的非停穿越点。追踪器的穿越点到达
        // 只按 XY 切换半径 0.3m 判断且忽略 Z，原始记录航线在起飞点附近和停点周边
        // 的近重合穿越点会被逐个瞬间“到达”，表现为机体悬停但航点序号/目标前进，
        // 并且每个点都重发 TRACK 等待许可。停点、阶段边界和首尾点始终保留。
        constexpr double kStopShieldRadius = 1.0;
        constexpr double kMinimumRouteSpacingM = 0.15;
        for (const auto& point : staged_waypoints_) {
            while (legacy != waypoints_.end() && legacy->source_index < point.source_index) ++legacy;
            const auto stage = point.source_index <= enter_source_index_ ? 0u :
                point.source_index <= exit_source_index_ ? 1u : 2u;
            if (stage < detour_stages_.size() && detour_stages_[stage]) {
                const bool preserve = point.stop ||
                    point.source_index == enter_source_index_ ||
                    point.source_index == exit_source_index_ ||
                    point.source_index == staged_waypoints_.front().source_index ||
                    point.source_index == staged_waypoints_.back().source_index ||
                    mission_waypoints_.empty();
                bool keep = preserve;
                if (!keep) {
                    bool near_stop = false;
                    for (const auto& stop : staged_waypoints_) {
                        if (!stop.stop) continue;
                        const double dx = point.x_m - stop.x_m;
                        const double dy = point.y_m - stop.y_m;
                        if (std::hypot(dx, dy) < kStopShieldRadius) {
                            near_stop = true;
                            break;
                        }
                    }
                    if (!near_stop) {
                        const auto& previous = mission_waypoints_.back();
                        const double dx = point.x_m - previous.x_m;
                        const double dy = point.y_m - previous.y_m;
                        const double dz = point.z_m - previous.z_m;
                        keep = std::sqrt(dx * dx + dy * dy + dz * dz) >= kMinimumRouteSpacingM;
                    }
                }
                if (keep) mission_waypoints_.push_back(point);
            }
            else if (legacy != waypoints_.end() && legacy->source_index == point.source_index)
                mission_waypoints_.push_back(*legacy);
        }
        return;
    }
    if (!options.any()) {
        if (!last_avoidance_status_.empty()) PublishAvoidanceStatusLocked("inactive");
        return;
    }

    // A waypoint belongs to the stage that approaches it. A marker changes
    // the stage after original-target arrival.
    auto legacy = waypoints_.begin();
    mission_waypoints_.reserve(staged_waypoints_.size());
    for (const auto& point : staged_waypoints_) {
        while (legacy != waypoints_.end() && legacy->source_index < point.source_index) ++legacy;
        if (AvoidanceEnabledForSource(point.source_index, options)) {
            mission_waypoints_.push_back(point);
        } else if (legacy != waypoints_.end() && legacy->source_index == point.source_index) {
            mission_waypoints_.push_back(*legacy);
        }
    }
    avoidance_input_.reset(new avoidance::RosInput(nh_, config_.avoidance_cloud_topic));
}

avoidance::Context WaypointTracker::AvoidanceContextLocked() const {
    avoidance::Context context;
    context.scope.task_id = task_id_;
    context.scope.run_revision = tracking_run_;
    context.scope.route_revision = route_revision_;
    context.scope.stage = ToAvoidanceStage(cruise_progress_.stage());
    context.in_cruise = core_task_ && state_ == State::RUNNING;
    context.forward = !reverse_;
    context.enabled = {task_avoidance_.climb, task_avoidance_.roof_cruise, task_avoidance_.descend};
    context.policy = task_avoidance_.modes;
    context.frame = config_.avoidance_route_frame;
    context.resume_requested = resume_requested_;
    const auto& route = ActiveRoute();
    if (current_index_ >= route.size()) return context;

    const auto& target = route[current_index_];
    const auto& start = current_index_ ? route[current_index_ - 1] : target;
    context.scope.original_index = current_index_;
    context.scope.source_index = target.source_index;
    context.original_target = {target.x_m, target.y_m, target.z_m};
    context.segment_start = {start.x_m, start.y_m, start.z_m};
    context.ascent_z_cap = staged_waypoints_[enter_source_index_].z_m;
    const auto& pose = latest_odometry_.pose.pose.position;
    context.min_rejoin_fraction = SegmentFraction(context.segment_start, context.original_target,
                                                 {pose.x, pose.y, pose.z});
    return context;
}

WaypointTracker::ExecutionStep WaypointTracker::SelectExecutionStepLocked(const ros::Time& now) {
    if (!task_avoidance_.any()) {
        return ReleaseProtectedLocked() ? ExecutionStep::Legacy : ExecutionStep::Hold;
    }
    if (state_ != State::RUNNING || reverse_ || stage_boundary_failed_) {
        HoldAvoidanceLocked();
        PublishAvoidanceStatusLocked("boundary_not_ready");
        return ExecutionStep::Hold;
    }

    if (!cruise_progress_.enabled()) {
        if (!ReleaseProtectedLocked()) {
            PublishAvoidanceStatusLocked("handoff_pending");
            return ExecutionStep::Hold;
        }
        PublishAvoidanceStatusLocked("bypassed");
        return ExecutionStep::Legacy;
    }

    // Once execution enters an enabled stage, only the protected channel may
    // issue motion. Exit requires the provider's verified handback.
    const auto context = AvoidanceContextLocked();
    if (!protected_owned_) {
        protected_owned_ = true;
        protected_scope_ = context.scope;
    }
    const auto sensors = avoidance_input_->Read(now);
    if (final_handoff_pending_) {
        const auto inspection = avoidance_framework_.Inspect(context, sensors, avoidance::Clock::now());
        if (inspection.ready && SameMap(inspection.scope, protected_scope_)) {
            return ExecutionStep::FinalHandoff;
        }
        HoldAvoidanceLocked();
        PublishAvoidanceStatusLocked("handoff_context_unconfirmed");
        return ExecutionStep::Hold;
    }
    const auto report = avoidance_framework_.Tick(context, sensors, execution_progress_, avoidance::Clock::now());
    if (!report.accepted || report.action == avoidance::Action::Hold) {
        if (!report.accepted) HoldAvoidanceLocked();
        PublishAvoidanceStatusLocked(avoidance::ReasonName(report.reason));
        return ExecutionStep::Hold;
    }
    PublishAvoidanceStatusLocked(avoidance::ReasonName(report.reason));

    if (report.action == avoidance::Action::RejoinOriginal) {
        // End the temporary transaction with a zero-motion tick. The next
        // covered original-target decision can resume the old controller.
        motion_output_->Hold();
        return ExecutionStep::Hold;
    }
    return execution_progress_.mode == avoidance::Mode::Temporary
        ? ExecutionStep::Temporary : ExecutionStep::Original;
}

avoidance::ExecutionResult WaypointTracker::Apply(const avoidance::Decision& decision,
    const avoidance::Context& context, avoidance::TimePoint now) {
    using avoidance::Action;
    using avoidance::Mode;
    const auto own = AvoidanceContextLocked();
    if (!own.in_cruise || !own.forward || !cruise_progress_.enabled() ||
        current_index_ >= ActiveRoute().size() ||
        !SameRouteTarget(decision.scope, own.scope) ||
        !SameRouteTarget(decision.scope, context.scope) || !SameMap(decision.scope, context.scope) ||
        decision.scope.odometry_revision != context.scope.odometry_revision ||
        decision.scope.cloud_revision != context.scope.cloud_revision) {
        return {false, execution_progress_};
    }
    if (decision.action == Action::Hold) {
        HoldAvoidanceLocked();
        return {true, execution_progress_};
    }
    const auto stage = own.scope.stage;
    const auto policy = stage == avoidance::Stage::Ascent ? task_avoidance_.modes[0] :
        stage == avoidance::Stage::RoofCruise ? task_avoidance_.modes[1] : task_avoidance_.modes[2];
    if (policy == PolicyMode::Off ||
        (policy == PolicyMode::HoverOnly && decision.action != Action::KeepOriginal && decision.action != Action::ResumeOriginal) ||
        (stage == avoidance::Stage::Descent && policy != PolicyMode::HoverOnly)) return {false, execution_progress_};
    if (output_fault_ && (!resume_requested_ ||
        (decision.action != Action::ResumeTemporary && decision.action != Action::ResumeOriginal &&
         decision.action != Action::RejoinOriginal && decision.action != Action::StartTemporary))) {
        return {false, execution_progress_};
    }
    if (decision.sequence <= last_decision_sequence_ || decision.computed == avoidance::TimePoint{} ||
        decision.computed > now || decision.scope.map_revision == 0 ||
        decision.scope.calibration_revision == 0 || decision.scope.odometry_revision == 0 ||
        decision.scope.cloud_revision == 0) {
        return {false, execution_progress_};
    }

    const auto mode = execution_progress_.mode;
    const bool has_bound_plan = temporary_plan_.count && SameRouteTarget(temporary_scope_, decision.scope) &&
                               SameMap(temporary_scope_, decision.scope);
    const auto& pose = latest_odometry_.pose.pose.position;
    const avoidance::Point position{pose.x, pose.y, pose.z};
    const bool ascending = decision.scope.stage == avoidance::Stage::Ascent;
    if (!Finite(position) ||
        (ascending && (ascent_rejoined_ || decision.action == Action::ResumeOriginal) &&
         own.original_target.z < pose.z) ||
        (ascending && has_bound_plan && pose.z > own.ascent_z_cap)) {
        return {false, execution_progress_};
    }
    if (has_bound_plan && decision.scope.stage == avoidance::Stage::RoofCruise &&
        !(std::abs(temporary_plan_.goals[0].z - pose.z) <= config_.z_arrival_tolerance_m)) {
        return {false, execution_progress_};
    }
    switch (decision.action) {
        case Action::KeepOriginal:
            if (mode != Mode::Original) return {false, execution_progress_};
            break;
        case Action::StartTemporary:
            if ((mode != Mode::Hold && !(mode == Mode::Suspended && resume_requested_)) ||
                temporary_plan_.count) return {false, execution_progress_};
            if (decision.scope.stage == avoidance::Stage::RoofCruise) {
                if (decision.plan.count != 3) return {false, execution_progress_};
            } else if (decision.scope.stage == avoidance::Stage::Ascent) {
                if (decision.plan.count != 1) return {false, execution_progress_};
            } else {
                return {false, execution_progress_};
            }
            if (!std::all_of(decision.plan.goals.begin(),
                             decision.plan.goals.begin() + decision.plan.count, Finite)) {
                return {false, execution_progress_};
            }
            temporary_plan_ = decision.plan;
            temporary_scope_ = decision.scope;
            temporary_yaw_rad_ = GetYawFromQuaternion(latest_odometry_.pose.pose.orientation);
            temporary_phase_ = Phase::PHASE_ROTATE;
            execution_progress_ = {Mode::Temporary, 0};
            resume_requested_ = false;
            ResetLimiters();
            break;
        case Action::ContinueTemporary:
            if (mode != Mode::Temporary || !has_bound_plan ||
                execution_progress_.temporary_index >= temporary_plan_.count) {
                return {false, execution_progress_};
            }
            break;
        case Action::ResumeTemporary:
            if (!resume_requested_ || !has_bound_plan || suspended_mode_ != Mode::Temporary ||
                (mode != Mode::Hold && mode != Mode::Suspended) ||
                execution_progress_.temporary_index >= temporary_plan_.count) {
                return {false, execution_progress_};
            }
            execution_progress_.mode = Mode::Temporary;
            temporary_phase_ = Phase::PHASE_ROTATE;
            resume_requested_ = false;
            break;
        case Action::RejoinOriginal: {
            if (!has_bound_plan || execution_progress_.temporary_index != temporary_plan_.count ||
                (mode != Mode::AwaitingRejoin && !(resume_requested_ &&
                    (mode == Mode::Suspended || mode == Mode::Hold) && suspended_mode_ == Mode::AwaitingRejoin))) {
                return {false, execution_progress_};
            }
            const auto& last = temporary_plan_.goals[temporary_plan_.count - 1];
            if (std::hypot(last.x - pose.x, last.y - pose.y) > config_.xy_arrival_tolerance_m ||
                std::abs(last.z - pose.z) > config_.z_arrival_tolerance_m ||
                (decision.scope.stage == avoidance::Stage::Ascent && own.original_target.z < pose.z)) {
                return {false, execution_progress_};
            }
            // The retained original target will still require ordinary
            // arrival before its original index, stop or completion changes.
            execution_progress_ = {};
            temporary_plan_ = {};
            temporary_scope_ = {};
            ascent_rejoined_ = decision.scope.stage == avoidance::Stage::Ascent;
            resume_requested_ = false;
            phase_ = Phase::PHASE_ROTATE;
            ResetLimiters();
            break;
        }
        case Action::ResumeOriginal:
            if (!resume_requested_ || temporary_plan_.count ||
                (mode != Mode::Hold && mode != Mode::Suspended)) {
                return {false, execution_progress_};
            }
            execution_progress_ = {};
            resume_requested_ = false;
            phase_ = Phase::PHASE_ROTATE;
            break;
        case Action::StopForFreshEvidence:
        case Action::Hold:
            return {false, execution_progress_};
    }

    output_fault_ = false;
    accepted_decision_ = decision;
    last_decision_sequence_ = decision.sequence;
    return {true, execution_progress_};
}

void WaypointTracker::ResetAvoidanceExecutionLocked() {
    stage_boundary_failed_ = false;
    final_handoff_pending_ = false;
    output_fault_ = false;
    avoidance_framework_.Reset();
    execution_progress_ = {};
    suspended_mode_ = avoidance::Mode::Original;
    temporary_plan_ = {};
    temporary_scope_ = {};
    accepted_decision_ = {};
    last_decision_sequence_ = 0;
    resume_requested_ = false;
    ascent_rejoined_ = false;
    temporary_phase_ = Phase::PHASE_ROTATE;
}

void WaypointTracker::HoldAvoidanceLocked() {
    using avoidance::Mode;
    if (execution_progress_.mode != Mode::Suspended) {
        if (execution_progress_.mode != Mode::Hold) suspended_mode_ = execution_progress_.mode;
        execution_progress_.mode = Mode::Hold;
    }
    RequestProtectedHoldLocked();
    ResetLimiters();
}

void WaypointTracker::SuspendAvoidanceLocked() {
    using avoidance::Mode;
    if (!task_avoidance_.any() || !cruise_progress_.enabled()) return;
    if (execution_progress_.mode != Mode::Hold) suspended_mode_ = execution_progress_.mode;
    execution_progress_.mode = Mode::Suspended;
    resume_requested_ = false;
    if (!protected_owned_) {
        protected_owned_ = true;
        protected_scope_ = AvoidanceContextLocked().scope;
    }
    RequestProtectedHoldLocked();
    avoidance_framework_.RecordExternalHold(avoidance::Clock::now());
    PublishAvoidanceStatusLocked("paused");
}

void WaypointTracker::RequestProtectedHoldLocked() {
    if (protected_owned_) {
        motion_output_->Hold();
    }
    protected_release_started_ = false;
}

bool WaypointTracker::ReleaseProtectedLocked() {
    if (!protected_owned_) return true;
    if (!protected_release_started_) {
        motion_output_->Hold();
        protected_release_started_ = true;
    }
    if (!motion_output_->Release(protected_scope_)) return false;
    protected_owned_ = false;
    protected_release_started_ = false;
    protected_scope_ = {};
    return true;
}

WaypointTracker::Waypoint WaypointTracker::TemporaryTargetLocked() const {
    const auto& goal = temporary_plan_.goals[execution_progress_.temporary_index];
    Waypoint waypoint;
    waypoint.x_m = goal.x;
    waypoint.y_m = goal.y;
    waypoint.z_m = goal.z;
    waypoint.yaw_rad = temporary_yaw_rad_;
    return waypoint;
}

void WaypointTracker::AdvanceTemporaryLocked() {
    ++execution_progress_.temporary_index;
    temporary_phase_ = Phase::PHASE_ROTATE;
    if (execution_progress_.temporary_index == temporary_plan_.count) {
        execution_progress_.mode = avoidance::Mode::AwaitingRejoin;
    }
    PublishAvoidanceStatusLocked("temporary_arrived");
}

bool WaypointTracker::RejectProtectedOutputLocked(const char* reason) {
    output_fault_ = true;
    resume_requested_ = false;
    HoldAvoidanceLocked();
    avoidance_framework_.RecordExternalHold(avoidance::Clock::now());
    PublishAvoidanceStatusLocked(reason);
    return false;
}

bool WaypointTracker::SubmitProtectedLocked(const geometry_msgs::Twist& command) {
    geometry_msgs::Twist candidate = command;
    if (execution_progress_.mode == avoidance::Mode::Temporary) {
        if (accepted_decision_.scope.stage == avoidance::Stage::RoofCruise) {
            candidate.linear.z = 0.0;
        } else if (accepted_decision_.scope.stage == avoidance::Stage::Ascent) {
            candidate.linear.x = candidate.linear.y = candidate.angular.z = 0.0;
            if (candidate.linear.z < 0.0) {
                return RejectProtectedOutputLocked("ascent_target_below_current");
            }
        }
    }
    if (!Finite({candidate.linear.x, candidate.linear.y, candidate.linear.z}) ||
        !std::isfinite(candidate.angular.z)) {
        return RejectProtectedOutputLocked("nonfinite_command");
    }
    // Output authorization is independent of the framework decision. A
    // failed submission revokes movement and leaves both cursors uncommitted.
    if (!motion_output_->Submit(accepted_decision_, candidate)) {
        return RejectProtectedOutputLocked("protected_output_rejected");
    }
    protected_scope_ = accepted_decision_.scope;
    return true;
}

void WaypointTracker::PublishAvoidanceStatusLocked(const char* reason) {
    const auto& route = ActiveRoute();
    std::ostringstream json;
    json << "{\"task_id\":\"" << task_id_ << "\",\"reason\":\"" << reason
         << "\",\"state\":\"" << avoidance::ModeName(execution_progress_.mode)
         << "\",\"stage\":\"" << RouteStageName(cruise_progress_.stage())
         << "\",\"policy_modes\":\"" << task_avoidance_.ModeCode()
         << "\",\"original_index\":" << current_index_
         << ",\"source_index\":" << (current_index_ < route.size() ? route[current_index_].source_index : 0)
         << ",\"temporary_index\":" << execution_progress_.temporary_index
         << ",\"temporary_count\":" << temporary_plan_.count
         << ",\"protected_owned\":" << (protected_owned_ ? "true" : "false")
         << "}";
    std_msgs::String message;
    message.data = json.str();
    if (message.data == last_avoidance_status_) return;
    last_avoidance_status_ = message.data;
    avoidance_status_publisher_.publish(message);
}

}  // namespace indooruav_waypoint
