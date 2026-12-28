// 加载 YAML 航点文件，订阅实时里程计；
// 通过定时器以预设巡航速度跟踪航点，输出经三阶限幅平滑后的速度指令到 /drone/cmd_vel。
//
// 每个航点采用两阶段流程：
//   PHASE_ROTATE：原地用较大 P 增益把机头转到该航点的目标 yaw（xyz 速度恒为 0）
//   PHASE_MOVE  ：同时收敛 XY 与 Z；yaw 用较小 P 增益保持，避免长距离漂航
// 到达判定基于 XY/Z 容差；yaw 是否参与到达判定由 ignore_arrival_yaw 控制（默认 true）。
// 到达后立即切换下一个航点并重置为 PHASE_ROTATE；若已是最后一个航点则进入 FINISHED 持续发零速。
//
// 坐标转换严格沿用 position_controller.hpp 的做法：
//   - 误差与限幅在世界系 FLU 中计算
//   - 通过 TransformWorldFluVelocityToBodyFlu 转到机体系 FLU 后下发
//   - yaw 速率本身就是机体系标量

#ifndef INDOORUAV_WAYPOINT_WAYPOINT_TRACKER_HPP_
#define INDOORUAV_WAYPOINT_WAYPOINT_TRACKER_HPP_

#include <array>
#include <atomic>
#include <memory>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <string>
#include <unordered_set>
#include <vector>

#include <diagnostic_msgs/DiagnosticArray.h>
#include <geometry_msgs/Quaternion.h>
#include <geometry_msgs/Twist.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <indooruav_avoidance/DetourRequest.h>
#include <indooruav_avoidance/ascent_stop.hpp>
#include <indooruav_avoidance/DetourResult.h>
#include <ros/ros.h>
#include <std_msgs/UInt32.h>
#include <std_msgs/UInt64MultiArray.h>
#include <indooruav_waypoint/obstacle_notice.hpp>
#include <std_srvs/Empty.h>

#include "indooruav_avoidance/framework.hpp"
#include "indooruav_avoidance/ros_input.hpp"
#include "indooruav_waypoint/cruise_route.hpp"

#include "indooruav_waypoint/smooth_velocity_limiter.hpp"

namespace indooruav_waypoint {

// In-process protected transport. The provider owns physical control authority,
// expiry and handoff checks. Callbacks are serialized on the Tracker control
// thread. Release polls the same handoff after a single HOLD request and must
// return promptly while the provider waits for external evidence. The default
// node supplies no provider.
class CruiseMotionOutput {
public:
    virtual ~CruiseMotionOutput() = default;
    virtual bool Ready(const std::string& task_id) const = 0;
    virtual bool Submit(const indooruav_avoidance::Decision& decision,
                        const geometry_msgs::Twist& body_flu) = 0;
    virtual void Hold() = 0;
    virtual bool Release(const indooruav_avoidance::Scope& last_motion_scope) = 0;
};

class WaypointTracker : private indooruav_avoidance::Executor {
public:
    explicit WaypointTracker(std::array<indooruav_avoidance::Strategy*, 3> strategies = {},
                             indooruav_avoidance::Guard* guard = nullptr,
                             CruiseMotionOutput* motion_output = nullptr);
    ~WaypointTracker();
    // 不可拷贝
    WaypointTracker(const WaypointTracker&) = delete;
    WaypointTracker& operator=(const WaypointTracker&) = delete;

private:
    // 节点内部状态机
    enum class State {
        IDLE,            // 已初始化但未开始：发零速悬停
        RUNNING,         // 正方向追踪航点（index 递增）
        PAUSED,          // 暂停：发零速悬停，保留 current_index_ 与方向
        FINISHED,        // 已完成最后一个航点：发零速悬停
        RETURNING,       // 返航：反方向追踪航点（index 递减），目标是回到 index 0
        RETURN_ALIGN,    // 返航已到 index 0：原地再旋转一个角度（默认 180°）做降落对准
        RETURN_FINISHED, // 对准完成：发零速悬停，等待上层切 Land
    };

    // 每个航点的两阶段顺序流程（已进入 MOVE 后不会回退到 ROTATE）
    enum class Phase {
        PHASE_ROTATE,  // 阶段1：原地把 yaw 旋转到目标航点 yaw
        PHASE_WAIT_RETURN_CLEAR, // 返航到达目标 yaw 后，保持零速等待新扫描
        PHASE_MOVE,    // 阶段2：xy 与 z 同时移动；yaw 小 P 保持目标 yaw
    };

    // 内存中的航点（位置 + yaw，单位米/弧度）
    struct Waypoint {
        std::size_t source_index = 0;
        double x_m = 0.0;
        double y_m = 0.0;
        double z_m = 0.0;
        double yaw_rad = 0.0;
        bool stop = false;  // true=停留点, false=穿越点
        bool has_gimbal_pitch = false;
        double gimbal_pitch = 0.0;
        int stop_number = 0;  // stop=true 时在航线中的序号（1-based），到达时通过话题发布
    };

    // 配置
    struct Config {
        // topics
        std::string current_odometry_topic;
        std::string desired_odometry_topic;
        std::string velocity_command_topic;
        std::string stop_arrived_topic;
        std::string status_topic;
        std::string avoidance_cloud_topic;
        std::string avoidance_route_frame;
        bool publish_memory_route = false;

        // services
        std::string start_service_name;
        std::string pause_service_name;
        std::string stop_service_name;
        std::string cruise_complete_service_name;
        std::string return_service_name;
        std::string return_complete_service_name;

        // file
        std::string waypoints_package_name;
        std::string waypoints_file_path;

        // parameters
        double control_rate_hz = 30.0;
        double odometry_timeout_s = 0.2;
        bool detour_pause_on_stale_odometry = true;
        bool autostart = false;

        // 巡航速度（内部统一 SI）
        double xy_speed_mps = 0.5;
        double z_speed_mps = 0.3;
        double yaw_speed_radps = 0.0;  // 由 dps 转换

        // 限幅参数
        SmoothVelocityLimiter::Limits xy_limits;
        SmoothVelocityLimiter::Limits z_limits;
        SmoothVelocityLimiter::Limits yaw_limits;

        // 位置 P 反馈增益
        double kp_xy = 2.0;           // 1/s, XY 误差
        double kp_z = 1.5;            // 1/s, Z 误差
        double kp_yaw_rotate = 3.0;   // 1/s, 阶段1（大 P，快速旋转到目标 yaw）
        double kp_yaw_hold = 0.5;     // 1/s, 阶段2（小 P，移动中保持目标 yaw）

        // 到达 / 切换阈值
        double xy_arrival_tolerance_m = 0.15;
        double z_arrival_tolerance_m = 0.15;
        double xy_switch_radius_m = 0.3;  // 穿越点切换半径
        double yaw_rotation_tolerance_rad = 0.0;  // 阶段1→阶段2 阈值（由 deg 转换）
        double yaw_arrival_tolerance_rad = 0.0;   // 到达 yaw 容差（由 deg 转换）
        bool ignore_arrival_yaw = true;           // 到达判定是否忽略 yaw

        // 返航（反向追踪）
        // true ：反方向时把目标 yaw 旋转 180°，机头始终朝行进方向（推荐，避免倒着飞）
        // false：反方向时沿用航点记录时的机位 yaw（机头保持原朝向，尾部朝前）
        bool reverse_flip_yaw = true;

        // 返航回到第一个停留点后、切 Land 之前的额外原地旋转角度（deg，默认 180°）
        // 用途：让机头再转 180° 回到便于降落/对准降落标的朝向
        // <=0 表示不做这一步，直接进入 RETURN_FINISHED
        double return_align_extra_yaw_deg = 180.0;
        // 对准阶段允许的 yaw 角速度（deg/s）；<=0 表示沿用 parameters/yaw_speed_dps
        double return_align_yaw_speed_dps = 0.0;
        // 对准阶段的目标时长（s，默认 10）：>0 时按“角度/时长”反算角速度，优先于上面两项
        double return_align_duration_s = 10.0;
        // 由上面两项换算而来，内部使用
        double return_align_yaw_speed_radps = 0.0;
    };

    // 初始化流程
    void LoadParameters(ros::NodeHandle& pnh);
    bool LoadWaypointsFromYaml();
    bool ResolveWaypointFilePath(std::string* resolved_path) const;
    void SetupRosInterfaces();

    // ROS 回调
    void OdometryCallback(const nav_msgs::Odometry::ConstPtr& msg);
    void OdometryEvent(const ros::MessageEvent<nav_msgs::Odometry const>& event);
    // Display-only subscriptions/timer; no control output or command clients.
    void OnObstacleNoticeSource(const ros::MessageEvent<diagnostic_msgs::DiagnosticArray const>& event);
    void PublishObstacleNotice(const ros::WallTimerEvent&);
    ros::Subscriber ui_obstacle_source_;
    ros::Publisher ui_obstacle_pub_;
    ros::WallTimer ui_obstacle_timer_;
    ObstacleNotice ui_obstacle_;
    std::uint64_t ui_session_ = ros::WallTime::now().toNSec(), ui_sequence_ = 0;
    ros::Time ui_source_stamp_;
    void OnReturnCorridorStatus(const ros::MessageEvent<diagnostic_msgs::DiagnosticArray const>& event);
    void IngestOdometryLocked(const nav_msgs::Odometry::ConstPtr& msg,
                              bool trusted_event, const std::string& publisher,
                              const ros::M_string& connection);
    void StopActionDoneCallback(const std_msgs::UInt32::ConstPtr& msg);
    void ControlTimerCallback(const ros::TimerEvent& event);
    void CruiseCompleteTimerCallback(const ros::TimerEvent& event);
    void ReturnCompleteTimerCallback(const ros::TimerEvent& event);

    bool StartServiceCallback(ros::ServiceEvent<std_srvs::Empty::Request, std_srvs::Empty::Response>& event);
    bool CheckCruiseRequest(const std::string& task_id, const AvoidanceSettings& options,
                            std::string* diagnostic) const;
    void BuildMemoryRouteLocked();
    void PublishMemoryRouteLocked();
    void BeginCruiseObservation(const std::string& task_id, const AvoidanceSettings& options);
    void EndCruiseObservation();
    void RetireTaskLocked();
    void ResetCompletionNotificationsLocked();
    void NotifyCompletion(State completed_state, ros::ServiceClient& client, const char* service,
                          int max_retries, int& retries, std::atomic<bool>& pending);
    RouteStage ObservedRouteStageLocked() const;
    void PublishCruiseStageLocked();
    bool PauseServiceCallback(std_srvs::Empty::Request& req,
                              std_srvs::Empty::Response& res);
    bool StopServiceCallback(ros::ServiceEvent<std_srvs::Empty::Request, std_srvs::Empty::Response>& event);
    bool ReturnServiceCallback(std_srvs::Empty::Request& req,
                               std_srvs::Empty::Response& res);

    enum class ExecutionStep { Legacy, Hold, Original, Temporary, FinalHandoff };
    const std::vector<Waypoint>& ActiveRoute() const;
    bool CompatibleStagedRoute(const AvoidanceSettings& options, std::string* diagnostic) const;
    bool AvoidanceEnabledForSource(std::size_t source_index, const AvoidanceSettings& options) const;
    void SetTaskRouteLocked(const AvoidanceSettings& options);
    indooruav_avoidance::Context AvoidanceContextLocked() const;
    indooruav_avoidance::ExecutionResult Apply(const indooruav_avoidance::Decision& decision,
        const indooruav_avoidance::Context& context, indooruav_avoidance::TimePoint now) override;
    ExecutionStep SelectExecutionStepLocked(const ros::Time& now);
    void ResetAvoidanceExecutionLocked();
    void HoldAvoidanceLocked();
    void RequestProtectedHoldLocked();
    void SuspendAvoidanceLocked();
    bool ReleaseProtectedLocked();
    void PublishAvoidanceStatusLocked(const char* reason);
    Waypoint TemporaryTargetLocked() const;
    void AdvanceTemporaryLocked();
    bool RejectProtectedOutputLocked(const char* reason);
    bool SubmitProtectedLocked(const geometry_msgs::Twist& command);

    void SetupDetour();
    bool ProductionRoute() const;
    bool ProductionStage() const;
    void ResetDetour();
    void RequestDetour(std::uint8_t action, bool ascent_handoff=false);
    void PublishDetourRequest(const ros::Time& now);
    void AwaitDetourStop(const ros::Time& now);
    bool DetourStopMeasured(const ros::Time& now);
    void CompleteDetourStop(const ros::Time& now);
    void DetourResult(const ros::MessageEvent<indooruav_avoidance::DetourResult const>& event);
    void ApplyDetourResultLocked(const indooruav_avoidance::DetourResult& result, const ros::Time& now);
    bool AscentClearanceShapeIsValid(const indooruav_avoidance::DetourResult& result) const;
    void DetourHumanPause(const char* reason, const char* detail=nullptr,
                          const indooruav_avoidance::DetourResult* incoming=nullptr);
    void PublishDetourStatus(const char* reason);
    bool DetourControl(const ros::Time& now, geometry_msgs::Twist* command);
    bool DetourDepartureOnRoute(std::size_t segment, const geometry_msgs::Point& goal) const;
    bool DetourReturn();
    void RecordDetourPosition(const ros::Time& now, double minimum_distance = .03);
    enum class DetourOdometryHealth { Invalid, Stale, Fresh };
    struct DetourOdometryCheck {
        DetourOdometryHealth health;
        const char* detail;
    };
    static constexpr double kDetourOdometryTimeoutSeconds = .30;
    DetourOdometryCheck ClassifyDetourOdometry(const nav_msgs::Odometry& sample,
                                              const ros::Time& received,
                                              const ros::Time& now) const;
    bool DetourOdometryIsValid(const ros::Time& now) const;
    bool ValidateDetourOdometry(const ros::Time& now, bool control_tick = false);
    void FinishDetourReturn();
    bool AscentRejoinHeightAllowed(double height) const;
    void ClampProductionAscent(geometry_msgs::Twist* command);
    void LimitDetourVelocity(geometry_msgs::Twist* command);
    void OnAscentMavrosOdometry(const nav_msgs::Odometry::ConstPtr& message);
    void AcceptReadyAscentVelocity(const ros::Time& now);
    void ControlContinuousAscent(const ros::Time& now, geometry_msgs::Twist* command);
    bool detour_scan_ascent_enabled_=false, detour_level_ascent_=false;
    bool detour_ascent_xy_correction_enabled_=false;
    double detour_ascent_xy_tolerance_m_=.10, detour_lift_drop_tolerance_m_=.10;
    double detour_ascent_xy_pause_distance_m_=0.;
    struct AscentVelocity {
        ros::Time stamp;
        double upward=0;
    };
    ros::Subscriber detour_ascent_mavros_subscriber_;
    AscentVelocity detour_ascent_velocity_, detour_ascent_future_velocity_;
    double detour_previous_ascent_cmd_=0;
    indooruav_avoidance::spatial::AscentStopBudget detour_ascent_stop_;
    bool detour_enabled_ = false;
    std::array<bool, 2> detour_stages_{{false,false}};
    ros::Publisher detour_request_publisher_, detour_status_publisher_;
    ros::Subscriber detour_result_subscriber_;
    indooruav_avoidance::DetourRequest detour_request_;
    indooruav_avoidance::DetourResult detour_result_;
    indooruav_avoidance::DetourResult::ConstPtr deferred_detour_result_;
    ros::SteadyTime deferred_detour_deadline_;
    bool detour_pending_ = false, detour_have_result_ = false;
    bool detour_departure_selected_ = false;
    bool detour_departure_correcting_ = false, detour_departure_settling_ = false;
    std::size_t detour_departure_segment_ = 0;
    geometry_msgs::Point detour_departure_goal_;
    bool detour_human_ = false, detour_return_ = false;
    bool detour_branch_ = false, detour_rejoined_ = false;
    std::uint64_t detour_sequence_ = 0;
    std::size_t detour_original_index_ = 0, detour_rejoin_index_ = 0, detour_goal_ = 0;
    std::vector<geometry_msgs::Point> detour_goals_, detour_trace_;
    geometry_msgs::Point detour_entry_;
    double detour_cap_ = 0.0, detour_roof_z_ = 0.0, detour_lift_z_ = 0.0;
    bool detour_lift_complete_ = false;
    ros::Time detour_started_, detour_stop_started_, detour_stop_stamp_;
    // 瞬时缺证据的起始时刻。非零表示正在零速守候，用于区分「短暂等待」与「持续故障」。
    ros::Time detour_evidence_lost_at_;
    geometry_msgs::Pose detour_stop_pose_;
    bool detour_stopping_ = false, detour_return_collecting_ = false;
    ros::Time detour_source_high_;
    bool detour_odometry_rejected_ = false;
    unsigned detour_odometry_stale_ticks_ = 0;
    // The input clock and source rejections survive cache and mission resets.
    ros::Time detour_ros_time_high_;
    struct DetourRejections {
        struct Range {
            ros::Time first, last;
        };
        std::vector<Range> ranges;
        bool Contains(const ros::Time& stamp) const;
        void Expire(const ros::Time& time, double max_age);
        void Remember(const ros::Time& stamp);
    };
    DetourRejections detour_near_rejections_, detour_far_rejections_;
    std::string detour_map_frame_, detour_body_frame_;
    unsigned detour_stop_samples_ = 0;
    Phase detour_phase_ = Phase::PHASE_ROTATE;
    double detour_yaw_ = 0.0;
    double detour_reply_timeout_ = 1.0;
    double detour_source_age_ = .5;
    double detour_speed_bound_ = -1, detour_response_s_ = -1, detour_braking_m_ = -1;

    // 控制核心
    void RunControlStep(const ros::Time& now);
    void ComputeDesiredWorldVelocities(const Waypoint& target, Phase& tracking_phase,
                                       bool precise_arrival, bool check_return_corridor, double dt,
                                       double current_yaw_rad,
                                       double* vx_world,
                                       double* vy_world,
                                       double* vz_world,
                                       double* vyaw,
                                       bool* arrived_at_current_target);

    // 行为辅助
    void PublishZeroVelocityCommand();
    void PublishVelocityCommandWorldFlu(double vx_world,
                                        double vy_world,
                                        double vz_world,
                                        double vyaw,
                                        double current_yaw_rad);
    void PublishDesiredOdometryStep();
    void PublishStatus();
    void ResetLimiters();
    void EnterIdleLocked(bool preserve_core_task = false);
    void EnterRunningLocked();
    void EnterPausedLocked();
    void EnterFinishedLocked();
    void EnterReturningLocked();
    void ResumeReturningLocked();
    // 返航到达第一个停留点后的“降落前对准”：原地额外旋转
    // return_align_extra_yaw_deg（默认 180°）。返回 false 表示无需对准。
    bool EnterReturnAlignLocked();
    void ResumeReturnAlignLocked();
    void EnterReturnFinishedLocked();
    // 任务结束：清除本次巡航由遥控器 0x78 下发的全局云台配置并复位内存值
    void ResetGlobalPitchConfig();
    const char* StateName() const;


    // 数学工具（与 position_controller.hpp 保持一致）
    static double GetYawFromQuaternion(const geometry_msgs::Quaternion& q);
    static double NormalizeAngleRad(double angle);
    static void TransformWorldFluVelocityToBodyFlu(double vx_world,
                                                   double vy_world,
                                                   double current_yaw_rad,
                                                   double* vx_body,
                                                   double* vy_body);

    static constexpr double kPi = 3.14159265358979323846;
    static constexpr double kMaxStepDtSeconds = 1.0;  // 大于此值视为异常，清零限幅器

    // ROS
    ros::NodeHandle nh_;
    ros::NodeHandle pnh_;
    ros::Subscriber odometry_subscriber_, return_corridor_subscriber_;
    ros::Publisher velocity_command_publisher_;
    ros::Publisher desired_odometry_publisher_;
    ros::Publisher stop_arrived_publisher_;
    ros::Publisher stop_action_publisher_;
    ros::Subscriber stop_action_done_subscriber_;
    ros::ServiceServer start_service_;
    ros::Publisher cruise_stage_publisher_;
    ros::Publisher memory_route_publisher_;
    nav_msgs::Path memory_path_;
    std::uint64_t memory_path_version_ = 0;
    std::uint32_t memory_sequence_ = 0;
    ros::Time memory_last_publication_stamp_;
    std::string memory_last_publication_task_, memory_last_publication_frame_, memory_last_publication_child_;
    bool memory_last_publication_active_ = false;
    bool memory_last_publication_resume_ = false, memory_last_publication_good_ = false;
    // Initial inactive coalescing never resets after an active route or source fault.
    bool memory_ever_active_ = false, memory_initial_disabled_ = false;
    bool memory_input_trusted_ = false, memory_initial_pending_ = false;
    std::string memory_initial_peer_, memory_initial_frame_, memory_initial_child_;
    ros::M_string memory_initial_connection_;
    std::uint64_t memory_initial_pose_high_ = 0;
    indooruav_avoidance::TimePoint memory_input_received_{}, memory_initial_deadline_{};

    std::size_t memory_return_start_ = 0;
    ros::Publisher avoidance_status_publisher_;
    ros::ServiceServer pause_service_;
    ros::ServiceServer stop_service_;
    ros::ServiceServer return_service_;
    ros::Publisher status_publisher_;
    ros::Publisher return_budget_publisher_;
    std::uint64_t return_budget_sequence_ = 0;
    ros::Timer control_timer_;
    ros::Timer cruise_complete_timer_;
    ros::ServiceClient cruise_complete_client_;
    std::atomic<bool> cruise_complete_pending_{false};
    int cruise_complete_retry_count_ = 0;
    static constexpr int kMaxCruiseCompleteRetries = 5;

    // 返航完成通知（与 cruise_complete 同一套"延迟通知 + 重试"机制）
    ros::Timer return_complete_timer_;
    ros::ServiceClient return_complete_client_;
    std::atomic<bool> return_complete_pending_{false};
    int return_complete_retry_count_ = 0;
    static constexpr int kMaxReturnCompleteRetries = 5;
    ros::Time last_status_publish_time_;

    // 配置
    Config config_;

    // 数据保护
    std::mutex mutex_;

    // 航点
    std::vector<Waypoint> waypoints_;
    std::vector<Waypoint> staged_waypoints_;
    std::vector<Waypoint> mission_waypoints_;
    std::string staged_route_error_;
    std::uint64_t route_revision_ = 0;
    AvoidanceSettings task_avoidance_;
    bool stage_boundary_failed_ = false;

    CruiseMotionOutput* const motion_output_;
    const indooruav_avoidance::Limits avoidance_limits_;
    indooruav_avoidance::Framework avoidance_framework_;
    std::unique_ptr<indooruav_avoidance::RosInput> avoidance_input_;
    indooruav_avoidance::Progress execution_progress_;
    indooruav_avoidance::Mode suspended_mode_ = indooruav_avoidance::Mode::Original;
    indooruav_avoidance::Plan temporary_plan_;
    indooruav_avoidance::Scope temporary_scope_;
    indooruav_avoidance::Decision accepted_decision_;
    std::uint64_t last_decision_sequence_ = 0;
    bool resume_requested_ = false;
    bool ascent_rejoined_ = false;
    bool protected_owned_ = false;
    bool protected_release_started_ = false;
    bool output_fault_ = false;
    bool final_handoff_pending_ = false;
    indooruav_avoidance::Scope protected_scope_;
    Phase temporary_phase_ = Phase::PHASE_ROTATE;
    double temporary_yaw_rad_ = 0.0;
    std::string last_avoidance_status_;

    bool observable_boundaries_ = false;
    std::size_t enter_source_index_ = 0, exit_source_index_ = 0;
    CruiseProgress cruise_progress_;
    std::string task_id_;
    bool core_task_ = false;
    std::uint64_t core_run_ = 0;
    std::unordered_set<std::string> retired_core_tasks_;
    std::size_t tracking_run_ = 0;
    std::size_t current_index_ = 0;
    bool stop_action_pending_ = false;
    bool stop_action_done_ = false;
    uint32_t stop_action_sequence_ = 0;
    ros::Time stop_action_started_;
    bool global_pitch_override_ = false;
    double global_pitch_deg_ = -45.0;

    // 实时里程计
    nav_msgs::Odometry latest_odometry_;
    ros::Time latest_odometry_stamp_;
    bool has_odometry_ = false;

    // 状态机
    State state_ = State::IDLE;
    Phase phase_ = Phase::PHASE_ROTATE;
    // 当前追踪方向：false=正方向（index 递增），true=返航（index 递减）
    // PAUSED 期间保留，用于判断 resume 时回到 RUNNING 还是 RETURNING
    bool reverse_ = false;
    std::array<bool, 3> return_hover_stages_{};
    double return_scan_max_age_s_ = .5;
    ros::Time return_aligned_at_, return_clear_scan_;

    // 返航末段“降落前对准”的目标 yaw（RETURN_ALIGN 状态使用）
    double return_align_target_yaw_ = 0.0;
    // Pause keeps this absolute goal; stop/new runs clear it.
    bool return_align_pending_ = false;

    // 限幅器：XY 在世界系下分两个轴跑独立限幅器，
    // 这样航点切换时方向跳变可被限幅器自然处理为平滑过渡（即"切弯"）。
    SmoothVelocityLimiter xy_vx_limiter_;
    SmoothVelocityLimiter xy_vy_limiter_;
    SmoothVelocityLimiter z_limiter_;
    SmoothVelocityLimiter yaw_limiter_;

    // 控制周期管理
    ros::Time last_control_time_;

    // 超时悬停防刷屏标志
    bool stale_zero_command_sent_ = false;

    bool initialized_ = false;
};

}  // namespace indooruav_waypoint

#endif  // INDOORUAV_WAYPOINT_WAYPOINT_TRACKER_HPP_
