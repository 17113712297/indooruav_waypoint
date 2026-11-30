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

#include <atomic>
#include <cstddef>
#include <mutex>
#include <string>
#include <vector>

#include <geometry_msgs/Quaternion.h>
#include <geometry_msgs/Twist.h>
#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#include <std_msgs/UInt32.h>
#include <std_srvs/Empty.h>

#include "indooruav_waypoint/smooth_velocity_limiter.hpp"

namespace indooruav_waypoint {

class WaypointTracker {
public:
    WaypointTracker();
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
        PHASE_MOVE,    // 阶段2：xy 与 z 同时移动；yaw 小 P 保持目标 yaw
    };

    // 内存中的航点（位置 + yaw，单位米/弧度）
    struct Waypoint {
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
    void StopActionDoneCallback(const std_msgs::UInt32::ConstPtr& msg);
    void ControlTimerCallback(const ros::TimerEvent& event);
    void CruiseCompleteTimerCallback(const ros::TimerEvent& event);
    void ReturnCompleteTimerCallback(const ros::TimerEvent& event);

    bool StartServiceCallback(std_srvs::Empty::Request& req,
                              std_srvs::Empty::Response& res);
    bool PauseServiceCallback(std_srvs::Empty::Request& req,
                              std_srvs::Empty::Response& res);
    bool StopServiceCallback(std_srvs::Empty::Request& req,
                             std_srvs::Empty::Response& res);
    bool ReturnServiceCallback(std_srvs::Empty::Request& req,
                               std_srvs::Empty::Response& res);

    // 控制核心
    void RunControlStep(const ros::Time& now);
    void ComputeDesiredWorldVelocities(double dt,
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
    void EnterIdleLocked();
    void EnterRunningLocked();
    void EnterPausedLocked();
    void EnterFinishedLocked();
    void EnterReturningLocked();
    // 返航到达第一个停留点后的“降落前对准”：原地额外旋转
    // return_align_extra_yaw_deg（默认 180°）。返回 false 表示无需对准。
    bool EnterReturnAlignLocked();
    void EnterReturnFinishedLocked();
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
    ros::Subscriber odometry_subscriber_;
    ros::Publisher velocity_command_publisher_;
    ros::Publisher desired_odometry_publisher_;
    ros::Publisher stop_arrived_publisher_;
    ros::Publisher stop_action_publisher_;
    ros::Subscriber stop_action_done_subscriber_;
    ros::ServiceServer start_service_;
    ros::ServiceServer pause_service_;
    ros::ServiceServer stop_service_;
    ros::ServiceServer return_service_;
    ros::Publisher status_publisher_;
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

    // 返航末段“降落前对准”的目标 yaw（RETURN_ALIGN 状态使用）
    double return_align_target_yaw_ = 0.0;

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
