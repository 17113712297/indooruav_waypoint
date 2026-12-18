#include <ros/ros.h>
#include <ros/callback_queue.h>
#include <diagnostic_msgs/DiagnosticArray.h>
#include <nav_msgs/Odometry.h>
#include <std_srvs/Empty.h>
#include <indooruav_avoidance/framework.hpp>
#include <indooruav_avoidance/ros_input.hpp>
#include <indooruav_waypoint/cruise_route.hpp>
#include <indooruav_waypoint/smooth_velocity_limiter.hpp>
#include <array>
#include <atomic>
#include <memory>
#include <mutex>
#include <set>
#include <unordered_set>
#define private public
#include <indooruav_waypoint/waypoint_tracker.hpp>
#undef private
#include <stdexcept>
#include <iostream>
#include <limits>
void ck(bool v,const char* why){if(!v)throw std::runtime_error(why);}
int main(int argc,char**argv){ros::init(argc,argv,"detour_tracker_test");try{
 ros::param::set("/indooruav_waypoint/waypoint_tracker/forward_detour_enabled",true);
 ros::param::set("/indooruav_waypoint/waypoint_tracker/publish_memory_route",true);
 ros::param::set("/forward_obstacle_pause/forward_pause_modes/climb","stage_avoidance");
 ros::param::set("/forward_obstacle_pause/forward_pause_modes/roof_cruise","stage_avoidance");
 ros::param::set("/forward_obstacle_pause/map_frame","world");
 ros::param::set("/forward_obstacle_pause/expected_route_reference_frame","base");
 ros::param::set("/forward_obstacle_pause/risk_speed_bound_mps",0.5);
 ros::param::set("/forward_obstacle_pause/risk_latency_s",0.5);
 ros::param::set("/forward_obstacle_pause/risk_braking_distance_m",0.4);
 ros::param::set("/forward_detour/risk_speed_bound_mps",0.5);
 ros::param::set("/forward_detour/risk_latency_s",0.5);
 ros::param::set("/forward_detour/detour_ascent_braking_distance_m",0.15);
 ros::param::set("/indooruav_waypoint/waypoint_tracker/waypoints_file_path","waypoints/fangz1.yaml");
 indooruav_waypoint::WaypointTracker t;
 t.staged_waypoints_.clear();t.waypoints_.clear();t.staged_waypoints_.resize(6);t.waypoints_.resize(2);
 for(size_t i=0;i<6;++i){t.staged_waypoints_[i].source_index=i;t.staged_waypoints_[i].x_m=i;}
 t.waypoints_[0]=t.staged_waypoints_[0];t.waypoints_[1]=t.staged_waypoints_[5];
 t.enter_source_index_=2;t.exit_source_index_=4;t.observable_boundaries_=true;
 t.latest_odometry_.header.frame_id="world";t.latest_odometry_.child_frame_id="base";
 t.latest_odometry_.pose.pose.orientation.w=1;t.has_odometry_=true;
 t.BeginCruiseObservation("test-task",{});
 ck(t.ActiveRoute().size()==6,"production detour must preserve all original candidate points without injected framework");

 using Request=indooruav_avoidance::DetourRequest;
 using Result=indooruav_avoidance::DetourResult;
 using Tracker=indooruav_waypoint::WaypointTracker;
 unsigned checks=1;
 const auto check=[&](bool value,const char* reason){++checks;ck(value,reason);};
 double clock=100;
 const auto base=clock;
 const auto tick=[&](double dt){clock+=dt;ros::Time::setNow(ros::Time(clock));t.latest_odometry_stamp_=ros::Time(clock);t.latest_odometry_.header.stamp=ros::Time(clock);};
 tick(0);
 const auto setup=[&](){
   t.ResetDetour();t.latest_odometry_.header.frame_id="world";t.latest_odometry_.child_frame_id="base";
   t.latest_odometry_.pose.pose.orientation={};t.latest_odometry_.pose.pose.orientation.w=1;
   t.latest_odometry_.header.stamp=ros::Time(clock);t.latest_odometry_.twist.twist={};t.current_index_=3;t.EnterRunningLocked();
   t.cruise_progress_.Begin(2,4,{});
   t.cruise_progress_.ObserveTarget(2,true,0,0,.15,.15);
   for(auto& p:t.staged_waypoints_)p.z_m=5;
   for(auto& p:t.mission_waypoints_)p.z_m=5;
   t.latest_odometry_.pose.pose.position.x=2;
   t.latest_odometry_.pose.pose.position.y=0;
   t.latest_odometry_.pose.pose.position.z=5;
   t.latest_odometry_stamp_=ros::Time(clock);
   t.detour_odometry_rejected_=false;  // The fixture installs a fresh, valid sample.
   t.RequestDetour(Request::TRACK);
 };
 const auto deliver=[&](std::uint8_t status,unsigned offset=0,
                        std::vector<geometry_msgs::Point> goals={},const std::string& sender="/forward_detour",bool settle=true,bool advance_sample=true,
                        const std::string& reason={}){
   if (settle && t.detour_stopping_) {
     geometry_msgs::Twist stop;
     for (int sample=0;sample<3;++sample) {
       tick(.045);t.DetourControl(ros::Time(clock),&stop);
     }
   }
   const auto q=t.detour_request_;
   if (advance_sample) tick(.02);
   else {clock+=.02;ros::Time::setNow(ros::Time(clock));}
   auto r=boost::make_shared<Result>();
   r->task_id=q.task_id;r->run_revision=q.run_revision;r->route_revision=q.route_revision;
   r->path_version=q.path_version;r->request_id=q.request_id;r->segment_index=q.segment_index;r->stage=q.stage;
   r->header.frame_id=q.header.frame_id;
   r->header.stamp=ros::Time(clock);r->source_stamp=ros::Time(clock-.005);
   r->valid_until=ros::Time(clock+.2);r->status=status;r->rejoin_offset=offset;r->goals=goals;r->reason=reason;
   auto headers=boost::make_shared<ros::M_string>();(*headers)["callerid"]=sender;
   t.DetourResult(ros::MessageEvent<Result const>(r,headers,ros::Time(clock)));
 };
 const auto point=[](double x,double y,double z){geometry_msgs::Point p;p.x=x;p.y=y;p.z=z;return p;};
 const auto send_clock_result=[&](double stamp,double source,double valid_until,
                                   const std::string& task,const std::string& sender,std::uint8_t status,
                                   const std::string& frame="",std::uint32_t rejoin_offset=0,
                                   const std::string& reason={}){
   const auto q=t.detour_request_;
   auto r=boost::make_shared<Result>();
   r->task_id=task;r->run_revision=q.run_revision;r->route_revision=q.route_revision;
   r->path_version=q.path_version;r->request_id=q.request_id;r->segment_index=q.segment_index;r->stage=q.stage;
   r->header.stamp=ros::Time(stamp);r->header.frame_id=frame;r->source_stamp=ros::Time(source);
   r->valid_until=ros::Time(valid_until);r->status=status;r->rejoin_offset=rejoin_offset;r->reason=reason;
   auto headers=boost::make_shared<ros::M_string>();(*headers)["callerid"]=sender;
   t.DetourResult(ros::MessageEvent<Result const>(r,headers,ros::Time(clock)));
 };
 const auto clock_reply=[&](double future,double lease=.20){
   send_clock_result(clock+future,clock-.005,clock+lease,t.task_id_,"/forward_detour",Result::CLEAR);
 };
 geometry_msgs::Twist clock_cmd;
 setup();tick(.02);clock_reply(.003);
 check(!t.detour_human_&&!t.detour_have_result_&&t.DetourControl(ros::Time(clock),&clock_cmd)&&
       clock_cmd.linear.x==0,"3 ms future TRACK must wait without clearance or human pause");
 tick(.004);
 check(!t.DetourControl(ros::Time(clock),&clock_cmd)&&t.detour_have_result_&&!t.detour_human_,
       "clock catch-up must accept the same live TRACK result");
 setup();tick(.02);clock_reply(.003,.006);tick(.008);
 check(t.DetourControl(ros::Time(clock),&clock_cmd)&&t.detour_human_&&!t.detour_have_result_,
       "result expired while waiting must never authorize motion");
 std::cout<<"PASS expired permit while waiting never authorizes motion\n";
 setup();tick(.02);clock_reply(.003,.006);
 const auto lease_deadline=t.deferred_detour_deadline_;
 const auto refreshed_expiry=ros::Time(clock+.12);
 clock_reply(.003,.12);
 check(t.deferred_detour_result_&&t.deferred_detour_result_->valid_until==refreshed_expiry&&
       t.deferred_detour_deadline_==lease_deadline&&!t.detour_human_&&!t.detour_have_result_&&
       t.DetourControl(ros::Time(clock),&clock_cmd)&&clock_cmd.linear.x==0,
       "lease-only TRACK refresh must preserve the original wait and hold before catch-up");
 tick(.008);
 check(!t.DetourControl(ros::Time(clock),&clock_cmd)&&t.detour_have_result_&&!t.detour_human_&&
       t.detour_result_.valid_until==refreshed_expiry,
       "TRACK catch-up must apply the refreshed expiry after the original expiry passed");

 setup();tick(.02);clock_reply(.003,.006);clock_reply(.003,t.detour_source_age_+.05);
 check(t.detour_human_&&!t.deferred_detour_result_&&!t.detour_have_result_,
       "lease-only refresh beyond the source age budget must be rejected");
 setup();tick(.02);clock_reply(.003,.006);t.deferred_detour_deadline_=ros::SteadyTime::now();
 clock_reply(.003,.12);
 check(t.detour_human_&&!t.deferred_detour_result_&&!t.detour_have_result_,
       "lease-only refresh must not survive the original steady wait deadline");

 setup();tick(.02);clock_reply(.003,.006);clock_reply(.004,.12);
 check(t.detour_human_&&!t.deferred_detour_result_,
       "changed publication stamp is not a lease-only refresh");
 setup();tick(.02);clock_reply(.003,.006);
 send_clock_result(clock+.003,clock-.010,clock+.12,t.task_id_,"/forward_detour",Result::CLEAR);
 check(t.detour_human_&&!t.deferred_detour_result_,
       "regressed source stamp is not a lease-only refresh");
 setup();tick(.02);clock_reply(.003,.006);
 send_clock_result(clock+.003,clock-.005,clock+.12,t.task_id_,"/forward_detour",Result::CLEAR,"other");
 check(t.detour_human_&&!t.deferred_detour_result_,
       "changed frame is not a lease-only refresh");
 setup();tick(.02);clock_reply(.003,.006);
 send_clock_result(clock+.003,clock-.005,clock+.12,t.task_id_,"/forward_detour",Result::CLEAR,"",1);
 check(t.detour_human_&&!t.deferred_detour_result_,
       "changed rejoin offset is not a lease-only refresh");

 setup();tick(.02);
 send_clock_result(clock+.003,clock-.005,clock+.20,"different-task","/forward_detour",Result::CLEAR);
 send_clock_result(clock+.003,clock-.005,clock+.20,t.task_id_,"/wrong_detector",Result::CLEAR);
 tick(.004);
 check(t.DetourControl(ros::Time(clock),&clock_cmd)&&!t.detour_human_&&!t.detour_have_result_,
       "wrong task and wrong publisher remain ignored after catch-up");
 setup();tick(.02);clock_reply(.003);t.RequestDetour(Request::TRACK);tick(.004);
 check(t.DetourControl(ros::Time(clock),&clock_cmd)&&!t.detour_human_&&!t.detour_have_result_,
       "new request must discard the prior queued result");
 setup();deliver(Result::CLEAR);tick(.02);clock_reply(.003);
 check(t.DetourControl(ros::Time(clock),&clock_cmd)&&clock_cmd.linear.x==0,
       "a queued result must hold even when prior clearance has time remaining");
 tick(.004);
 check(!t.DetourControl(ros::Time(clock),&clock_cmd)&&!t.detour_human_,"fresh TRACK returns after catch-up");
 setup();tick(.02);clock_reply(.05);
 check(t.detour_human_&&!t.detour_have_result_,"far future TRACK must still be rejected");
 clock=base+.40;ros::Time::setNow(ros::Time(clock));setup();tick(.02);clock_reply(.003);
 clock=base+.42;ros::Time::setNow(ros::Time(clock));t.deferred_detour_deadline_=ros::SteadyTime::now();
 check(t.DetourControl(ros::Time(clock),&clock_cmd)&&t.detour_human_&&!t.detour_have_result_,
       "no catch-up before steady deadline holds and reports human pause");
 clock=base+.60;ros::Time::setNow(ros::Time(clock));setup();tick(.02);clock_reply(.003);
 clock=base+.62;ros::Time::setNow(ros::Time(clock));t.deferred_detour_deadline_=ros::SteadyTime::now();
 clock=base+.624;ros::Time::setNow(ros::Time(clock));
 check(!t.DetourControl(ros::Time(clock),&clock_cmd)&&!t.detour_human_&&t.detour_have_result_,
       "catch-up before the steady deadline check applies the queued result without a human pause");
 clock=base+.80;ros::Time::setNow(ros::Time(clock));setup();tick(.02);clock_reply(.003,.30);
 clock=base+.82;ros::Time::setNow(ros::Time(clock));
 const auto queued_expiry=t.deferred_detour_result_?t.deferred_detour_result_->valid_until:ros::Time{};
 t.deferred_detour_deadline_=ros::SteadyTime::now();
 clock=base+.824;ros::Time::setNow(ros::Time(clock));
 check(!t.detour_human_&&t.deferred_detour_result_&&
       queued_expiry==t.deferred_detour_result_->valid_until&&queued_expiry>ros::Time(base+.84),
       "a queued permit keeps its publication expiry while the ROS clock is behind");
 clock=base+1.00;ros::Time::setNow(ros::Time(clock));setup();tick(.02);clock_reply(.003);
 clock=base+1.02;ros::Time::setNow(ros::Time(clock));t.deferred_detour_deadline_=ros::SteadyTime::now();
 send_clock_result(clock+.004,clock-.005,clock+.12,t.task_id_,"/forward_detour",Result::CLEAR);
 check(t.detour_human_&&!t.deferred_detour_result_,
       "a result still ahead of ROS time past the steady deadline remains a catch-up timeout");
 clock=base+1.20;ros::Time::setNow(ros::Time(clock));setup();tick(.02);
 // 唯一一份排队许可，授权窗口比发布时间戳更短，追上时钟时已经过期。
 send_clock_result(clock+.001,clock-.005,clock+.002,t.task_id_,"/forward_detour",Result::CLEAR);
 t.deferred_detour_deadline_=ros::SteadyTime::now();
 clock=base+1.2221;ros::Time::setNow(ros::Time(clock));
 check(t.DetourControl(ros::Time(clock),&clock_cmd)&&t.detour_human_&&!t.detour_have_result_&&
       clock_cmd.linear.x==0&&clock_cmd.linear.y==0&&clock_cmd.linear.z==0,
       "a queued permit that expired before catch-up holds zero and pauses");
 std::cout<<"PASS catch-up decided before the steady catch-up deadline\n";
 setup();tick(.02); send_clock_result(clock+.003,clock-.005,clock+.20,t.task_id_,"/forward_detour",Result::BLOCKED);
 tick(.004);
 check(t.DetourControl(ros::Time(clock),&clock_cmd)&&t.detour_request_.action==Request::PLAN&&
       !t.detour_have_result_,"held obstacle result still starts PLAN after catch-up");
 setup();tick(.02);clock_reply(.003);t.EnterPausedLocked();tick(.004);
 check(!t.deferred_detour_result_&&!t.detour_have_result_,"operator pause cancels a queued result");
 // ---- 绕行检测结果接收：重复、更新、乱序、重放、冲突 ----
 {
  const auto send=[](Tracker& tracker,double clock,double stamp,double source,double valid_until,
                     unsigned status,const std::vector<geometry_msgs::Point>& goals,unsigned rejoin,
                     const char* frame,long request_delta){
    const auto q=tracker.detour_request_;
    auto r=boost::make_shared<Result>();
    r->task_id=q.task_id;r->run_revision=q.run_revision;r->route_revision=q.route_revision;
    r->path_version=q.path_version;r->request_id=q.request_id+request_delta;
    r->segment_index=q.segment_index;r->stage=q.stage;
    r->header.stamp=ros::Time(stamp);r->header.frame_id=frame;
    r->source_stamp=ros::Time(source);r->valid_until=ros::Time(valid_until);
    r->status=status;r->rejoin_offset=rejoin;r->goals=goals;
    auto headers=boost::make_shared<ros::M_string>();(*headers)["callerid"]="/forward_detour";
    tracker.DetourResult(ros::MessageEvent<Result const>(r,headers,ros::Time(clock)));
  };
  const std::vector<geometry_msgs::Point> none;
  const auto deliver=[&](double stamp,double source,double valid_until,unsigned status,
                         const std::vector<geometry_msgs::Point>& goals,unsigned rejoin=0,
                         const char* frame="",long delta=0) {
    send(t,clock,stamp,source,valid_until,status,goals,rejoin,frame,delta);
  };

  // VERIFY 连续两份正常 CLEAR：前者挂起，后者在其到期瞬间到达。
  setup();tick(.02);t.detour_request_.action=Request::VERIFY;
  deliver(clock+.003,clock-.005,clock+.20,Result::CLEAR,none);
  check(t.deferred_detour_result_&&!t.detour_human_,"VERIFY CLEAR ahead of the clock is queued");
  {
    const auto held=t.deferred_detour_deadline_;
    tick(.004);
    const auto expiry=ros::Time(clock+.20);
    deliver(clock+.002,clock-.002,expiry.toSec(),Result::CLEAR,none);
    check(!t.detour_human_&&t.deferred_detour_result_&&
          t.deferred_detour_result_->header.stamp==ros::Time(clock+.002)&&
          t.deferred_detour_deadline_==held&&!t.detour_have_result_,
          "a newer VERIFY CLEAR replaces the queued one and keeps the original wait");
    tick(.003);
    t.DetourControl(ros::Time(clock),&clock_cmd);
    check(t.detour_have_result_&&!t.detour_human_&&t.detour_result_.valid_until==expiry,
          "VERIFY catch-up applies the newest CLEAR once the clock reaches it");
  }

  // 待处理已到期、新结果自身也已到期：直接按正常通道消费，不判冲突。
  setup();tick(.02);t.detour_request_.action=Request::VERIFY;
  deliver(clock+.003,clock-.005,clock+.20,Result::CLEAR,none);
  tick(.004);
  deliver(clock-.0005,clock-.003,clock+.20,Result::CLEAR,none);
  check(!t.deferred_detour_result_&&t.detour_have_result_&&!t.detour_human_,
        "a due result supersedes a due queued one without a conflict");

  // 完全重复：忽略，且不延长等待。
  setup();tick(.02);
  deliver(clock+.003,clock-.005,clock+.20,Result::CLEAR,none);
  {
    const auto held=t.deferred_detour_deadline_;
    deliver(clock+.003,clock-.005,clock+.20,Result::CLEAR,none);
    check(t.deferred_detour_result_&&t.deferred_detour_deadline_==held&&!t.detour_human_,
          "an exact duplicate is ignored and never extends the wait");
  }

  // 旧结果重放与乱序：既不覆盖也不判冲突。
  setup();tick(.02);
  deliver(clock+.003,clock-.005,clock+.20,Result::CLEAR,none);
  {
    const auto held=t.deferred_detour_result_->header.stamp;
    deliver(clock+.001,clock-.008,clock+.20,Result::CLEAR,none);
    check(!t.detour_human_&&t.deferred_detour_result_&&
          t.deferred_detour_result_->header.stamp==held,
          "a replayed older result neither overwrites nor fails the mission");
  }

  // 等待期间收到障碍：立即撤销待处理许可，交回原有停止与状态转换。
  setup();tick(.02);
  deliver(clock+.003,clock-.005,clock+.20,Result::CLEAR,none);
  deliver(clock,clock-.004,clock+.20,Result::BLOCKED,none);
  check(!t.deferred_detour_result_&&!t.detour_human_&&t.detour_request_.action==Request::PLAN,
        "an obstacle revokes the queued permit and starts the ordinary stop transition");

  // 等待期间收到无效结果：不得授权运动。
  setup();tick(.02);
  deliver(clock+.003,clock-.005,clock+.20,Result::CLEAR,none);
  deliver(clock,clock-.004,clock+.20,Result::INVALID,none);
  check(!t.deferred_detour_result_&&t.detour_human_&&!t.detour_have_result_,
        "an invalid result revokes the queued permit without authorizing motion");

  // 其他请求的结果在身份校验处就被隔离，不进入冲突判定。
  setup();tick(.02);
  deliver(clock+.003,clock-.005,clock+.20,Result::CLEAR,none);
  {
    const auto held=t.deferred_detour_result_->header.stamp;
    deliver(clock+.005,clock-.001,clock+.20,Result::CLEAR,none,0,"",1);
    check(!t.detour_human_&&t.deferred_detour_result_&&
          t.deferred_detour_result_->header.stamp==held,
          "a result for another request is isolated before any conflict logic");
  }

  // 新结果仍在未来且已越过原始稳态截止：不得借更新延长等待。
  setup();tick(.02);
  deliver(clock+.003,clock-.005,clock+.20,Result::CLEAR,none);
  t.deferred_detour_deadline_=ros::SteadyTime::now();
  deliver(clock+.006,clock-.001,clock+.20,Result::CLEAR,none);
  check(t.detour_human_&&!t.deferred_detour_result_,
        "a wait that keeps slipping still trips the catch-up timeout");

  // 连续更新不得无限延长等待截止。
  setup();tick(.02);
  deliver(clock+.003,clock-.005,clock+.20,Result::CLEAR,none);
  {
    const auto held=t.deferred_detour_deadline_;
    bool kept=!t.detour_human_;
    for(int cycle=1;cycle<=20;++cycle) {
      const double step=.0005*cycle;
      deliver(clock+.003+step,clock-.005+step,clock+.20+step,Result::CLEAR,none);
      kept=kept&&t.deferred_detour_deadline_==held&&!t.detour_human_;
    }
    check(kept,"repeated updates never extend the original catch-up deadline");
  }

  // 连续爬升：起升点与净空上限随实测推进而变，仍属同一请求的正常更新。
  const std::vector<geometry_msgs::Point> column_low{point(0,0,1),point(0,0,2)};
  const std::vector<geometry_msgs::Point> column_high{point(.05,0,1.2),point(.05,0,2.4)};
  setup();tick(.02);t.detour_request_.action=Request::ASCEND;t.detour_cap_=5.;
  deliver(clock+.003,clock-.005,clock+.20,Result::ASCENT_CLEAR,column_low);
  check(t.deferred_detour_result_&&!t.detour_human_,"ASCENT_CLEAR ahead of the clock is queued");
  {
    const auto held=t.deferred_detour_deadline_;
    deliver(clock+.005,clock-.004,clock+.20,Result::ASCENT_CLEAR,column_high);
    check(!t.detour_human_&&t.deferred_detour_result_&&
          t.deferred_detour_result_->goals.size()==2&&
          t.deferred_detour_result_->goals.back().z==2.4&&
          t.deferred_detour_deadline_==held,
          "a climbing ASCENT_CLEAR updates its column while the wait is preserved");
  }
  setup();tick(.02);t.detour_request_.action=Request::ASCEND;t.detour_cap_=5.;
  deliver(clock+.003,clock-.005,clock+.20,Result::ASCENT_CLEAR,column_low);
  deliver(clock+.005,clock-.004,clock+.20,Result::ASCENT_CLEAR,
          std::vector<geometry_msgs::Point>{point(0,0,1),point(0,0,6)});
  check(t.detour_human_&&!t.deferred_detour_result_,
        "an ASCENT_CLEAR beyond the certified cap stays a conflict");

  // 已过期的新结果不得覆盖仍然有效的待处理许可。
  setup();tick(.02);
  deliver(clock+.003,clock-.005,clock+.20,Result::CLEAR,none);
  {
    const auto held=t.deferred_detour_result_->header.stamp;
    deliver(clock+.005,clock-.004,clock-.010,Result::CLEAR,none);
    check(!t.detour_human_&&t.deferred_detour_result_&&
          t.deferred_detour_result_->header.stamp==held,
          "an already expired result cannot replace a valid queued permit");
  }

  // 规划几何在同一次请求内发生变化：必须重新核验，保留冲突保护。
  setup();tick(.02);t.detour_request_.action=Request::PLAN;
  deliver(clock+.003,clock-.005,clock+.20,Result::PLAN_READY,
          std::vector<geometry_msgs::Point>{point(0,0,1),point(.5,0,1)});
  deliver(clock+.005,clock-.004,clock+.20,Result::PLAN_READY,
          std::vector<geometry_msgs::Point>{point(0,0,1),point(.9,0,1)});
  check(t.detour_human_&&!t.deferred_detour_result_,
        "changed plan geometry must be re-verified instead of silently replaced");
  std::cout<<"PASS detour result receive, update, replay and conflict policy\n";
 }

 // Source validity must gate ordinary TRACK output, before any branch exists.
 geometry_msgs::Twist source_cmd;
 const auto source_fault=[&](const char* reason){
   source_cmd={};check(t.DetourControl(ros::Time(clock),&source_cmd)&&t.detour_human_&&
     !t.detour_have_result_&&source_cmd.linear.x==0&&source_cmd.linear.z==0,reason);
 };
 const auto control_without_pose=[&](double elapsed) {
   clock+=elapsed;
   ros::Time::setNow(ros::Time(clock));
   t.RunControlStep(ros::Time(clock));
 };
 const auto expect_stale_track=[&]() {
   check(!t.detour_human_&&t.detour_have_result_&&t.last_control_time_==ros::Time(clock),
         "stale TRACK may continue only within the grace and with its existing permit");
 };
 setup();deliver(Result::CLEAR);
 t.phase_=Tracker::Phase::PHASE_MOVE;
 t.last_control_time_=ros::Time(clock-.02);
 t.latest_odometry_stamp_=t.latest_odometry_.header.stamp=ros::Time(clock)-ros::Duration(.30);
 control_without_pose(0);expect_stale_track();
 for(int cycle=0;cycle<4;++cycle) {
   control_without_pose(.02);expect_stale_track();
   check(t.xy_vx_limiter_.GetVelocity()>0,"valid TRACK permit keeps horizontal motion on the four stale ticks");
 }
 auto late=boost::make_shared<nav_msgs::Odometry>(t.latest_odometry_);
 late->header.stamp+=ros::Duration(.005);
 const auto retained_stamp=t.latest_odometry_.header.stamp;
 t.IngestOdometryLocked(late,false,"",{});
 check(!t.detour_human_&&t.latest_odometry_.header.stamp==retained_stamp,
       "a late incoming pose neither pauses nor replaces the last accepted pose");
 control_without_pose(.02);
 check(t.detour_human_&&!t.detour_have_result_&&t.last_control_time_.isZero(),
       "the fifth consecutive stale control tick revokes the permit and stops");

 setup();deliver(Result::CLEAR);
 t.latest_odometry_.header.stamp=ros::Time(clock-.31);
 for(int cycle=0;cycle<4;++cycle) {
   control_without_pose(.01);expect_stale_track();
 }
 auto recovered=boost::make_shared<nav_msgs::Odometry>(t.latest_odometry_);
 recovered->header.stamp=ros::Time(clock);
 t.IngestOdometryLocked(recovered,false,"",{});
 // Start a second timeout without rolling the accepted source clock backward.
 clock+=.32;ros::Time::setNow(ros::Time(clock));
 send_clock_result(clock,clock-.005,clock+.20,t.task_id_,"/forward_detour",Result::CLEAR);
 for(int cycle=0;cycle<4;++cycle) {
   control_without_pose(.01);expect_stale_track();
 }

setup();deliver(Result::CLEAR);
tick(0);
t.detour_result_.valid_until=ros::Time(clock);
{
  // 许可过期不再等同于任务失败：先零速守候并保留原许可，持续不恢复才人工暂停。
  geometry_msgs::Twist wait_cmd;
  check(t.DetourControl(ros::Time(clock),&wait_cmd)&&!t.detour_human_&&
    wait_cmd.linear.x==0&&wait_cmd.linear.y==0&&wait_cmd.linear.z==0,
    "an expired detour permit authorizes no motion and does not fail the mission");
  check(t.detour_have_result_&&t.detour_result_.valid_until==ros::Time(clock)&&
    !t.detour_evidence_lost_at_.isZero(),
    "an expired permit is neither extended nor revoked during the safe wait");
  int waited=0;
  while(!t.detour_human_&&waited<200) {
    clock+=.02;ros::Time::setNow(ros::Time(clock));tick(0);
    wait_cmd={};
    t.DetourControl(ros::Time(clock),&wait_cmd);
    ++waited;
  }
  check(t.detour_human_&&waited*.02<=t.detour_reply_timeout_+.05,
    "a permit that never recovers still pauses instead of waiting forever");
  std::cout<<"PASS expired permit waits for revalidation instead of pausing\n";
}

 const std::string stale_pause_param=
     "/indooruav_waypoint/waypoint_tracker/parameters/detour_pause_on_stale_odometry";
 ros::param::set(stale_pause_param,false);
 t.LoadParameters(t.pnh_);
 setup();deliver(Result::CLEAR);
 t.phase_=Tracker::Phase::PHASE_MOVE;
 t.last_control_time_=ros::Time(clock-.02);
 t.latest_odometry_stamp_=t.latest_odometry_.header.stamp=ros::Time(clock-.31);
 for(int cycle=0;cycle<7;++cycle) {
   control_without_pose(.02);expect_stale_track();
   check(t.xy_vx_limiter_.GetVelocity()>0,"disabled stale pause preserves motion under a valid TRACK permit");
 }
 t.detour_result_.valid_until=ros::Time(clock);
 {
   // 关闭陈旧暂停也不等于延长许可：过期许可只能零速守候。
   geometry_msgs::Twist expired_cmd;
   check(t.DetourControl(ros::Time(clock),&expired_cmd)&&!t.detour_human_&&
     expired_cmd.linear.x==0&&expired_cmd.linear.y==0&&expired_cmd.linear.z==0&&
     t.detour_result_.valid_until==ros::Time(clock),
     "disabled stale pause cannot extend a detour permit");
 }
 setup();deliver(Result::CLEAR);
 t.latest_odometry_stamp_=t.latest_odometry_.header.stamp=ros::Time(clock-.31);
 t.latest_odometry_.header.frame_id="other";
 source_fault("disabled stale pause still rejects an invalid pose immediately");
 ros::param::del(stale_pause_param);
 t.LoadParameters(t.pnh_);

 setup();deliver(Result::CLEAR);t.latest_odometry_.header.stamp=ros::Time(clock+.01);
 source_fault("future original source stamp revokes TRACK clearance");
 setup();deliver(Result::CLEAR);t.latest_odometry_.header.frame_id="other";
 source_fault("changed parent frame revokes TRACK clearance");
 setup();deliver(Result::CLEAR);t.latest_odometry_.child_frame_id="other";
 source_fault("changed child frame revokes TRACK clearance");
 setup();deliver(Result::CLEAR);t.latest_odometry_.pose.pose.orientation.w=0;
 source_fault("invalid orientation revokes TRACK clearance");
 setup();deliver(Result::CLEAR);t.latest_odometry_.pose.pose.orientation.x=std::numeric_limits<double>::quiet_NaN();
 source_fault("nonfinite orientation revokes TRACK clearance");
 setup();deliver(Result::CLEAR);source_cmd={};
 check(!t.DetourControl(ros::Time(clock),&source_cmd)&&!t.DetourControl(ros::Time(clock),&source_cmd),
       "repeated control ticks may reuse a fresh source sample");
 tick(.01);t.latest_odometry_.header.stamp=ros::Time(clock-.02);
 source_fault("source rollback between control ticks revokes TRACK clearance");
 setup();deliver(Result::CLEAR);
 auto odom=boost::make_shared<nav_msgs::Odometry>(t.latest_odometry_);
 tick(.01);odom->header.stamp=ros::Time(clock);t.IngestOdometryLocked(odom,false,"",{});
 const auto receipt=t.latest_odometry_stamp_;
 clock+=.01;ros::Time::setNow(ros::Time(clock));t.IngestOdometryLocked(odom,false,"",{});
 check(t.latest_odometry_stamp_==receipt&&!t.detour_human_,"identical replay cannot renew original receipt lease");
 odom->pose.pose.position.x+=.1;t.IngestOdometryLocked(odom,false,"",{});
 source_fault("changed duplicate source callback revokes clearance");
 setup();deliver(Result::BLOCKED);
 t.latest_odometry_.twist.twist.linear.x=.2;
 deliver(Result::PLAN_READY,0,{point(2,1,5),point(3,0,5)},"/forward_detour",false);
 check(!t.detour_branch_,"PLAN cannot bind before measured physical stop");
 geometry_msgs::Twist held;
 tick(.045);t.DetourControl(ros::Time(clock),&held);
 check(t.detour_stopping_&&t.detour_request_.header.stamp.isZero()&&held.linear.x==0,
       "moving measurement holds zero and does not publish planning authority");
 t.latest_odometry_.twist.twist={};
 tick(.045);t.DetourControl(ros::Time(clock),&held);
 check(t.detour_stopping_,"one stable source sample cannot prove physical stop");
 t.DetourControl(ros::Time(clock),&held);
 check(t.detour_stopping_,"duplicate source stamp cannot count as second stationary sample");
 const auto old_barrier=t.detour_request_.not_before;
 tick(.045);t.DetourControl(ros::Time(clock),&held);
 check(!t.detour_stopping_&&t.detour_request_.not_before>old_barrier,
       "two distinct post-zero stable samples set a newer scan barrier");
 setup();deliver(Result::BLOCKED);
 for (int i=0;i<4;++i) {
   t.latest_odometry_.pose.pose.position.x+=.02;
   tick(.045);t.DetourControl(ros::Time(clock),&held);
 }
 check(t.detour_stopping_,"pose-only odometry with default zero twist cannot authorize a moving aircraft");
 setup();
 check(t.detour_request_.candidates.size()==2,"candidates include current through roof boundary only");
 deliver(Result::CLEAR,0,{},"/spoof");
 check(!t.detour_have_result_,"spoofed sender cannot authorize original output");
 deliver(Result::BLOCKED);
 check(t.detour_request_.action==Request::PLAN,"blocked original stops before autonomous planning");
 check(!t.detour_have_result_,"blocked original clear lease revoked");
 // The later qualified scan may have a small constant altitude difference.
 deliver(Result::PLAN_READY,1,{point(2,1,5.001),point(4,1,5.001),point(4,0,5.001)});
 check(t.detour_branch_&&t.current_index_==3,"binding branch never advances original cursor");
 check(t.detour_request_.action==Request::VERIFY,"bound plan requires fresh stopped-pose verification");
 deliver(Result::CLEAR);
 t.last_control_time_=ros::Time(clock-.02);
 geometry_msgs::Twist cmd;
 check(t.DetourControl(ros::Time(clock),&cmd),"branch owns original publisher control");
 check(cmd.linear.z==0&&cmd.angular.z==0,"roof temporary has exact zero Z and yaw");
 t.latest_odometry_.pose.pose.position=point(2,1,5);
 tick(.02);cmd={};t.DetourControl(ros::Time(clock),&cmd);
 check(t.current_index_==3&&t.detour_goal_==1,"intermediate goal preserves original cursor");
 check(t.detour_request_.not_before==ros::Time(clock),"new leg requires post-stop evidence");
 deliver(Result::CLEAR);
 t.latest_odometry_.pose.pose.position=point(4,1,5);tick(.02);cmd={};t.DetourControl(ros::Time(clock),&cmd);
 check(t.detour_request_.handoff&&t.detour_request_.rejoin_offset==1,"final roof verification binds selected original target");
 deliver(Result::CLEAR);
 t.latest_odometry_.pose.pose.position=point(4,0,5);tick(.02);cmd={};t.DetourControl(ros::Time(clock),&cmd);
 check(t.current_index_==4&&!t.detour_branch_,"only completed XY rejoin commits selected original cursor");
 check(!t.stop_action_pending_&&t.cruise_progress_.stage()==indooruav_waypoint::RouteStage::RoofCruise,
       "temporary rejoin does not fire original photo or stage transition");
 // XY handback still requires strict original XYZ before any original side effect.
 setup();t.mission_waypoints_[3].z_m=5.4;
 deliver(Result::BLOCKED);deliver(Result::PLAN_READY,0,{point(3,0,5)});
 deliver(Result::CLEAR);
 t.latest_odometry_.pose.pose.position=point(3,0,5);tick(.02);cmd={};t.DetourControl(ros::Time(clock),&cmd);
 deliver(Result::CLEAR);
 t.RunControlStep(ros::Time(clock));
 check(t.current_index_==3&&t.detour_rejoined_,"XY temporary handback cannot prematurely arrive at original with Z error");
 t.latest_odometry_.pose.pose.position.z=5.4;tick(.02);t.RunControlStep(ros::Time(clock));
 check(t.current_index_==4&&!t.detour_rejoined_,"ordinary strict XYZ arrival commits original target after handback");
 // Actual partial branch samples, rather than unflown planned goals, define retreat.
 setup();deliver(Result::BLOCKED);deliver(Result::PLAN_READY,0,{point(2,1,5),point(3,0,5)});
 deliver(Result::CLEAR);
 t.latest_odometry_.pose.pose.position=point(2,.4,5);tick(.02);cmd={};t.DetourControl(ros::Time(clock),&cmd);
 t.EnterPausedLocked();
 check(t.DetourReturn(),"paused partial roof branch accepts verified retreat");
 check(!t.reverse_&&t.state_==Tracker::State::RUNNING,"retreat keeps original route upstream forward");
 check(t.detour_request_.retreat&&t.detour_request_.action==Request::VERIFY,"retreat uses distinct verification intent");
 deliver(Result::CLEAR);
 check(t.detour_goals_.back().x==2&&t.detour_goals_.back().y==0,"retreat ends at actual entry pose");
 check(t.detour_goals_.front().y==.4,"retreat begins at actual flown position");
 // An invalid odometry callback can precede the asynchronous Core pause.
 setup();deliver(Result::BLOCKED);deliver(Result::PLAN_READY,0,{point(2,1,5),point(3,0,5)});
 deliver(Result::CLEAR);
 auto displaced=boost::make_shared<nav_msgs::Odometry>(t.latest_odometry_);
 clock+=.045;ros::Time::setNow(ros::Time(clock));displaced->header.stamp=ros::Time(clock);
 displaced->pose.pose.position=point(2,.25,5);
 t.IngestOdometryLocked(displaced,false,"",{});
 auto wrong_frame=boost::make_shared<nav_msgs::Odometry>(*displaced);
 clock+=.045;ros::Time::setNow(ros::Time(clock));wrong_frame->header.stamp=ros::Time(clock);wrong_frame->header.frame_id="other";
 wrong_frame->pose.pose.position.y=42;
 t.IngestOdometryLocked(wrong_frame,false,"",{});
 check(t.detour_human_&&!t.detour_have_result_&&t.latest_odometry_.header.frame_id=="other",
       "rejected frame remains in the ingress snapshot until a fresh sample replaces it");
 t.EnterPausedLocked();
 clock+=.045;ros::Time::setNow(ros::Time(clock));displaced->header.stamp=ros::Time(clock);
 displaced->pose.pose.position.y=.29;
 t.IngestOdometryLocked(displaced,false,"",{});
 check(t.DetourReturn(),"fresh qualified position allows retreat after an invalid frame");
 deliver(Result::CLEAR);
 check(t.detour_request_.goals.size()==3 &&
       t.detour_request_.goals.front().y==.29 &&
       t.detour_request_.goals[1].y==.25 && t.detour_request_.goals.back().y==0,
       "paused and stopped retreat trace includes only accepted odometry samples");

 // A pose rejected at receipt cannot become admissible as ROS time advances.
 setup();deliver(Result::BLOCKED);deliver(Result::PLAN_READY,0,{point(2,1,5),point(3,0,5)});
 deliver(Result::CLEAR);
 clock+=.045;ros::Time::setNow(ros::Time(clock));
 auto future_pose=boost::make_shared<nav_msgs::Odometry>(t.latest_odometry_);
 future_pose->header.stamp=ros::Time(clock+.05);
 future_pose->pose.pose.position=point(2,42,5);
 t.IngestOdometryLocked(future_pose,false,"",{});
 check(t.detour_human_&&!t.detour_have_result_,"future source is rejected on arrival");
 clock+=.06;ros::Time::setNow(ros::Time(clock));
 const auto rejected_receipt=t.latest_odometry_stamp_;
 t.IngestOdometryLocked(future_pose,false,"",{});
 check(t.latest_odometry_stamp_==rejected_receipt,"replayed rejected sample cannot renew its receipt timestamp");
 t.EnterPausedLocked();
 check(!t.DetourReturn()&&t.state_==Tracker::State::PAUSED,
       "return stays paused until a different qualified sample replaces the rejected pose");
 clock+=.045;ros::Time::setNow(ros::Time(clock));
 auto healthy_pose=boost::make_shared<nav_msgs::Odometry>(*future_pose);
 healthy_pose->header.stamp=ros::Time(clock);healthy_pose->pose.pose.position=point(2,.29,5);
 t.IngestOdometryLocked(healthy_pose,false,"",{});
 check(t.DetourReturn(),"fresh accepted pose permits retreat verification");
 deliver(Result::CLEAR);
 check(t.detour_request_.goals.size()==2 && t.detour_request_.goals.front().y==.29 &&
       t.detour_request_.goals.back().y==0,
       "clock catch-up cannot insert a rejected future source in retreat VERIFY");

 // A fresh sample between initial rejection and replay must not erase it.
 setup();deliver(Result::BLOCKED);deliver(Result::PLAN_READY,0,{point(2,1,5),point(3,0,5)});
 deliver(Result::CLEAR);
 const double received=clock;
 const auto inject=[&](double at, double stamp, double y){
   clock=at;ros::Time::setNow(ros::Time(clock));
   auto sample=boost::make_shared<nav_msgs::Odometry>(t.latest_odometry_);
   sample->header.stamp=ros::Time(stamp);
   sample->pose.pose.position=point(2,y,5);
   t.IngestOdometryLocked(sample,false,"",{});
 };
 inject(received,received+.05,42);
 check(t.detour_odometry_rejected_&&t.detour_human_,"first future frame revokes detour motion");
 inject(received+.02,received+.02,.25);
 check(!t.detour_odometry_rejected_&&t.detour_trace_.back().y==.25,"intervening healthy frame is still accepted");
 inject(received+.06,received+.05,42);
 const bool replay_rejected_after_replacement=t.detour_odometry_rejected_;
 t.EnterPausedLocked();
 inject(received+.09,received+.09,.29);
 check(t.DetourReturn(),"a later qualified pose can start a new retreat verification");
 deliver(Result::CLEAR);
 check(replay_rejected_after_replacement&&t.detour_request_.goals.size()==3&&
       t.detour_request_.goals[0].y==.29&&t.detour_request_.goals[1].y==.25&&
       t.detour_request_.goals[2].y==0,
       "intervening healthy frame cannot admit replay into retreat VERIFY");

 // Independent rejections survive new good frames without blocking newer good input.
 setup();
 const double batch_start=clock;
 inject(batch_start,batch_start+.05,42);
 inject(batch_start+.005,batch_start+.07,43);
 inject(batch_start+.02,batch_start+.02,.25);
 check(!t.detour_odometry_rejected_,"a healthy source before two rejected future stamps still qualifies");
 inject(batch_start+.08,batch_start+.05,42);
 check(t.detour_odometry_rejected_,"first rejected stamp survives both another rejection and good input");
 inject(batch_start+.085,batch_start+.07,43);
 check(t.detour_odometry_rejected_,"second rejected stamp survives good input");
 inject(batch_start+.4,batch_start+.4,.29);
 check(!t.detour_odometry_rejected_&&t.detour_near_rejections_.ranges.empty(),
       "fresh recovery qualifies and expired rejection entries are reclaimed");

 // A burst of future stamps cannot evict still-replayable rejections.
 setup();
 const double burst_start=clock;
 for(unsigned i=0;i<65;++i)inject(burst_start,burst_start+.05+.001*i,42);
 check(t.detour_near_rejections_.ranges.size()==64,
       "rejected stamp burst has a bounded representation");
 inject(burst_start+.12,burst_start+.05,42);
 check(t.detour_odometry_rejected_,"overflow cannot discard protection against replay");
 inject(burst_start+.13,burst_start+.13,.29);
 check(!t.detour_odometry_rejected_,"a genuinely newer qualified sample can recover after overflow");
 inject(burst_start+.45,burst_start+.45,.29);
 check(t.detour_near_rejections_.ranges.empty(),"overflow guard retires after its newest stamp expires");
 auto far_future=boost::make_shared<nav_msgs::Odometry>(t.latest_odometry_);
 far_future->header.stamp=ros::Time(std::numeric_limits<std::uint32_t>::max(),0);
 t.IngestOdometryLocked(far_future,false,"",{});
 check(t.detour_odometry_rejected_,"distant future stamp is rejected without overflowing the age calculation");
 clock+=.02;inject(clock,clock,.29);
 check(!t.detour_odometry_rejected_,"distant future rejection does not block ordinary fresh timestamps");

 // Compress two timestamp populations without letting a far outlier block recovery.
 setup();
 const double mixed_start=clock;
 const auto max_source_second=std::numeric_limits<std::uint32_t>::max();
 inject(mixed_start,max_source_second,77);
 for(unsigned i=0;i<65;++i)inject(mixed_start,mixed_start+.05+.001*i,42);
 t.EnterPausedLocked();
 inject(mixed_start+.15,mixed_start+.15,.29);
 const bool prompt_recovery=!t.detour_odometry_rejected_;
 inject(mixed_start+.16,max_source_second,77);
 const bool outlier_replay_rejected=t.detour_odometry_rejected_;
 inject(mixed_start+1.,mixed_start+1.,.29);
 const bool fresh_after_second=!t.detour_odometry_rejected_;
 inject(mixed_start+10.,mixed_start+10.,.29);
 check(prompt_recovery&&outlier_replay_rejected&&fresh_after_second&&!t.detour_odometry_rejected_&&
       t.state_==Tracker::State::PAUSED&&!t.detour_have_result_,
       "far future rejection cannot poison ordinary recovery when the near rejection store compacts");

 // A distant outlier and a burst in the far store must leave the gap usable.
 setup();
 const double far_burst_start=clock;
 inject(far_burst_start,max_source_second,77);
 for(unsigned i=0;i<64;++i)inject(far_burst_start,far_burst_start+.310+.001*i,42);
 t.EnterPausedLocked();
 inject(far_burst_start+.15,far_burst_start+.15,.29);
 check(!t.detour_odometry_rejected_,"far burst leaves earlier qualified input usable");
 for(unsigned i=0;i<64;++i){
   inject(far_burst_start+.374,far_burst_start+.310+.001*i,42);
   check(t.detour_odometry_rejected_,"still-fresh far burst replay is rejected");
 }
 check(t.detour_far_rejections_.Contains(ros::Time(max_source_second,0)),
       "far burst compaction retains the distant rejected stamp");
 for(double elapsed : {.400,1.,10.}){
   inject(far_burst_start+elapsed,far_burst_start+elapsed,.29);
   check(t.DetourOdometryIsValid(ros::Time(clock)),
         "far burst compaction must not reject qualified odometry in the gap before the outlier");
   check(t.state_==Tracker::State::PAUSED&&!t.detour_have_result_&&t.current_index_==3,
         "qualified odometry after far burst does not resume flight or grant clearance");
 }

 check(!t.detour_far_rejections_.Contains(ros::Time(far_burst_start+.373))&&
       t.detour_far_rejections_.Contains(ros::Time(max_source_second,0)),
       "expired far burst ranges retire independently of the distant rejected stamp");

 // A reclaimed timestamp stays stale if ROS time rolls back.
 setup();deliver(Result::BLOCKED);deliver(Result::PLAN_READY,0,{point(2,1,5),point(3,0,5)});
 deliver(Result::CLEAR);
 const double rewind_start=clock;
 inject(rewind_start,rewind_start+.05,42);
 inject(rewind_start+.02,rewind_start+.02,.25);
 t.EnterPausedLocked();
 inject(rewind_start+.4,rewind_start+.01,77);
 check(t.detour_near_rejections_.ranges.empty(),"forward ROS time expires the rejected stamp");
 inject(rewind_start+.06,rewind_start+.05,42);
 const bool rolled_back_replay_rejected=t.detour_odometry_rejected_;
 const bool remained_paused=!t.DetourReturn()&&t.state_==Tracker::State::PAUSED&&!t.detour_have_result_;
 auto rewind_resume_request=boost::make_shared<std_srvs::Empty::Request const>();
 auto rewind_resume_response=boost::make_shared<std_srvs::Empty::Response>();
 auto rewind_resume_headers=boost::make_shared<ros::M_string>();
 ros::ServiceEvent<std_srvs::Empty::Request,std_srvs::Empty::Response> rewind_resume(
     rewind_resume_request,rewind_resume_response,rewind_resume_headers);
 check(!t.StartServiceCallback(rewind_resume)&&t.state_==Tracker::State::PAUSED,
       "operator Continue cannot resume while the detour input clock is rolled back");
 // If the old code accepted Return, pause it to inspect the subsequently frozen tail.
 if(t.state_!=Tracker::State::PAUSED)t.EnterPausedLocked();
 inject(rewind_start+.44,rewind_start+.44,.29);
 check(t.DetourReturn(),"qualified pose after clock recovery can initiate retreat verification");
 deliver(Result::CLEAR);
 check(rolled_back_replay_rejected&&remained_paused&&t.detour_request_.goals.size()==3&&
       t.detour_request_.goals[0].y==.29&&t.detour_request_.goals[1].y==.25&&
       t.detour_request_.goals[2].y==0,
       "ROS rewind after reclamation cannot re-admit a replay into retreat VERIFY");

 // Control ticks detect rollback even before the next Odometry callback.
 setup();deliver(Result::CLEAR);
 geometry_msgs::Twist rewind_command;
 const double control_at=clock;
 check(!t.DetourControl(ros::Time(clock),&rewind_command),"fresh original TRACK is eligible before rollback");
 clock=control_at-.05;ros::Time::setNow(ros::Time(clock));
 check(t.DetourControl(ros::Time(clock),&rewind_command)&&t.detour_odometry_rejected_&&
       !t.detour_have_result_&&rewind_command.linear.x==0,
       "control tick detects rollback without new odometry");
 clock=control_at+.02;ros::Time::setNow(ros::Time(clock));
 check(!t.DetourOdometryIsValid(ros::Time(clock)),"clock catch-up cannot renew the cached pose");
 inject(clock+.02,clock+.02,.29);
 check(!t.detour_odometry_rejected_&&!t.detour_have_result_,
       "new qualified pose recovers input without restoring movement permission");

 // PAUSED drift and coast after Return both belong to the reverse physical tail.
 setup();deliver(Result::BLOCKED);deliver(Result::PLAN_READY,0,{point(2,1,5),point(3,0,5)});
 deliver(Result::CLEAR);t.latest_odometry_.pose.pose.position=point(2,.3,5);tick(.02);
 t.DetourControl(ros::Time(clock),&held);t.EnterPausedLocked();
 t.latest_odometry_.pose.pose.position=point(2,.4,5);tick(.02);t.DetourControl(ros::Time(clock),&held);
 check(t.DetourReturn(),"Return accepts paused physical tail");
 const auto retreat_id=t.detour_request_.request_id;
 t.latest_odometry_.pose.pose.position=point(2,.5,5);tick(.045);t.DetourControl(ros::Time(clock),&held);
 check(t.DetourReturn()&&t.detour_request_.request_id==retreat_id,"repeated Return cannot reset stopping transaction");
 deliver(Result::CLEAR,0,{},"/forward_detour",false);
 check(t.detour_stopping_&&!t.detour_have_result_&&t.detour_request_.action==Request::VERIFY,
       "Return preparation keeps VERIFY intent but cannot accept a motion lease before settled");
 deliver(Result::CLEAR);
 check(t.detour_goals_.front().y==.5&&t.detour_goals_[1].y==.4&&t.current_index_==3,
       "reverse trace freezes only after physical stop and includes paused plus post-Return coast");
 // A missing heartbeat after prior motion never becomes implicit clearance.
 deliver(Result::CLEAR);tick(.25);cmd={};t.DetourControl(ros::Time(clock),&cmd);
 check(!t.detour_human_&&cmd.linear.x==0&&cmd.linear.z==0&&t.detour_have_result_,
   "expired retreat evidence authorizes no motion while it waits for a renewed permit");
 for(int cycle=0;cycle<80&&!t.detour_human_;++cycle) {
   clock+=.02;ros::Time::setNow(ros::Time(clock));tick(0);cmd={};
   t.DetourControl(ros::Time(clock),&cmd);
 }
 check(t.detour_human_&&cmd.linear.x==0&&cmd.linear.z==0,
   "a retreat that never regains evidence still stops and asks human");
 t.EnterPausedLocked();check(!t.detour_human_,"Core Pause acknowledges human-pause diagnostic latch");
 // Continuous ascent begins after a measured stop without a top proof.
 t.detour_scan_ascent_enabled_=true;
 const auto mavros_odometry=[&](double vz,double vx=0.,double pitch=0.,double source_offset=0.,
                                const std::string& parent="world",const std::string& child="base_link"){
   auto message=boost::make_shared<nav_msgs::Odometry>();
   message->header.stamp=ros::Time(clock+source_offset);
   message->header.frame_id=parent;message->child_frame_id=child;
   message->pose.pose.orientation.w=std::cos(pitch*.5);
   message->pose.pose.orientation.y=std::sin(pitch*.5);
   message->twist.twist.linear.x=vx;message->twist.twist.linear.z=vz;
   t.OnAscentMavrosOdometry(message);
 };
 const auto begin_continuous=[&](double z) {
   setup();t.cruise_progress_.Begin(2,4,{});t.current_index_=1;
   t.latest_odometry_.pose.pose.position=point(0,0,z);t.RequestDetour(Request::TRACK);
   deliver(Result::BLOCKED);
 };
 {
   Request seen;
   ros::CallbackQueue queue;
   ros::NodeHandle listener;
   listener.setCallbackQueue(&queue);
   auto sub=listener.subscribe<Request>("/indooruav/avoidance/detour/request",1,
       [&](const Request::ConstPtr& msg){seen=*msg;});
   const auto until=ros::WallTime::now()+ros::WallDuration(2);
   while (!sub.getNumPublishers()&&ros::WallTime::now()<until) ros::WallDuration(.01).sleep();
   check(sub.getNumPublishers()>0,"private ROS fixture connected to the detour publisher");
   begin_continuous(4);
   const auto id=t.detour_request_.request_id;
   geometry_msgs::Twist zero;
   t.latest_odometry_.twist.twist.linear.x=.15;
   for (int i=0;i<13;++i) {
     tick(.1);t.DetourControl(ros::Time(clock),&zero);queue.callAvailable(ros::WallDuration(.02));
   }
   check(t.detour_stopping_&&!t.detour_have_result_&&zero.linear.z==0&&
         seen.request_id==id&&seen.header.stamp==ros::Time(clock)&&seen.action==Request::PREPARE_ASCENT,
         "long braking keeps observation active without requesting motion");
   t.latest_odometry_.twist.twist.linear.x=0;
   for (int i=0;i<3&&t.detour_stopping_;++i) {tick(.045);t.DetourControl(ros::Time(clock),&zero);queue.callAvailable(ros::WallDuration(.02));}
   check(!t.detour_stopping_&&seen.action==Request::ASCEND&&seen.request_id==id&&
         seen.not_before==seen.header.stamp,"measured stop starts a fresh ascent at the same request id");
   Result before_stop;
   before_stop.header.stamp=seen.header.stamp;
   before_stop.source_stamp=seen.not_before-ros::Duration(.04);
   before_stop.valid_until=seen.header.stamp+ros::Duration(.2);
   before_stop.status=Result::ASCENT_CLEAR;
   before_stop.goals={point(0,0,4),point(0,0,4.2)};
   t.ApplyDetourResultLocked(before_stop,ros::Time(clock));
   check(!t.detour_have_result_,"the previous lidar frame cannot authorize a post-stop climb");
 }
 setup();t.cruise_progress_.Begin(2,4,{});t.current_index_=1;
 t.latest_odometry_.pose.pose.position=point(0,0,4);t.RequestDetour(Request::TRACK);
 const auto no_site_id=t.detour_request_.request_id;
 deliver(Result::BLOCKED,0,{},"/forward_detour",true,true,"ascent_departure_unavailable");
 check(t.detour_human_&&!t.detour_have_result_&&t.detour_request_.request_id==no_site_id&&
       !t.detour_stopping_&&t.detour_request_.action==Request::TRACK,
       "no certified departure zone requests human pause without issuing ASCEND");
 setup();t.cruise_progress_.Begin(2,4,{});t.current_index_=1;
 t.latest_odometry_.pose.pose.position=point(0,0,4);t.RequestDetour(Request::TRACK);
 deliver(Result::BLOCKED,0,{},"/forward_detour",true,true,"ascent_departure_selected");
 check(!t.detour_human_&&!t.detour_have_result_&&t.detour_stopping_&&
       t.detour_request_.action==Request::ASCEND&&t.detour_request_.header.stamp.isZero(),
       "selected departure uses the existing measured-stop barrier");
 const auto entry_before_approach=t.enter_source_index_;
 const auto b_stop=t.mission_waypoints_[1].stop;
 t.enter_source_index_=4;
 const auto departure=point(1.5,0,5);
 const auto begin_approach=[&] {
   setup();t.cruise_progress_.Begin(4,5,{});t.current_index_=1;
   t.mission_waypoints_[1].stop=true;t.mission_waypoints_[1].stop_number=2;
   t.stop_action_pending_=false;t.phase_=Tracker::Phase::PHASE_MOVE;
   t.latest_odometry_.pose.pose.position=point(.25,0,5);
   t.RequestDetour(Request::TRACK);
   deliver(Result::CLEAR,2,{departure},"/forward_detour",true,true,"ascent_departure_approach");
 };
 begin_approach();
 t.latest_odometry_.pose.pose.position=point(1,0,5);tick(.035);
 t.RunControlStep(ros::Time(clock));
 check(!t.stop_action_pending_&&t.current_index_==2&&t.mission_waypoints_[1].stop,
       "a fixed departure must pass stop B on the original route without taking its photo");
 tick(.035);t.DetourControl(ros::Time(clock),&held);
 check(t.detour_request_.action==Request::TRACK&&t.detour_request_.segment_index==2&&
       t.detour_request_.goals==std::vector<geometry_msgs::Point>{departure}&&t.detour_request_.rejoin_offset==2,
       "next-leg TRACK carries the same departure point for the next fresh permit");
 deliver(Result::CLEAR,2,{departure},"/forward_detour",true,true,"ascent_departure_approach");
 t.latest_odometry_.pose.pose.position=point(1.25,0,5);tick(.035);
 t.RunControlStep(ros::Time(clock));
 check(t.detour_request_.action==Request::TRACK&&t.current_index_==2,
       "a valid proposal cannot start ASCEND before reaching C");
 t.latest_odometry_.pose.pose.position=departure;tick(.035);
 t.RunControlStep(ros::Time(clock));
 check(t.detour_request_.action==Request::TRACK&&t.current_index_==2&&!t.stop_action_pending_,
       "entering the C band keeps TRACK active until the aircraft is measured stopped");
 for (int sample=0;sample<3;++sample) {
   deliver(Result::CLEAR,2,{departure},"/forward_detour",true,true,"ascent_departure_approach");
   tick(.045);t.DetourControl(ros::Time(clock),&held);
 }
 check(!t.detour_stopping_&&t.detour_request_.action==Request::ASCEND&&t.detour_request_.goals.size()==2&&
       t.detour_request_.goals.front()==departure&&t.detour_request_.goals.back()==departure&&
       !t.detour_have_result_, "measured stop at C binds the frozen target and needs fresh vertical clearance");

 const auto saved_pause_distance=t.detour_ascent_xy_pause_distance_m_;
 t.detour_ascent_xy_pause_distance_m_=.30;
 begin_approach();
 t.latest_odometry_.pose.pose.position=point(1,0,5);tick(.035);
 t.RunControlStep(ros::Time(clock));
 tick(.035);t.DetourControl(ros::Time(clock),&held);
 deliver(Result::CLEAR,2,{departure},"/forward_detour",true,true,"ascent_departure_approach");
 t.latest_odometry_.pose.pose.position=point(1.81,0,5);tick(.035);
 held={};
 check(t.DetourControl(ros::Time(clock),&held)&&t.detour_human_&&held.linear.x==0&&t.current_index_==2,
       "passing C beyond the nearby correction limit still stops");

 // box-far-r2, 63.678 s. Capture the original leg and actual position
 // that crossed the plane through C while still outside the XY arrival band.
 const auto saved_waypoints=t.mission_waypoints_;
 const auto saved_xy_arrival=t.config_.xy_arrival_tolerance_m;
 const auto saved_z_arrival=t.config_.z_arrival_tolerance_m;
 const auto saved_xy_gain=t.config_.kp_xy;
 t.config_.kp_xy=.50;
 t.config_.xy_arrival_tolerance_m=.10;
 t.config_.z_arrival_tolerance_m=.10;
 constexpr double box_far_b_y=1.0329032259;
 constexpr double box_far_next_y=.4961290333;
 constexpr double box_far_c_x=1.803327;
 const auto box_far_c=point(box_far_c_x,box_far_b_y+(box_far_c_x-.5)/2.4*(box_far_next_y-box_far_b_y),3.15);
 const auto box_far_overshoot=point(1.8355,.8624,3.1321);
 const auto box_far_setup=[&] {
   setup();t.cruise_progress_.Begin(4,5,{});t.current_index_=2;
   t.mission_waypoints_[1].x_m=.5;t.mission_waypoints_[1].y_m=box_far_b_y;t.mission_waypoints_[1].z_m=3.15;
   t.mission_waypoints_[2].x_m=2.9;t.mission_waypoints_[2].y_m=box_far_next_y;t.mission_waypoints_[2].z_m=3.15;
   t.latest_odometry_.pose.pose.position=box_far_overshoot;
   t.RequestDetour(Request::TRACK);
   deliver(Result::CLEAR,2,{box_far_c},"/forward_detour",true,true,"ascent_departure_approach");
   held={};t.DetourControl(ros::Time(clock),&held);
 };
 box_far_setup();
 const auto correction_request=t.detour_request_.request_id;
 check(!t.detour_human_&&held.linear.x<0&&held.linear.y<-.02&&held.linear.z==0&&
       std::hypot(held.linear.x,held.linear.y)<=.15&&t.detour_request_.action==Request::TRACK,
       "box-far-r2 nearby overshoot must command slow correction toward C under TRACK");
 t.latest_odometry_.pose.pose.position=point(1.79,.86,3.14);tick(.045);
 held={};t.DetourControl(ros::Time(clock),&held);
 check(!t.detour_human_&&held.linear.x>0&&held.linear.y<0&&
       t.detour_request_.request_id==correction_request,"C correction continues across the arrival plane");
 t.latest_odometry_.pose.pose.position=point(box_far_c.x,box_far_c.y+.101,box_far_c.z);tick(.045);
 held={};t.DetourControl(ros::Time(clock),&held);
 check(held.linear.y<-.04&&t.detour_request_.request_id==correction_request,
       "C correction must still close the remaining gap just outside the arrival band");
 deliver(Result::CLEAR,2,{box_far_c},"/forward_detour",true,true,"ascent_departure_approach");
 t.latest_odometry_.pose.pose.position=point(1.76,.8158,3.1626);tick(.045);
 held={};t.DetourControl(ros::Time(clock),&held);
 check(t.detour_request_.action==Request::TRACK&&t.detour_have_result_&&
       held.linear.x==0&&held.linear.y==0&&held.linear.z==0,
       "entering the C band holds zero without replacing TRACK");
 // A second simulation showed the aircraft can coast back out of the
 // band after the first zero command. Use those stopped-position axes.
 t.latest_odometry_.pose.pose.position=point(1.8421,.8367,3.1452);tick(.045);
 held={};t.DetourControl(ros::Time(clock),&held);
 check(t.detour_request_.action==Request::TRACK&&!t.detour_human_&&held.linear.y<-.04,
       "coasting out of the C band during braking must resume low-speed correction");
 t.latest_odometry_.pose.pose.position=box_far_c;tick(.045);
 held={};t.DetourControl(ros::Time(clock),&held);
 for (int sample=0;sample<3;++sample) {
   deliver(Result::CLEAR,2,{box_far_c},"/forward_detour",true,true,"ascent_departure_approach");
   tick(.045);t.DetourControl(ros::Time(clock),&held);
 }
 check(!t.detour_stopping_&&t.detour_request_.action==Request::ASCEND&&
       t.detour_request_.goals==std::vector<geometry_msgs::Point>{box_far_c,box_far_c}&&
       t.detour_request_.not_before==ros::Time(clock)&&!t.detour_have_result_,
       "corrected C requests new vertical clearance only after the measured stop");

 box_far_setup();
 t.latest_odometry_.pose.pose.position=point(box_far_c.x+.31,box_far_c.y,box_far_c.z);
 tick(.035);held={};t.DetourControl(ros::Time(clock),&held);
 check(t.detour_human_&&held.linear.x==0&&held.linear.y==0,
       "leaving the nearby correction limit cancels an active C correction");
 box_far_setup();
 deliver(Result::BLOCKED,0,{},"/forward_detour",true,true,"ascent_departure_unavailable");
 held={};t.DetourControl(ros::Time(clock),&held);
 check(t.detour_human_&&held.linear.x==0&&held.linear.y==0,
       "an obstacle cancels a running C correction");
 box_far_setup();tick(.23);
 held={};t.DetourControl(ros::Time(clock),&held);
 check(!t.detour_human_&&t.detour_have_result_&&held.linear.x==0&&held.linear.y==0,
       "an expired TRACK permit cancels a running C correction without failing the mission");
 box_far_setup();t.latest_odometry_.header.frame_id="wrong";
 held={};t.DetourControl(ros::Time(clock),&held);
 check(t.detour_human_&&held.linear.x==0&&held.linear.y==0,
       "invalid localization cancels a running C correction");
 t.config_.xy_arrival_tolerance_m=saved_xy_arrival;
 t.config_.z_arrival_tolerance_m=saved_z_arrival;
 t.detour_ascent_xy_pause_distance_m_=saved_pause_distance;
 t.config_.kp_xy=saved_xy_gain;
 t.mission_waypoints_=saved_waypoints;

 begin_approach();
 deliver(Result::CLEAR,2,{point(1.6,0,5)},"/forward_detour",true,true,"ascent_departure_approach");
 check(t.detour_human_&&!t.detour_have_result_,
       "an otherwise valid replacement point cannot silently move the active departure");
 begin_approach();deliver(Result::BLOCKED,0,{},"/forward_detour",true,true,"ascent_departure_unavailable");
 check(t.detour_human_&&!t.detour_have_result_&&t.detour_request_.action==Request::TRACK,
       "real route blockage stops a fixed approach instead of starting ascent at B");
 begin_approach();tick(.60);held={};t.DetourControl(ros::Time(clock),&held);
 check(!t.detour_human_&&t.detour_have_result_&&held.linear.x==0,
       "expired TRACK permission still stops a fixed approach without failing the mission");
 begin_approach();t.latest_odometry_.header.frame_id="wrong";
 held={};t.DetourControl(ros::Time(clock),&held);
 check(t.detour_human_&&!t.detour_have_result_&&held.linear.x==0,
       "failed localization still stops a fixed approach");
 begin_approach();deliver(Result::CLEAR);
 t.latest_odometry_.pose.pose.position=point(1,0,5);tick(.035);
 t.RunControlStep(ros::Time(clock));
 check(t.stop_action_pending_&&t.current_index_==1,
       "confirmed clear route removes proposal and restores ordinary stop B");
 t.stop_action_pending_=false;t.mission_waypoints_[1].stop=b_stop;
 t.enter_source_index_=entry_before_approach;

 begin_continuous(4);
 check(t.detour_request_.action==Request::ASCEND&&t.detour_stopping_,
       "ascent obstruction starts a stopped request for vertical clearance");
 deliver(Result::ASCENT_CLEAR,0,{point(0,0,4),point(0,0,5)});
 geometry_msgs::Twist stream;
 mavros_odometry(0);
 tick(.035);t.DetourControl(ros::Time(clock),&stream);
 tick(.035);t.DetourControl(ros::Time(clock),&stream);
 check(stream.linear.z>0&&stream.linear.x==0&&stream.linear.y==0,
       "fresh vertical-only sweep allows uninterrupted upward commands");
 const auto ascent_id=t.detour_request_.request_id;
 t.latest_odometry_.pose.pose.position.z=4.1;
 deliver(Result::ASCENT_CLEAR,0,{point(0,0,4.1),point(0,0,5)});
 check(t.detour_request_.request_id==ascent_id&&!t.detour_stopping_,
       "new vertical evidence renews the same ascent request without stopping");
 deliver(Result::PLAN_READY,1,{point(2,0,4.1)});
 check(t.detour_stopping_&&t.detour_request_.handoff&&t.detour_request_.request_id!=ascent_id,
       "first horizontal proof requests a stopped recheck before binding");
 deliver(Result::PLAN_READY,1,{point(2,0,4.1)});
 check(t.detour_request_.action==Request::VERIFY&&t.detour_level_ascent_,
       "post-stop proof binds a level path for horizontal verification");
 deliver(Result::CLEAR);
 tick(.035);stream={};t.DetourControl(ros::Time(clock),&stream);
 tick(.035);stream={};t.DetourControl(ros::Time(clock),&stream);
 check(stream.linear.x>0&&stream.linear.z==0,
       "certified post-stop crossing emits level horizontal motion only");

 // Continuous detour tolerances must not change ordinary arrival or legacy lift checks.
 {
   const auto arrival=t.config_.xy_arrival_tolerance_m;
   const std::string xy="/forward_detour/detour_ascent_xy_tolerance_m";
   const std::string drop="/forward_detour/detour_lift_drop_tolerance_m";
   ros::param::set("/indooruav_waypoint/waypoint_tracker/detour_scan_ascent",true);
   const auto check_limits=[&](double drift,double loss) {
     t.SetupDetour();
     begin_continuous(4);
     check(t.detour_request_.ascent_xy_tolerance==drift&&t.config_.xy_arrival_tolerance_m==arrival,
           "ascent request carries its own drift limit without changing route arrival");
     deliver(Result::ASCENT_CLEAR,0,{point(0,0,4),point(0,0,5)});
     mavros_odometry(0);
     t.latest_odometry_.pose.pose.position.x=drift;
     tick(.035);t.DetourControl(ros::Time(clock),&stream);
     check(!t.detour_human_,"drift at the detour limit is accepted");
     t.latest_odometry_.pose.pose.position.x+=.001;
     tick(.035);t.DetourControl(ros::Time(clock),&stream);
     check(t.detour_human_&&stream.linear.z==0,"drift beyond the detour limit stops ascent");
     begin_continuous(4);
     deliver(Result::PLAN_READY,1,{point(2,0,4)});
     deliver(Result::PLAN_READY,1,{point(2,0,4)});
     check(t.detour_level_ascent_&&t.detour_stopping_,"level crossing awaits recheck");
     t.latest_odometry_.pose.pose.position.z=4-loss;
     tick(.035);stream={};t.DetourControl(ros::Time(clock),&stream);
     check(!t.detour_human_&&stream.linear.x==0,"permitted drop still requires a new horizontal proof");
     t.latest_odometry_.pose.pose.position.z-=.001;
     tick(.035);t.DetourControl(ros::Time(clock),&stream);
     check(t.detour_human_&&stream.linear.x==0,"drop beyond configured tolerance stops crossing");
   };
   check_limits(.10,.10);
   ros::param::set(xy,.07);ros::param::set(drop,.04);
   check_limits(.07,.04);
   for (const auto& key:{xy,drop}) {
     ros::param::set(key,-.01);
     bool rejected=false;
     try {t.SetupDetour();} catch (const std::runtime_error&) {rejected=true;}
     check(rejected,"negative detour tolerance is rejected");
     ros::param::del(key);
   }
   t.SetupDetour();
 }
 // Keep source times distinct from callback receipt and control time, as in SITL.
 const auto ascent_sample=[&](double at,double source,double z) {
   clock=at;ros::Time::setNow(ros::Time(clock));
   auto odometry=boost::make_shared<nav_msgs::Odometry>(t.latest_odometry_);
   odometry->header.stamp=ros::Time(source);
   odometry->pose.pose.position.z=z;
   t.IngestOdometryLocked(odometry,false,"",{});
 };
 const auto command_at=[&](double at) {
   clock=at;ros::Time::setNow(ros::Time(clock));
   geometry_msgs::Twist command;
   ck(t.DetourControl(ros::Time(clock),&command),"continuous ascent owns control");
   return command;
 };
 const auto zero_xyz=[](const geometry_msgs::Twist& command) {
   return command.linear.x==0&&command.linear.y==0&&command.linear.z==0;
 };
 const auto stop_before_permit=[&]() {
   begin_continuous(4);
   for(int i=0;i<3;++i) {
     tick(.045);ck(zero_xyz(command_at(clock)),"physical stop holds zero");
   }
   ck(!t.detour_stopping_&&!t.detour_have_result_,"waiting for first ascent permit after stop");
   return clock;
 };
 const double old_timeout=t.config_.odometry_timeout_s;
 t.config_.odometry_timeout_s=.20;
 const double waited_from=stop_before_permit();
 ascent_sample(waited_from+.105,waited_from+.10,4);
 check(zero_xyz(command_at(waited_from+.11))&&!t.detour_human_,"first waiting frame holds zero");
 ascent_sample(waited_from+.205,waited_from+.20,4);
 ascent_sample(waited_from+.305,waited_from+.30,4.001);
 mavros_odometry(.01);
 check(zero_xyz(command_at(waited_from+.31))&&!t.detour_human_,"late permit wait holds zero with new frames");
 deliver(Result::ASCENT_CLEAR,0,{point(0,0,4),point(0,0,4.20)},"/forward_detour",false,false);
 command_at(clock);
 const auto after_permit=command_at(clock+.035);
 const double sample_age=(ros::Time(clock)-t.latest_odometry_.header.stamp).toSec();
 check(!t.detour_human_&&t.detour_have_result_&&after_permit.linear.z>0&&
       after_permit.linear.z<=t.detour_ascent_stop_.SpeedForDistance(.198,sample_age)+1e-6&&
       after_permit.linear.x==0&&after_permit.linear.y==0,
       "delayed permit with continuous odometry emits bounded positive Z");
 check(std::abs(t.detour_ascent_velocity_.upward-.01)<1e-9,
       "ascent uses the independent MAVROS sample after a delayed permit");
 std::cout<<"PASS delayed ascent permit with fresh MAVROS speed: cmd_z_mps="<<after_permit.linear.z<<"\n";

 const double deferred_from=stop_before_permit();
 ascent_sample(deferred_from+.10,deferred_from+.10,4);
 ascent_sample(deferred_from+.20,deferred_from+.20,4);
 ascent_sample(deferred_from+.30,deferred_from+.30,4.001);
 clock=deferred_from+.31;ros::Time::setNow(ros::Time(clock));
 mavros_odometry(.01);
 {
   const auto& request=t.detour_request_;
   auto result=boost::make_shared<Result>();
   result->task_id=request.task_id;result->run_revision=request.run_revision;
   result->route_revision=request.route_revision;result->path_version=request.path_version;
   result->request_id=request.request_id;result->segment_index=request.segment_index;result->stage=request.stage;
   result->header.stamp=ros::Time(clock+.003);result->source_stamp=ros::Time(clock-.01);
   result->valid_until=ros::Time(clock+.17);result->status=Result::ASCENT_CLEAR;
   result->goals={point(0,0,4),point(0,0,4.20)};
   auto headers=boost::make_shared<ros::M_string>();(*headers)["callerid"]="/forward_detour";
   t.DetourResult(ros::MessageEvent<Result const>(result,headers,ros::Time(clock)));
 }
 check(zero_xyz(command_at(clock))&&t.deferred_detour_result_&&!t.detour_have_result_&&!t.detour_human_,
       "deferred late ascent permit holds zero before ROS clock catch-up");
 command_at(clock+.004);
 const auto after_catchup=command_at(clock+.035);
 check(!t.deferred_detour_result_&&t.detour_have_result_&&!t.detour_human_&&
       after_catchup.linear.z>0&&after_catchup.linear.x==0&&after_catchup.linear.y==0,
       "deferred late ascent permit with continuous odometry commands upward after catch-up");
 std::cout<<"PASS 3 ms simulated clock lead: held zero then cmd_z_mps="<<after_catchup.linear.z<<"\n";

 const auto send_ascent_renewal=[&](std::uint8_t status,double stamped,double source,
                                    double z,double valid_until){
   const auto& request=t.detour_request_;
   auto result=boost::make_shared<Result>();
   result->task_id=request.task_id;result->run_revision=request.run_revision;
   result->route_revision=request.route_revision;result->path_version=request.path_version;
   result->request_id=request.request_id;result->segment_index=request.segment_index;result->stage=request.stage;
   result->header.stamp=ros::Time(stamped);result->source_stamp=ros::Time(source);
   result->valid_until=ros::Time(valid_until);result->status=status;
   result->goals={point(0,0,z),point(0,0,4.30)};
   result->reason=status==Result::BLOCKED?"ascent_vertical_sweep_not_clear":"ascent_vertical_sweep_verified";
   auto headers=boost::make_shared<ros::M_string>();(*headers)["callerid"]="/forward_detour";
   t.DetourResult(ros::MessageEvent<Result const>(result,headers,ros::Time(clock)));
 };
 double renewal_time=stop_before_permit()+.08;
 ascent_sample(renewal_time,renewal_time,4.02);
 mavros_odometry(.01);
 send_ascent_renewal(Result::ASCENT_CLEAR,renewal_time+.003,renewal_time-.060,4.,renewal_time+.18);
 const auto renewal_deadline=t.deferred_detour_deadline_;
 send_ascent_renewal(Result::ASCENT_CLEAR,renewal_time+.006,renewal_time-.020,4.01,renewal_time+.18);
 send_ascent_renewal(Result::ASCENT_CLEAR,renewal_time+.003,renewal_time-.060,4.,renewal_time+.18);
 check(t.deferred_detour_deadline_==renewal_deadline&&t.deferred_detour_result_&&
       t.deferred_detour_result_->source_stamp==ros::Time(renewal_time-.020)&&
       std::abs(t.deferred_detour_result_->goals.front().z-4.01)<1e-9,
       "older replay cannot replace the newest ASCEND permit or extend the wait deadline");
 check(!t.detour_human_&&t.deferred_detour_result_&&!t.detour_have_result_&&zero_xyz(command_at(clock)),
       "ordered ASCEND renewals wait for the latest certificate without a false conflict");
 std::cout<<"ASCENT_RENEWAL deferred_src="<<t.deferred_detour_result_->source_stamp
          <<" deferred_stamp="<<t.deferred_detour_result_->header.stamp
          <<" deferred_goal_z="<<t.deferred_detour_result_->goals.front().z
          <<" deferred_ceiling_z="<<t.deferred_detour_result_->goals.back().z
          <<" wait_left_s="<<(t.deferred_detour_deadline_-ros::SteadyTime::now()).toSec()<<"\n";
 command_at(renewal_time+.008);
 check(t.detour_have_result_&&!t.detour_human_&&!t.deferred_detour_result_&&
       t.detour_result_.source_stamp==ros::Time(renewal_time-.020)&&
       std::abs(t.detour_result_.goals.front().z-4.01)<1e-9&&
       std::abs(t.detour_result_.goals.back().z-4.30)<1e-9&&command_at(clock+.035).linear.z>0,
       "after clock catch-up only the newest qualified ascent certificate grants motion");
 std::cout<<"ASCENT_RENEWAL applied_src="<<t.detour_result_.source_stamp
          <<" applied_goal_z="<<t.detour_result_.goals.front().z
          <<" applied_ceiling_z="<<t.detour_result_.goals.back().z<<"\n";

 renewal_time=stop_before_permit()+.08;
 ascent_sample(renewal_time,renewal_time,4.02);
 send_ascent_renewal(Result::ASCENT_CLEAR,renewal_time+.003,renewal_time-.06,4.,renewal_time+.18);
 send_ascent_renewal(Result::BLOCKED,renewal_time+.006,renewal_time-.02,4.01,renewal_time+.18);
 check(t.detour_human_&&!t.deferred_detour_result_&&zero_xyz(command_at(clock)),
       "a scoped obstacle result stops immediately while a positive permit waits for the clock");
 std::cout<<"PASS scoped obstacle result stops immediately while a permit waits\n";

 renewal_time=stop_before_permit()+.08;
 ascent_sample(renewal_time,renewal_time,4.02);
 send_ascent_renewal(Result::ASCENT_CLEAR,renewal_time+.003,renewal_time-.06,4.,renewal_time+.18);
 send_ascent_renewal(Result::ASCENT_CLEAR,renewal_time+.006,renewal_time-.06,4.01,renewal_time+.18);
 check(t.detour_human_&&zero_xyz(command_at(clock)),
       "changed geometry at the identical position source time is a real conflict");

 renewal_time=stop_before_permit()+.08;
 ascent_sample(renewal_time,renewal_time,4.02);
 send_ascent_renewal(Result::ASCENT_CLEAR,renewal_time+.003,renewal_time-.06,4.,renewal_time+.18);
 send_ascent_renewal(Result::ASCENT_CLEAR,renewal_time+.025,renewal_time-.06,4.,renewal_time+.18);
 check(t.detour_human_&&zero_xyz(command_at(clock)),
       "newer ASCEND permit cannot bypass the existing 20 ms clock lead bound");
 std::cout<<"PASS queued ASCEND renewals, original deadline, replay, conflict, and obstacle stop\n";

 const double missing_from=stop_before_permit();
 ascent_sample(missing_from+.10,missing_from+.10,4);
 deliver(Result::ASCENT_CLEAR,0,{point(0,0,4),point(0,0,4.20)},"/forward_detour",false,false);
 check(zero_xyz(command_at(clock))&&t.detour_human_&&!t.detour_have_result_,
       "clearance and fresh localization are insufficient when MAVROS speed is missing");
 const double stale_from=stop_before_permit();
 for(int cycle=0;cycle<4;++cycle)
   check(zero_xyz(command_at(stale_from+.31+.03*cycle))&&!t.detour_human_&&!t.detour_have_result_,
         "stale localization cannot start motion without a terrain permit during grace");
 check(zero_xyz(command_at(stale_from+.43))&&t.detour_human_&&!t.detour_have_result_,
       "five stale control ticks still pause without a terrain permit");

 const double speed_stale_from=stop_before_permit();
 ascent_sample(speed_stale_from+.06,speed_stale_from+.06,4);
 mavros_odometry(0);
 deliver(Result::ASCENT_CLEAR,0,{point(0,0,4),point(0,0,4.20)},"/forward_detour",false,false);
 command_at(clock);
 ck(command_at(clock+.035).linear.z>0,"upward control starts before MAVROS interruption");
 ascent_sample(speed_stale_from+.271,speed_stale_from+.271,4);
 deliver(Result::ASCENT_CLEAR,0,{point(0,0,4),point(0,0,4.20)},"/forward_detour",false,false);
 check(zero_xyz(command_at(clock))&&t.detour_human_&&!t.detour_have_result_,
       "fresh odometry and current clearance cannot use an expired MAVROS velocity");
 std::cout<<"PASS missing or stale MAVROS velocity and stale position stop ascent\n";
 t.config_.odometry_timeout_s=old_timeout;

 begin_continuous(4.95);
 deliver(Result::ASCENT_CLEAR,0,{point(0,0,4.95),point(0,0,5)});
 mavros_odometry(0);
 tick(.035);stream={};t.DetourControl(ros::Time(clock),&stream);
 tick(.035);stream={};t.DetourControl(ros::Time(clock),&stream);
 check(stream.linear.z>0&&stream.linear.z<.08,"vertical speed tapers before the start ceiling");
 mavros_odometry(.30);
 tick(.035);stream={};t.DetourControl(ros::Time(clock),&stream);
 check(!t.detour_human_&&t.detour_have_result_&&stream.linear.z>0&&stream.linear.z<.08&&
       t.latest_odometry_.pose.pose.position.z<5,
       "predicted stopping distance alone should taper ascent without human pause");

 begin_continuous(4);
 deliver(Result::ASCENT_CLEAR,0,{point(0,0,4),point(0,0,5)});
 deliver(Result::BLOCKED);
 check(t.detour_human_&&!t.detour_have_result_,"lost upward clearance requires pause");
 begin_continuous(4);
 deliver(Result::ASCENT_CLEAR,0,{point(0,0,4),point(0,0,5)});
 tick(.21);stream={};t.DetourControl(ros::Time(clock),&stream);
 check(!t.detour_human_&&t.detour_have_result_&&stream.linear.z==0,
       "expired vertical observation never renews ascent and authorizes no motion");

 begin_continuous(4.999);
 deliver(Result::BLOCKED);
 check(t.detour_human_&&!t.detour_have_result_&&t.detour_request_.action==Request::ASCEND,
       "no level crossing at the start limit holds without advancing the route");
 t.detour_scan_ascent_enabled_=false;

 // A certified ascent lift never uses normal Z arrival tolerance or emits XY.
 setup();t.cruise_progress_.Begin(2,4,{});t.current_index_=1;
 t.latest_odometry_.pose.pose.position=point(0,0,4);t.RequestDetour(Request::TRACK);
 deliver(Result::BLOCKED);deliver(Result::PLAN_READY,0,{point(0,0,4.5),point(1,0,4.5)});
 deliver(Result::CLEAR);t.latest_odometry_.pose.pose.position=point(.05,.04,4.41);
 tick(.02);held={};t.DetourControl(ros::Time(clock),&held);
 check(t.detour_goal_==0&&held.linear.x==0&&held.linear.y==0,
       "first ascent lift reaches certified height with exact zero XY despite horizontal drift");
 tick(.02);held={};t.DetourControl(ros::Time(clock),&held);
 check(held.linear.z>0&&held.linear.x==0&&held.linear.y==0,
       "lift still commands upward progress inside ordinary Z arrival tolerance");
 t.latest_odometry_.pose.pose.position=point(.05,.04,4.5);tick(.02);held={};t.DetourControl(ros::Time(clock),&held);
 check(t.detour_goal_==1&&t.detour_stopping_&&!t.detour_have_result_,
       "certified lift height requires physical stop and newer scan before lateral output");
 t.latest_odometry_.pose.pose.position.z=4.49;tick(.045);held={};t.DetourControl(ros::Time(clock),&held);
 check(t.detour_human_&&held.linear.x==0&&held.linear.y==0,
       "loss of certified lift height while waiting stops safely before lateral movement");
 // Slight overshoot is still above the certified floor and below the hard cap.
 setup();t.cruise_progress_.Begin(2,4,{});t.current_index_=1;
 t.latest_odometry_.pose.pose.position=point(0,0,4);t.RequestDetour(Request::TRACK);
 deliver(Result::BLOCKED);deliver(Result::PLAN_READY,0,{point(0,0,4.5),point(1,0,4.5),point(1,0,4.8)});
 deliver(Result::CLEAR);
 t.latest_odometry_.pose.pose.position.z=4.50001;tick(.02);held={};
 t.DetourControl(ros::Time(clock),&held);
 check(t.detour_goal_==1&&t.detour_stopping_&&!t.detour_have_result_&&
       held.linear.x==0&&held.linear.y==0,
       "slight overshoot reaches the lift floor but does not authorize horizontal movement");
 const auto overshoot_barrier=t.detour_request_.not_before;
 for(int i=0;i<3;++i){tick(.045);held={};t.DetourControl(ros::Time(clock),&held);}
 check(!t.detour_stopping_&&!t.detour_have_result_&&
       t.detour_request_.not_before>overshoot_barrier&&t.detour_request_.goals.size()==2&&t.detour_request_.goals.back().z==4.8&&
       t.detour_request_.goals.front().z==4.50001,
       "new VERIFY checks the ascending remainder at the settled higher altitude");
 deliver(Result::CLEAR);tick(.04);held={};t.DetourControl(ros::Time(clock),&held);
 tick(.04);held={};t.DetourControl(ros::Time(clock),&held);
 check(held.linear.x>0&&held.linear.z==0,
       "fresh post-stop proof permits level travel after a slight overshoot");
 // Height can still change after the final leg's successful VERIFY.
 const auto prepare_ascent_handoff=[&](){
   setup();t.cruise_progress_.Begin(2,4,{});t.current_index_=0;
   t.mission_waypoints_[1].z_m=4.55;
   t.latest_odometry_.pose.pose.position=point(0,0,4);t.RequestDetour(Request::TRACK);
   deliver(Result::BLOCKED);deliver(Result::PLAN_READY,1,{point(0,0,4.5),point(1,0,4.55)});
   deliver(Result::CLEAR);
   t.latest_odometry_.pose.pose.position.z=4.62;tick(.02);held={};
   t.DetourControl(ros::Time(clock),&held);
   deliver(Result::CLEAR);
   check(t.detour_have_result_&&t.detour_goal_==1&&t.detour_goals_.back().z==4.62,
         "the last ascent leg is certified inside the original waypoint height tolerance");
 };
 prepare_ascent_handoff();
 const auto planned_last=t.detour_goals_.back();
 t.latest_odometry_.pose.pose.position=point(1,0,4.72);tick(.02);held={};
 t.DetourControl(ros::Time(clock),&held);
 check(t.detour_human_&&!t.detour_have_result_&&t.detour_branch_&&t.detour_goal_==1&&
       t.current_index_==0&&t.detour_goals_.back()==planned_last&&!t.detour_trace_.empty()&&
       t.detour_trace_.back().z==4.72&&held.linear.x==0&&held.linear.y==0&&held.linear.z==0,
       "late ascent drift requiring descent must stop before cursor or trace is released");
 prepare_ascent_handoff();
 t.latest_odometry_.pose.pose.position=point(1,0,4.68);tick(.02);held={};
 t.DetourControl(ros::Time(clock),&held);
 check(!t.detour_human_&&!t.detour_branch_&&t.current_index_==1&&
       t.detour_request_.action==Request::TRACK,
       "ascent still rejoins when the measured height allows original arrival without descent");
 // A real overshoot above the start ceiling must never unlock XY.
 setup();t.cruise_progress_.Begin(2,4,{});t.current_index_=1;
 t.latest_odometry_.pose.pose.position=point(0,0,4);t.RequestDetour(Request::TRACK);
 deliver(Result::BLOCKED);deliver(Result::PLAN_READY,0,{point(0,0,4.5),point(1,0,4.5)});
 deliver(Result::CLEAR);
 t.latest_odometry_.pose.pose.position.z=5.01;tick(.02);held={};
 t.DetourControl(ros::Time(clock),&held);
 check(t.detour_goal_==0&&t.detour_human_&&held.linear.x==0&&held.linear.z==0,
       "overshoot above the start ceiling keeps the vehicle paused");
 // Downward ascent recovery is forbidden even if the branch was valid when bound.
 setup();t.cruise_progress_.Begin(2,4,{});t.current_index_=1;
 t.detour_branch_=true;t.detour_original_index_=1;t.detour_trace_={point(0,0,3),point(0,0,4)};
 t.latest_odometry_.pose.pose.position=point(0,0,4);t.EnterPausedLocked();
 check(!t.DetourReturn()&&t.state_==Tracker::State::PAUSED&&t.detour_human_,"ascent retreat requiring down remains paused");
 cmd.linear.z=-.5;t.ClampProductionAscent(&cmd);check(cmd.linear.z==0,"ascent output clamps negative original Z");
 t.latest_odometry_.pose.pose.position.z=5;cmd.linear.z=.5;t.ClampProductionAscent(&cmd);
 check(cmd.linear.z==0,"ascent output cannot cross start cap");
 t.latest_odometry_.pose.pose.position.z=4.96;cmd.linear.z=.5;t.ClampProductionAscent(&cmd);
 check(cmd.linear.z>0 && .5*cmd.linear.z+1.6*cmd.linear.z*cmd.linear.z<=.04000001,
       "approach speed budgets both configured response latency and braking before ceiling");

 // Refused retreat preserves the forward continuation transaction.
 check(!t.detour_return_,"unsafe ascent retreat is never accepted as active recovery");
 setup();deliver(Result::BLOCKED);deliver(Result::PLAN_READY,0,{point(2,1,5),point(3,0,5)});
 deliver(Result::CLEAR);
 t.EnterPausedLocked();
 auto req=boost::make_shared<std_srvs::Empty::Request const>();
 auto res=boost::make_shared<std_srvs::Empty::Response>();
 auto headers=boost::make_shared<ros::M_string>();
 ros::ServiceEvent<std_srvs::Empty::Request,std_srvs::Empty::Response> start(req,res,headers);
 check(t.StartServiceCallback(start),"Continue accepts paused production branch without injected provider");
 check(t.detour_request_.action==Request::VERIFY&&!t.detour_request_.retreat&&!t.detour_have_result_,
       "Continue revalidates forward remainder with fresh intent");
 t.EnterPausedLocked();check(t.DetourReturn(),"Return starts recovery after paused branch");
 while(t.detour_return_){
   deliver(Result::CLEAR);
   t.latest_odometry_.pose.pose.position=t.detour_goals_[t.detour_goal_];
   tick(.02);cmd={};t.DetourControl(ros::Time(clock),&cmd);
 }
 check(t.state_==Tracker::State::RETURNING&&t.reverse_&&t.current_index_==2,
       "retreat completion hands back original cursor to old Return, with no legacy-index truncation");
 t.EnterPausedLocked();
 check(t.StartServiceCallback(start)&&t.state_==Tracker::State::RETURNING&&t.reverse_,
       "ordinary Return pause/Continue preserves reverse direction under production mode");
 setup();deliver(Result::BLOCKED);
 deliver(Result::PLAN_READY,0,{point(2,1,5.01),point(3,0,5.03)});
 check(t.detour_human_&&!t.detour_branch_,"roof plan cannot hide a vertical temporary segment");
 setup();deliver(Result::BLOCKED);
 deliver(Result::PLAN_READY,2,{point(4,0,5)});
 check(t.detour_human_&&!t.detour_branch_,"plan cannot skip beyond current stage boundary");

 setup();t.detour_branch_=true;t.detour_original_index_=3;t.detour_rejoin_index_=3;
 t.detour_trace_.clear();
 for(unsigned i=0;i<120;++i)t.detour_trace_.push_back(point(2,.04*i,5));
 t.latest_odometry_.pose.pose.position=t.detour_trace_.back();t.EnterPausedLocked();
 check(t.DetourReturn(),"long retreat accepts Return");deliver(Result::CLEAR);
 check(t.detour_goals_.size()==120&&t.detour_request_.goals.size()==32,
       "long physical retreat streams bounded verification without discarding actual samples");
 unsigned traversed=0;
 while(t.detour_return_){
   check(t.detour_request_.goals.size()<=32&&!t.detour_request_.handoff,"retreat prefix remains bounded and cannot hand off early");
   deliver(Result::CLEAR);
   t.latest_odometry_.pose.pose.position=t.detour_goals_[t.detour_goal_];
   tick(.02);cmd={};t.DetourControl(ros::Time(clock),&cmd);++traversed;
 }
 check(traversed==120&&t.current_index_==2,"long retreat retraces every actual point before original Return");
 t.ResetDetour();t.detour_stages_[1]=false;t.SetTaskRouteLocked({});
 check(t.ActiveRoute().size()==4&&t.ActiveRoute().back().source_index==5,
       "off/hover stages retain their pre-existing filtered original route");
 // The detour vertical braking bound is a dedicated 0.40 m/s wiring; the normal
 // route climb speed and the 0.30 m/s command cap must not follow it.
 ros::param::set("/indooruav_waypoint/waypoint_tracker/detour_scan_ascent", true);
 ros::param::set("/forward_detour/ascent_braking_speed_bound_mps",0.40);
 t.config_.z_speed_mps=.35;
 t.config_.z_limits.v_max=.35;
 t.z_limiter_.SetLimits(t.config_.z_limits);
 t.SetupDetour();
 check(std::abs(t.detour_ascent_stop_.speed-.40)<1e-9,"detour vertical braking bound must be 0.40 m/s");
 check(std::abs(t.config_.z_speed_mps-.35)<1e-9,"normal route climb speed must stay unchanged at 0.35 m/s");
 // Model the reported fault: the pose source jumps as the isolated
 // MAVROS feed reports an ascent inside the remaining stopping room.
 begin_continuous(4.53);
 deliver(Result::ASCENT_CLEAR,0,{point(0,0,4.53),point(0,0,5)});
 const double start_probe=clock;
 ascent_sample(start_probe+.02,start_probe+.02,4.53);
 ascent_sample(start_probe+.12,start_probe+.12,4.5698);
 mavros_odometry(.297);
 command_at(clock);
 check(command_at(clock+.03).linear.z>0&&!t.detour_human_,
       "MAVROS agrees with sufficient room despite noisy global height samples");
 std::cout<<"PASS global height jump does not override MAVROS ascent speed\n";

 begin_continuous(4.0);
 double peak_cmd=0;
 for (int i=0;i<55;++i) {
   deliver(Result::ASCENT_CLEAR,0,{point(0,0,4),point(0,0,5)});
   mavros_odometry(0);
   peak_cmd=std::max(peak_cmd,command_at(clock).linear.z);
 }
 std::cout<<"ASCENT_LIMIT peak_cmd_mps="<<peak_cmd<<" stop_bound_mps="<<t.detour_ascent_stop_.speed<<"\n";
 check(peak_cmd<=.300001&&peak_cmd>=.299,"continuous ascent command must reach and stay within 0.30 m/s");
 tick(.01);mavros_odometry(.32);
 check(command_at(clock+.01).linear.z>0&&!t.detour_human_,
       "measured 0.32 m/s may continue within the 0.40 m/s stop bound");
 tick(.01);mavros_odometry(.359);
 check(command_at(clock+.01).linear.z>0&&!t.detour_human_,
       "measured 0.359 m/s must no longer trip the ascent stop bound at 0.40 m/s");
 tick(.01);mavros_odometry(.401);
 check(zero_xyz(command_at(clock+.01))&&t.detour_human_,
       "measured 0.401 m/s must still zero output and pause above the 0.40 m/s bound");
 std::cout<<"PASS measured overspeed stops even with reduced command limit\n";
 // At 30 degrees of pitch body X contributes to ENU Z and body
 // speed magnitude is irrelevant to the upward stopping envelope.
 begin_continuous(4);
 deliver(Result::ASCENT_CLEAR,0,{point(0,0,4),point(0,0,5)});
 mavros_odometry(0,-.60,3.141592653589793/6.);
 check(std::abs(t.detour_ascent_velocity_.upward-.30)<1e-9,"rotate body velocity into local ENU");
 command_at(clock);
 check(command_at(clock+.035).linear.z>0&&!t.detour_human_,
       "body horizontal speed magnitude cannot impersonate upward speed");
 const auto accepted_speed_stamp=t.detour_ascent_velocity_.stamp;
 mavros_odometry(.401,0,0,.016);
 check(!t.detour_ascent_future_velocity_.stamp.isZero()&&
       t.detour_ascent_velocity_.stamp==accepted_speed_stamp&&
       command_at(clock+.005).linear.z>0&&!t.detour_human_,
       "small simulated clock lead cannot use future MAVROS speed");
 check(zero_xyz(command_at(clock+.012))&&t.detour_human_,
       "the queued speed takes effect after clock catch-up and over-speed still stops");
 std::cout<<"PASS body-to-ENU projection and simulation clock catch-up\n";

 // Reproduce the reported first interruption with a nearly settled Z
 // command limiter at 0.30 m/s and the same age/room/speed conditions.
 begin_continuous(4.6);
 deliver(Result::ASCENT_CLEAR,0,{point(0,0,4.6),point(0,0,5)});
 tick(.10);
 const double room=.3636;
 const double pose_age=.063;
 const double measured_upward=.3015;
 t.latest_odometry_.header.stamp=ros::Time(clock-pose_age);
 t.latest_odometry_.pose.pose.position.z=5-.001-room;
 mavros_odometry(measured_upward,0,0,-.0141);
 t.detour_previous_ascent_cmd_=.30;
 for (int i=0;i<60;++i) t.z_limiter_.Update(.30,.025);
 t.last_control_time_=ros::Time(clock-.030);
 const auto& budget=t.detour_ascent_stop_;
 const double predicted=budget.Distance(measured_upward,pose_age);
 ck(predicted>room,"fixture must reproduce the old stopping-space branch");
 const auto tapered=command_at(clock);
 const auto target=budget.SpeedForDistance(room,pose_age);
 check(!t.detour_human_&&t.detour_have_result_&&tapered.linear.x==0&&tapered.linear.y==0&&
       tapered.linear.z>0&&tapered.linear.z<.30&&std::abs(tapered.linear.z-target)<1e-6,
       "recorded distance shortfall follows the existing taper instead of pausing");
 std::cout<<"PASS reported shortfall: required_m="<<predicted<<" room_m="<<room
          <<" tapered_z_mps="<<tapered.linear.z<<"\n";

 // Use a permit below the start cap so the permit-edge paths remain distinct.
 begin_continuous(4.7);
 deliver(Result::ASCENT_CLEAR,0,{point(0,0,4.7),point(0,0,4.8)});
 mavros_odometry(.10);
 tick(.035);t.latest_odometry_.pose.pose.position.z=4.7995;
 check(zero_xyz(command_at(clock))&&t.detour_human_&&!t.detour_have_result_,
       "the zero-room boundary below start still stops and requests pause");
 begin_continuous(4.7);
 deliver(Result::ASCENT_CLEAR,0,{point(0,0,4.7),point(0,0,4.8)});
 mavros_odometry(.10);
 tick(.035);t.latest_odometry_.pose.pose.position.z=4.802;
 check(zero_xyz(command_at(clock))&&t.detour_human_&&!t.detour_have_result_,
       "actual height above the permit still stops below the independent start cap");
 begin_continuous(4.7);
 deliver(Result::ASCENT_CLEAR,0,{point(0,0,4.7),point(0,0,5)});
 mavros_odometry(.10);
 tick(.035);t.latest_odometry_.pose.pose.position.z=4.9995;
 check(zero_xyz(command_at(clock))&&!t.detour_human_&&t.detour_have_result_,
       "zero room at start holds zero for the existing handoff behavior");
 tick(.035);t.latest_odometry_.pose.pose.position.z=5.002;
 check(zero_xyz(command_at(clock))&&t.detour_human_&&!t.detour_have_result_,
       "actual height above start still stops and requests pause");
 std::cout<<"PASS zero room, permit overshoot and hard start cap\n";

 begin_continuous(4);
 deliver(Result::ASCENT_CLEAR,0,{point(0,0,4),point(0,0,5)});
 mavros_odometry(0,0,0,0,"world","unexpected_child");
 check(zero_xyz(command_at(clock))&&t.detour_human_,"unexpected MAVROS coordinate frame stops ascent");
 begin_continuous(4);
 deliver(Result::ASCENT_CLEAR,0,{point(0,0,4),point(0,0,5)});
 mavros_odometry(std::numeric_limits<double>::quiet_NaN());
 check(zero_xyz(command_at(clock))&&t.detour_human_,"nonfinite MAVROS velocity stops ascent");
 begin_continuous(4);
 deliver(Result::ASCENT_CLEAR,0,{point(0,0,4),point(0,0,5)});
 mavros_odometry(0,0,0,.05);
 check(zero_xyz(command_at(clock))&&t.detour_human_,"large future velocity stamp stops ascent");

 ros::param::set("/forward_detour/sim_ascent_xy_correction",true);
 ros::param::set("/forward_detour/risk_speed_bound_mps",1.12);
 const std::string waypoint_params="/indooruav_waypoint/waypoint_tracker/parameters/";
 const auto set_cruise_horizontal=[&](double speed,double arrival) {
   ros::param::set(waypoint_params+"xy_speed_mps",speed);
   ros::param::set(waypoint_params+"xy_arrival_tolerance_m",arrival);
   t.LoadParameters(t.pnh_);
   t.SetupDetour();
 };
 const auto prepare_correction=[&](double x) {
   begin_continuous(4.0);
   deliver(Result::ASCENT_CLEAR,0,{point(x,0,4),point(0,0,4),point(x,0,5)});
   t.latest_odometry_.pose.pose.position.x=x;
   t.latest_odometry_.pose.pose.orientation.z=std::sqrt(.5);
   t.latest_odometry_.pose.pose.orientation.w=std::sqrt(.5);
   mavros_odometry(.05);
   command_at(clock);
   return command_at(clock+.035);
 };
 set_cruise_horizontal(.65,.10);
 const auto inside=prepare_correction(.10);
 check(!t.detour_human_&&inside.linear.z>0&&inside.linear.x==0&&inside.linear.y==0,
       "normal cruise arrival tolerance is the inclusive no-correction boundary");
 const auto corrected=prepare_correction(.14);
 check(!t.detour_human_&&corrected.linear.z>0&&std::abs(corrected.linear.x)<1e-6&&
       std::abs(corrected.linear.y-.08)<1e-6,
       "over 0.10 m the proportional command goes toward the frozen anchor");
 t.latest_odometry_.pose.pose.position.x=.18;
 tick(.025);
 auto no_xy=command_at(clock);
 check(no_xy.linear.x==0&&no_xy.linear.y==0&&no_xy.linear.z>0&&!t.detour_human_,
       "new position outside the short correction proof holds XY");
 deliver(Result::ASCENT_CLEAR,0,{point(.18,0,4),point(.18,0,5)});
 mavros_odometry(.05);
 no_xy=command_at(clock);
 check(no_xy.linear.x==0&&no_xy.linear.y==0&&no_xy.linear.z>0&&!t.detour_human_,
       "vertical permission alone does not authorize any XY correction");
 deliver(Result::ASCENT_CLEAR,0,{point(.18,0,4),point(0,0,4),point(.18,0,5)},
         "/forward_detour",true,true,"ascent_xy_correction_hold_z");
 mavros_odometry(.12);
 check(zero_xyz(command_at(clock))&&!t.detour_human_,
       "horizontal-only permission holds all axes until ascent settles");
 tick(.035);mavros_odometry(.01);t.latest_odometry_.pose.pose.position.z=3.995;
 const auto level_correction=command_at(clock);
 check(level_correction.linear.z==0&&std::abs(level_correction.linear.x)<1e-6&&
       std::abs(level_correction.linear.y-.16)<1e-6&&!t.detour_human_,
       "level correction proceeds toward the anchor after vertical settling");
 tick(.025);t.latest_odometry_.pose.pose.position.x=.30;
 check(zero_xyz(command_at(clock))&&t.detour_human_,"the default 0.30 m drift boundary pauses");
 begin_continuous(4.0);
 deliver(Result::ASCENT_CLEAR,0,{point(.14,0,4),point(.03,0,4),point(.14,0,5)});
 check(zero_xyz(command_at(clock))&&t.detour_human_&&!t.detour_have_result_,
       "a correction target different from the frozen anchor cannot authorize motion");

 set_cruise_horizontal(.20,.10);
 const auto limited=prepare_correction(.24);
 check(!t.detour_human_&&std::abs(limited.linear.y-.20)<1e-6,
       "lower current cruise speed also lowers the correction cap");
 ros::param::set("/forward_detour/ascent_xy_pause_distance_m",.24);
 set_cruise_horizontal(.65,.12);
 const auto updated_gate=prepare_correction(.11);
 check(!t.detour_human_&&updated_gate.linear.y==0&&updated_gate.linear.z>0,
       "the ASCEND deadband follows the ordinary cruise tolerance when configured");
 const auto under_configured=prepare_correction(.23);
 check(!t.detour_human_&&under_configured.linear.y>0,
       "correction works below the configured 0.24 m pause distance");
 tick(.025);t.latest_odometry_.pose.pose.position.x=.24;
 check(zero_xyz(command_at(clock))&&t.detour_human_,"the configured 0.24 m boundary pauses");
 begin_continuous(4.0);
 for(int i=0;i<3;++i) {
   tick(.045);check(zero_xyz(command_at(clock)),"holds at start before the permit");
 }
 check(!t.detour_stopping_&&!t.detour_have_result_,"ascent is waiting for clearance");
 tick(.025);t.latest_odometry_.pose.pose.position.x=.245;
 check(zero_xyz(command_at(clock))&&t.detour_human_,"the hard boundary also holds while waiting for clearance");
 std::cout<<"PASS shared cruise XY limits, proportional return, and configurable ascent pause distance\n";
 begin_continuous(4.0);
 check(t.detour_stopping_&&t.detour_request_.action==Request::ASCEND,
       "capacity test starts while the tracker sends PREPARE_ASCENT");
 const std::string capacity_fault="detour_map_map_capacity_exceeded";
 send_clock_result(clock,clock-.3,clock,t.task_id_,"/wrong_detector",Result::INVALID,"",0,capacity_fault);
 check(!t.detour_human_,"reject capacity fault from an unauthorized publisher");
 send_clock_result(clock,clock-.3,clock,t.task_id_,"/forward_detour",Result::INVALID,"",0,capacity_fault);
 check(t.detour_human_&&!t.detour_have_result_&&zero_xyz(command_at(clock)),
       "a matching capacity fault without a lease stops during PREPARE_ASCENT");
 std::cout<<"PASS production detour actual Tracker checks="<<checks<<"\n";
 return 0;
}catch(const std::exception&e){std::cerr<<"FAIL "<<e.what()<<"\n";return 1;}}
