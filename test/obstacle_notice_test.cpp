// Standalone synthetic sequences. No ROS, sensors, actuators or hardware.
#include <cassert>
#include "indooruav_waypoint/obstacle_notice.hpp"
int main() {
  indooruav_waypoint::ObstacleNotice n;
  n.scope("inspection");
  n.paused(false,1); assert(n.state(1)==0);                  // manual pause
  n.blocked(); assert(n.state(10)==0);                // planning is not execution
  n.executing(20); auto id=n.event(); assert(id>0 && n.state(21)==1);
  n.executing(22); assert(n.event()==id);             // repeated heartbeat
  n.failed("no_certified_detour",23); assert(n.state(23)==0);
  n.paused(true,23); assert(n.state(23)==3 && n.event()==id);
  n.resumed(); assert(n.state(24)==4);
  n.hover(30); auto hover=n.event(); assert(hover>id && n.state(32)==2);
  assert(n.state(4000)==0 && n.event()==hover);       // lost evidence, not clear
  n.hover(4100); assert(n.event()==hover && n.state(4101)==2);
  n.clearHover(100); n.clearHover(100); assert(n.state(4102)==2); // duplicate scan is not clearance
  n.clearHover(0); n.clearHover(101); assert(n.state(4102)==2); // invalid/turning clears evidence
  n.clearHover(102); assert(n.state(4102)==4);
  n.blocked(); n.failed("detour_reply_timeout",4103); n.paused(true,4103);
  assert(n.state(4103)!=3);                            // unknown is not a failed avoidance
  n.scope("late"); n.blocked(); n.failed("no_certified_detour",10); n.paused(true,8000);
  assert(n.state(8000)!=3); // a later/unrelated pause cannot confirm a stale failure
  n.scope("manual"); n.blocked(); n.failed("no_certified_detour",100); n.paused(false,101);
  assert(n.state(101)!=3);  // tracker did not have its detour-fault latch on entry to PAUSED
  n.scope("new mission"); n.executing(4200); assert(n.state(4200)==0);
}
