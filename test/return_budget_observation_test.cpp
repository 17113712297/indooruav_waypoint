// Offline contract; compile/run only when the experiment window permits.
#include "indooruav_waypoint/return_budget_observation.hpp"
#include <cassert>
#include <vector>
#include <limits>
#include <cmath>
using namespace indooruav_waypoint::return_budget;
struct P { double x_m,y_m,z_m; bool stop=true; };
int main() {
  std::vector<P> route{{0,0,0},{10,0,0},{10,0,10}};
  // Only stops contribute. A target between stops counts the whole leg to the next stop.
  std::vector<P> stops{{-7,1,2,false},{0,0,0},{0,50,10,false},{1,80,5,false},
                       {3,4,0},{3,4,12},{7,9,15,false}};
  for (std::size_t i=0;i<=stops.size();++i) {
    const auto b=stopDistances(stops,i);
    const double expected=i<2 ? 0. : (i<=4 ? 5. : 17.);
    assert(b.valid && b.total_m==17 && b.progress_m==expected && b.return_m==expected);
  }
  assert(!stopDistances(stops,stops.size()+1).valid);
  assert(!stopDistances(std::vector<P>{{0,0,0,false}},0).valid);
  const auto single=stopDistances(std::vector<P>{{0,0,0},{9,1,2,false}},1);
  assert(single.valid && single.progress_m==0 && single.return_m==0 && single.total_m==0);
  assert(!stopDistances(std::vector<P>{{0,0,0},{NAN,2,3}},1).valid);
  assert(!stopDistances(std::vector<P>{{0,0,0},{1000001,0,0}},1).valid);
  // 路程显示不依赖位置有效性，直接发起返航仍须通过原有检查。
  assert(stopDistances(route,1).progress_m==10);
  auto a=observe(route,1,5,0,0,0.2);
  assert(a.valid && std::fabs(a.total_m-20)<1e-8 && std::fabs(a.progress_m-5)<1e-8 && std::fabs(a.return_m-5)<1e-8);
  auto b=observe(route,2,10,0,3,0.2);
  assert(b.valid && std::fabs(b.progress_m-13)<1e-8 && std::fabs(b.return_m-13)<1e-8);
  assert(!observe(route,1,5,2,0,0.2).valid);
  assert(!observe(route,0,1,0,0,0.2).valid);
  auto e=observe(route,route.size(),10,0,10,0.2);
  assert(e.valid && std::fabs(e.progress_m-20)<1e-8 && std::fabs(e.return_m-20)<1e-8);
  assert(!observe(route,1,std::numeric_limits<double>::quiet_NaN(),0,0,0.2).valid);
  assert(!observe(route,route.size()+1,0,0,0,0.2).valid);
  std::vector<P> repeated{{0,0,0},{0,0,0},{10,0,0}};
  assert(observe(repeated,1,0,0,0,0.2).valid);
  assert(!observe(repeated,1,1,0,0,0.2).valid);
}
