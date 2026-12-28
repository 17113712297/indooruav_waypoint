// Offline contract; compile/run only when the experiment window permits.
#include "indooruav_waypoint/return_budget_observation.hpp"
#include <cassert>
#include <vector>
#include <limits>
#include <cmath>
using namespace indooruav_waypoint::return_budget;
struct P { double x_m,y_m,z_m; };
int main() {
  std::vector<P> route{{0,0,0},{10,0,0},{10,0,10}};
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
