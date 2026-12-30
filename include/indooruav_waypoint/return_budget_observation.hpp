#pragma once
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace indooruav_waypoint { namespace return_budget {

struct Observation { bool valid=false; double total_m=0., progress_m=0., return_m=0.; };
constexpr double kMaxRouteMeters = 1000000.;
// Display only. Index is the current target in the unmodified active route.
// While approaching a pass-through, count the full leg to the following stop.
template<class Route>
Observation stopDistances(const Route& route, std::size_t index) {
    if (route.empty() || route.size()>4096 || index>route.size()) return {};
    Observation out;
    std::size_t previous=route.size();
    for (std::size_t i=0;i<route.size();++i) {
        const auto& b=route[i];
        if (!b.stop) continue;
        if (!std::isfinite(b.x_m) || !std::isfinite(b.y_m) || !std::isfinite(b.z_m)) return {};
        if (previous<route.size()) {
            const auto& a=route[previous];
            out.total_m+=std::hypot(std::hypot(b.x_m-a.x_m,b.y_m-a.y_m),b.z_m-a.z_m);
            if (!std::isfinite(out.total_m) || out.total_m>kMaxRouteMeters) return {};
            if (previous<index) out.progress_m=out.total_m;
        }
        previous=i;
    }
    out.valid=previous<route.size();
    out.return_m=out.progress_m;
    return out;
}

// Original pose projection only qualifies an operator's one-click request.
// Never use the stop-based distance as evidence of actual progress.
template<class Route>
Observation observe(const Route& route, std::size_t index,
                    double x, double y, double z, double tolerance) {
    Observation out;
    if (route.size()<2 || route.size()>4096 || index>route.size() ||
        !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) ||
        !std::isfinite(tolerance) || tolerance<=0.) return out;
    const auto dist=[](double a,double b,double c) {
        return std::hypot(std::hypot(a,b),c);
    };
    for (const auto& p : route)
        if (!std::isfinite(p.x_m)||!std::isfinite(p.y_m)||!std::isfinite(p.z_m)) return out;
    const std::size_t previous=index==0 ? 0 : index-1;
    double prefix=0., total=0.;
    for (std::size_t i=1;i<route.size();++i) {
        const auto& a=route[i-1]; const auto& b=route[i];
        const double d=dist(b.x_m-a.x_m,b.y_m-a.y_m,b.z_m-a.z_m);
        total+=d;
        if (i<=previous) prefix+=d;
        if (!std::isfinite(total)||total>kMaxRouteMeters) return out;
    }
    if (!(total>0.)) return out;
    const auto& a=route[previous];
    const double px=x-a.x_m, py=y-a.y_m, pz=z-a.z_m;
    double completed=prefix;
    double deviation=dist(px,py,pz);
    if (index>0 && index<route.size()) {
        const auto& b=route[index];
        const double dx=b.x_m-a.x_m, dy=b.y_m-a.y_m, dz=b.z_m-a.z_m;
        const double length=dist(dx,dy,dz);
        if (length>0.) {
            const double f=std::max(0.,std::min(1.,(px*dx+py*dy+pz*dz)/(length*length)));
            completed+=f*length;
            deviation=dist(px-f*dx,py-f*dy,pz-f*dz);
        }
    }
    const double ret=prefix+dist(px,py,pz);
    if (!std::isfinite(deviation)||deviation>tolerance ||
        !std::isfinite(ret)||ret>kMaxRouteMeters) return out;
    out.valid=true; out.total_m=total; out.progress_m=std::min(total,completed);
    out.return_m=ret;
    return out;
}
}}  // namespace indooruav_waypoint::return_budget
