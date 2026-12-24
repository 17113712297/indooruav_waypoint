#pragma once
#include <cstdint>
#include <cstring>
#include <string>

namespace indooruav_waypoint {
// Read-only presentation state. No command output, service clients, navigation or sensor dependencies.
class ObstacleNotice {
public:
    void scope(const std::string& task) {
        if (task == task_) return;
        task_ = task; code_=0; kind_=None; incident_=false; candidate_=false; pending_failure_=false;
    }
    void blocked() { if (!task_.empty()) candidate_=true; }
    void executing(std::uint64_t now) {
        if (!candidate_ || pending_failure_) return;
        set(Detour,1,now);
    }
    void failed(const char* reason,std::uint64_t now) {
        if (!candidate_ || !reason) return;
        // A timeout or unrelated fault is not evidence that obstacle detouring geometrically failed.
        pending_failure_ = !std::strcmp(reason,"no_certified_detour")
            || !std::strcmp(reason,"ascent_cap_without_horizontal_clearance")
            || !std::strcmp(reason,"ascent_vertical_sweep_not_clear")
            || !std::strcmp(reason,"ascent_departure_unavailable")
            || !std::strcmp(reason,"detour_sweep_not_clear")
            || !std::strcmp(reason,"invalid_detour_rejoin")
            || !std::strcmp(reason,"invalid_detour_geometry")
            || !std::strcmp(reason,"invalid_detour_plan")
            || !std::strcmp(reason,"detour_ascent_rejoin_height_incompatible");
        failure_at_=now;
        if (incident_ && kind_==Detour) code_=0;
    }
    void paused(bool actual_detour_fault,std::uint64_t now) {
        if (pending_failure_ && candidate_ && actual_detour_fault && now>=failure_at_ && now-failure_at_<=5000)
            set(Detour,3,0);
        else if (incident_ && kind_==Detour) code_=0; // ordinary pause; cause not attributed
    }
    void hover(std::uint64_t now) {
        prior_clear_=0;
        if (!task_.empty() && !(kind_==Detour && pending_failure_)) set(Hover,2,now);
    }
    void clearHover(std::uint64_t scan_ns) {
        if(kind_!=Hover || !incident_) return;
        if(!scan_ns) { prior_clear_=0; return; }
        if(scan_ns<=prior_clear_) return; // repeated diagnostic heartbeat, not a new scan
        if(prior_clear_ && scan_ns-prior_clear_<=2000000000ULL) finish();
        else prior_clear_=scan_ns; // require two fresh, distinct clear observations
    }
    void rejoined() { if (kind_==Detour || candidate_) finish(); }
    void resumed() { finish(); }
    std::uint64_t event() const { return event_; }
    unsigned state(std::uint64_t now) const {
        return (code_==1 || code_==2) && (now<fresh_ || now-fresh_>2500) ? 0 : code_;
    }
private:
    enum Kind {None,Hover,Detour};
    Kind kind_=None;
    std::string task_;
    bool incident_=false, candidate_=false, pending_failure_=false;
    unsigned code_=0;
    std::uint64_t event_=0, fresh_=0, failure_at_=0, prior_clear_=0;
    void set(Kind kind,unsigned code,std::uint64_t now) {
        if(!incident_) { ++event_; incident_=true; }
        kind_=kind; code_=code; fresh_=now;
    }
    void finish() {
        if(incident_) code_=4; // explicit clearance/resumption of this incident, never an idle heartbeat
        incident_=candidate_=pending_failure_=false; kind_=None;
    }
};
}
