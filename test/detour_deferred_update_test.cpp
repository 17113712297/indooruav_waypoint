// 待处理绕障结果被新结果替换前的兼容判定回归测试。
// 复现 2026-12-16 15:45 实机故障：同一 header.stamp 下 source_stamp 正常推进，
// 却被第 47 行无条件判为冲突，导致 detour_human_ 永久置位、整段航程卡死。
#include <indooruav_waypoint/detour_evidence.hpp>
#include <cstdio>
#include <stdexcept>
#include <string>

using indooruav_waypoint::ClassifyDeferredUpdate;
using indooruav_waypoint::DetourDeferredUpdate;

namespace {

void ck(bool ok, const std::string& why) {
    if (!ok) throw std::runtime_error(why);
}

// 构造一条结果：只填判定会读到的字段。
indooruav_waypoint::DeferredUpdateResult make(std::uint64_t header_ns, std::uint64_t source_ns,
                                              std::uint64_t valid_until_ns, int status,
                                              const std::string& reason,
                                              const char* frame = "map") {
    indooruav_waypoint::DeferredUpdateResult r;
    r.header.stamp_ns = header_ns;
    r.header.frame_id = frame;
    r.source_stamp_ns = source_ns;
    r.valid_until_ns = valid_until_ns;
    r.status = status;
    r.reason = reason;
    return r;
}


const char* name(DetourDeferredUpdate v) {
    switch (v) {
    case DetourDeferredUpdate::Ignore: return "Ignore";
    case DetourDeferredUpdate::Replace: return "Replace";
    case DetourDeferredUpdate::Conflict: return "Conflict";
    }
    return "?";
}

int checks = 0;

void expect(DetourDeferredUpdate got, DetourDeferredUpdate want, const std::string& why) {
    ++checks;
    if (got != want)
        throw std::runtime_error(why + ": expected " + name(want) + " got " + name(got));
}

// 本次故障的真实数值：header 均 99.988，pending.source 99.825995，
// incoming.source 99.929995，valid_until 均 100.238，VERIFY / CLEAR / verified_detour。
indooruav_waypoint::DeferredUpdateRequest fault_request() {
    indooruav_waypoint::DeferredUpdateRequest q;
    q.action = indooruav_waypoint::DeferredUpdateRequest::VERIFY;
    return q;
}

indooruav_waypoint::DeferredUpdateResult fault_pending() {
    return make(99988000000ull, 99825995003ull, 100238000000ull, 1, "verified_detour");
}

indooruav_waypoint::DeferredUpdateResult fault_incoming() {
    return make(99988000000ull, 99929995003ull, 100238000000ull, 1, "verified_detour");
}

} // namespace

int main() {
    try {
        const double gap = .02;          // kSimClockGapSeconds
        const auto q = fault_request();
        const auto pending = fault_pending();
        const auto incoming = fault_incoming();

        // ---- 1. 故障复现：同 header、来源推进、内容一致 → 必须 Replace 而非 Conflict ----
        expect(ClassifyDeferredUpdate(q, incoming, pending, 99988000000ull, gap, false, true),
               DetourDeferredUpdate::Replace,
               "repro: same header stamp with advanced source must replace");

        // valid_until 相同也算证据更新，不得因此判冲突。
        expect(ClassifyDeferredUpdate(q, incoming, pending, 99988000000ull, gap, false, false),
               DetourDeferredUpdate::Replace,
               "repro: identical valid_until still replaces (lease not extended)");

        // ---- 2. 反例：同一发布时间但来源倒退 → Conflict ----
        auto backward = incoming;
        backward.source_stamp_ns = 99700000000ull;
        expect(ClassifyDeferredUpdate(q, backward, pending, 99988000000ull, gap, false, true),
               DetourDeferredUpdate::Conflict, "reverse: source stamp regressed");

        // 来源时间不推进（完全相等）但 header 相等：属于同一份证据，判定回落到同一证据分支。
        auto same_source = incoming;
        same_source.source_stamp_ns = pending.source_stamp_ns;
        expect(ClassifyDeferredUpdate(q, same_source, pending, 99988000000ull, gap, false, true),
               DetourDeferredUpdate::Conflict,
               "reverse: identical evidence with identical lease is not a refresh");

        // ---- 3. 反例：内容冲突 → Conflict ----
        auto other_status = incoming;
        other_status.status = 2; // BLOCKED
        expect(ClassifyDeferredUpdate(q, other_status, pending, 99988000000ull, gap, false, true),
               DetourDeferredUpdate::Conflict, "content: status changed");

        auto other_reason = incoming;
        other_reason.reason = "path_blocked";
        expect(ClassifyDeferredUpdate(q, other_reason, pending, 99988000000ull, gap, false, true),
               DetourDeferredUpdate::Conflict, "content: reason changed");

        auto other_goals = incoming;
        other_goals.goals.push_back({1.0,2.0,3.0});
        expect(ClassifyDeferredUpdate(q, other_goals, pending, 99988000000ull, gap, false, true),
               DetourDeferredUpdate::Conflict, "content: VERIFY goals gained geometry");

        auto other_rejoin = incoming;
        other_rejoin.rejoin_offset = 3;
        expect(ClassifyDeferredUpdate(q, other_rejoin, pending, 99988000000ull, gap, false, true),
               DetourDeferredUpdate::Conflict, "content: rejoin offset changed");

        // ---- 4. 反例：坐标系不同 → Conflict ----
        auto other_frame = incoming;
        other_frame.header.frame_id = "world";
        expect(ClassifyDeferredUpdate(q, other_frame, pending, 99988000000ull, gap, false, true),
               DetourDeferredUpdate::Conflict, "frame: frame_id changed");

        // ---- 5. 反例：证据过期（valid_until 不晚于 now）→ Conflict ----
        auto expired = incoming;
        expired.valid_until_ns = 99900000000ull;
        expect(ClassifyDeferredUpdate(q, expired, pending, 99988000000ull, gap, false, true),
               DetourDeferredUpdate::Conflict, "expiry: incoming lease already expired");

        // ---- 6. 反例：时间戳超前超过容差 / 零时间戳 → Conflict ----
        auto future = incoming;
        future.header.stamp_ns = 100500000000ull;
        expect(ClassifyDeferredUpdate(q, future, pending, 99988000000ull, gap, false, true),
               DetourDeferredUpdate::Conflict, "clock: header stamp ahead beyond tolerance");

        auto zero_header = incoming;
        zero_header.header.stamp_ns = 0;
        expect(ClassifyDeferredUpdate(q, zero_header, pending, 99988000000ull, gap, false, true),
               DetourDeferredUpdate::Conflict, "clock: zero header stamp");

        // ---- 7. 顺序：发布时间更早 = 重放/乱序 → Ignore ----
        auto earlier = incoming;
        earlier.header.stamp_ns = 99900000000ull;
        earlier.source_stamp_ns = 99760000000ull;
        expect(ClassifyDeferredUpdate(q, earlier, pending, 99988000000ull, gap, false, true),
               DetourDeferredUpdate::Ignore, "order: earlier publish stamp ignored");

        // ---- 8. header 前进路径不得回归：来源不推进仍 Conflict，正常推进仍 Replace ----
        auto advanced = make(100050000000ull, 99985000000ull, 100300000000ull, 1, "verified_detour");
        expect(ClassifyDeferredUpdate(q, advanced, pending, 100050000000ull, gap, false, true),
               DetourDeferredUpdate::Replace, "forward: advanced header and source replace");
        auto advanced_but_flat_source = advanced;
        advanced_but_flat_source.source_stamp_ns = pending.source_stamp_ns;
        expect(ClassifyDeferredUpdate(q, advanced_but_flat_source, pending, 100050000000ull,
                                      gap, false, true),
               DetourDeferredUpdate::Conflict, "forward: header advanced but source flat");

        // ---- 9. 动作语义：ASCEND 形态非法仍 Conflict；形态合法且内容一致才 Replace ----
        indooruav_waypoint::DeferredUpdateRequest ascend;
        ascend.action = indooruav_waypoint::DeferredUpdateRequest::ASCEND;
        auto ascent_pending = make(99988000000ull, 99825995003ull, 100238000000ull, 5, "ascend_clear");
        auto ascent_incoming = make(99988000000ull, 99929995003ull, 100238000000ull, 5, "ascend_clear");
        expect(ClassifyDeferredUpdate(ascend, ascent_incoming, ascent_pending,
                                      99988000000ull, gap, false, true),
               DetourDeferredUpdate::Conflict, "ascend: invalid clearance shape conflicts");
        expect(ClassifyDeferredUpdate(ascend, ascent_incoming, ascent_pending,
                                     99988000000ull, gap, true, true),
               DetourDeferredUpdate::Replace, "ascend: valid shape and same content replaces");

        // 连续爬升允许状态随实测推进（CLEAR → ASCENT_CLEAR），由形态校验把关。
        auto ascent_from_clear = ascent_incoming;
        auto pending_clear = ascent_pending;
        pending_clear.status = 1; // CLEAR
        expect(ClassifyDeferredUpdate(ascend, ascent_from_clear, pending_clear,
                                     99988000000ull, gap, true, true),
               DetourDeferredUpdate::Replace, "ascend: status may advance with valid shape");
        expect(ClassifyDeferredUpdate(ascend, ascent_from_clear, pending_clear,
                                     99988000000ull, gap, false, true),
               DetourDeferredUpdate::Conflict, "ascend: status advance still needs valid shape");

        // ---- 10. 动作语义：TRACK 几何变化 → Conflict ----
        indooruav_waypoint::DeferredUpdateRequest track;
        track.action = indooruav_waypoint::DeferredUpdateRequest::TRACK;
        auto track_pending = make(99988000000ull, 99825995003ull, 100238000000ull, 1, "verified_detour");
        auto track_incoming = make(99988000000ull, 99929995003ull, 100238000000ull, 1, "verified_detour");
        track_incoming.goals.push_back({7.0,8.0,9.0});
        expect(ClassifyDeferredUpdate(track, track_incoming, track_pending,
                                      99988000000ull, gap, false, true),
               DetourDeferredUpdate::Conflict, "track: geometry change conflicts");
        track_incoming.goals.clear();
        expect(ClassifyDeferredUpdate(track, track_incoming, track_pending,
                                      99988000000ull, gap, false, true),
               DetourDeferredUpdate::Replace, "track: identical geometry replaces");

        // ---- 11. PREPARE 类不授权运动，同 header 更新不得放行 ----
        indooruav_waypoint::DeferredUpdateRequest prepare;
        prepare.action = indooruav_waypoint::DeferredUpdateRequest::PREPARE_ASCENT;
        auto prep_pending = make(99988000000ull, 99825995003ull, 100238000000ull, 1, "verified_detour");
        auto prep_incoming = make(99988000000ull, 99929995003ull, 100238000000ull, 1, "verified_detour");
        expect(ClassifyDeferredUpdate(prepare, prep_incoming, prep_pending,
                                      99988000000ull, gap, false, true),
               DetourDeferredUpdate::Conflict, "prepare: never authorized by refresh");

        std::printf("detour_deferred_update_test: %d checks passed\n", checks);
        return 0;
    } catch (const std::exception& e) {
        std::printf("FAILED: %s\n", e.what());
        return 1;
    }
}
