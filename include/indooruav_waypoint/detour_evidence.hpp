#pragma once

#include <cstdint>

namespace indooruav_waypoint {

// 绕行阶段「当前是否还有可授权运动的证据」的统一判定。
// 只有 Usable 才允许输出运动指令；Wait 表示瞬时缺证据，应由调用方零速安全等待。
enum class DetourEvidence { Usable, Wait };

struct DetourEvidenceInput {
    bool have_permit = false;          // 是否已持有一次通过校验的运动许可
    std::uint64_t now_ns = 0;
    std::uint64_t not_before_ns = 0;   // 请求生效时刻
    std::uint64_t valid_until_ns = 0;  // 运动许可到期时刻
    std::uint64_t source_stamp_ns = 0; // 许可依据的里程计时间戳
    double source_age_limit_s = 0;     // 许可依据允许的最大年龄
};

// cause 输出等待原因，用于区分诊断日志：
// awaiting_permit 尚无许可；before_not_before 请求尚未生效；
// permit_expired 许可过期；evidence_source_age 许可依据过旧。
inline DetourEvidence ClassifyDetourEvidence(const DetourEvidenceInput& in, const char** cause) {
    if (!in.have_permit) {
        if (cause) *cause = "awaiting_permit";
        return DetourEvidence::Wait;
    }
    if (in.now_ns < in.not_before_ns) {
        if (cause) *cause = "before_not_before";
        return DetourEvidence::Wait;
    }
    if (in.now_ns >= in.valid_until_ns) {
        if (cause) *cause = "permit_expired";
        return DetourEvidence::Wait;
    }
    const double age = double(static_cast<std::int64_t>(in.now_ns) -
                              static_cast<std::int64_t>(in.source_stamp_ns)) * 1e-9;
    if (age > in.source_age_limit_s) {
        if (cause) *cause = "evidence_source_age";
        return DetourEvidence::Wait;
    }
    if (cause) *cause = nullptr;
    return DetourEvidence::Usable;
}

} // namespace indooruav_waypoint
