// 绕行瞬时时效的离线复现测试。不启动 ROS、不启动仿真、不依赖 master：
// 用两次实际故障日志中的时间戳直接驱动判定函数，先把故障固定下来。
#include <indooruav_avoidance/stamp_freshness.hpp>
#include <indooruav_waypoint/detour_evidence.hpp>
#include <cstdint>
#include <iostream>
#include <string>

namespace {

int failures = 0;

void Check(bool value, const std::string& why) {
    if (value) {
        std::cout << "PASS " << why << "\n";
        return;
    }
    std::cout << "FAIL " << why << "\n";
    ++failures;
}

std::uint64_t Ns(double seconds) { return std::uint64_t(seconds * 1e9 + .5); }

} // namespace

int main() {
    using indooruav_avoidance::StampFreshWithin;
    using indooruav_waypoint::ClassifyDetourEvidence;
    using indooruav_waypoint::DetourEvidence;
    using indooruav_waypoint::DetourEvidenceInput;

    // 故障一 core-ygw6nhvp.log 第 629~631 行：
    // scan_stamp=109.420 source_stamp=109.336995 publish_stamp=109.587
    // processing_ms=54.3174 odom_age_ms=250.005 odom_limit_ms=200 判 INVALID。
    const double odom = 109.336995003;
    const double publish = 109.587;
    const double route_stamp = 109.493;      // route_age_ms=94
    const double begin = publish - 0.0543174; // 单帧处理起点
    const double limit = 0.2;
    const double future = 0.05;

    // 同一份里程计，三种时间基准给出三种结论。真实失效点是「发布时刻」这一基准。
    Check(!StampFreshWithin(Ns(odom), Ns(publish), limit, future),
          "故障一：以发布时刻衡量，250ms 超过 200ms，触发 INVALID");
    Check(StampFreshWithin(Ns(odom), Ns(begin), limit, future),
          "故障一：以处理起点衡量本来就合格，仅 54ms 处理耗时把合格判成过期");
    Check(StampFreshWithin(Ns(odom), Ns(route_stamp), limit, future),
          "故障一：以航线消息自身发布时刻衡量，快照内年龄 156ms 合格");

    // 故障二 core-fvbhfscg.log 第 461~462 行：
    // permit_valid_until=69.736 控制 tick=69.738，仅过期 2ms 即人工暂停。
    DetourEvidenceInput permit;
    permit.have_permit = true;
    permit.not_before_ns = Ns(67.806);        // request_not_before
    permit.source_stamp_ns = Ns(69.326995003);
    permit.valid_until_ns = Ns(69.736);
    permit.source_age_limit_s = .5;

    const char* cause = "unset";
    permit.now_ns = Ns(69.738);
    Check(ClassifyDetourEvidence(permit, &cause) == DetourEvidence::Wait &&
              std::string(cause) == "permit_expired",
          "故障二：许可过期 2ms 应判为瞬时等待，而不是直接人工暂停");
    permit.now_ns = Ns(69.735);
    Check(ClassifyDetourEvidence(permit, &cause) == DetourEvidence::Usable,
          "故障二：许可到期前 1ms 仍然可以授权运动");
    // 零速守候期间许可绝不续期：同一许可在任何更晚时刻都不可能再变成 Usable。
    permit.now_ns = Ns(69.736);
    Check(ClassifyDetourEvidence(permit, &cause) == DetourEvidence::Wait &&
              std::string(cause) == "permit_expired",
          "许可到期时刻起立即失效，不存在任何续期路径");
    permit.now_ns = Ns(69.900);
    Check(ClassifyDetourEvidence(permit, &cause) == DetourEvidence::Wait &&
              std::string(cause) == "permit_expired",
          "许可过期后不会因等待而重新可用");

    // 其余等待原因必须彼此可区分。
    DetourEvidenceInput none;
    none.now_ns = Ns(10);
    Check(ClassifyDetourEvidence(none, &cause) == DetourEvidence::Wait &&
              std::string(cause) == "awaiting_permit",
          "尚未收到任何许可时应等待而不是暂停");

    DetourEvidenceInput early = permit;
    early.now_ns = Ns(69.0);
    early.valid_until_ns = Ns(75.0);
    early.not_before_ns = Ns(69.5);
    Check(ClassifyDetourEvidence(early, &cause) == DetourEvidence::Wait &&
              std::string(cause) == "before_not_before",
          "请求尚未生效时应等待");

    DetourEvidenceInput aged = permit;
    aged.now_ns = Ns(69.0);
    aged.not_before_ns = Ns(67.806);
    aged.source_stamp_ns = Ns(68.0);
    aged.valid_until_ns = Ns(75.0);
    aged.source_age_limit_s = .5;
    Check(ClassifyDetourEvidence(aged, &cause) == DetourEvidence::Wait &&
              std::string(cause) == "evidence_source_age",
          "许可依据过旧时应等待");

    // 检测端里程计时间戳超前：容差内不算异常，超出容差必须判失败，不能当作普通过期。
    const double ahead = 109.587 + 0.02;
    Check(StampFreshWithin(Ns(ahead), Ns(publish), limit, future),
          "里程计时间戳在 future_tolerance 内超前时不算失效");
    const double far_ahead = 109.587 + 0.2;
    Check(!StampFreshWithin(Ns(far_ahead), Ns(publish), limit, future),
          "里程计时间戳超前超过 future_tolerance 时必须判失效");

    if (failures) {
        std::cout << "FAILED " << failures << " checks\n";
        return 1;
    }
    std::cout << "PASS detour transient evidence reproduction\n";
    return 0;
}
