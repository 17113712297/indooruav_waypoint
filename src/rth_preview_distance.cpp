#include "indooruav_waypoint/return_budget_observation.hpp"
#include <yaml-cpp/yaml.h>
#include <iostream>
#include <stdexcept>
#include <vector>

struct Point {
    double x_m, y_m, z_m;
    bool stop;
};

// Offline only. Use the tracker distance code without starting the tracker.
int main(int argc, char** argv) {
    if (argc != 3) return 2;
    try {
        const std::string number(argv[2]);
        if (number.empty() || number.find_first_not_of("0123456789") != std::string::npos)
            throw std::runtime_error("请输入停留点编号");
        const auto target = std::stoul(number);
        const auto nodes = YAML::LoadFile(argv[1])["waypoints"];
        if (!nodes.IsSequence() || !nodes.size() || nodes.size() > 4096)
            throw std::runtime_error("航线需包含 1 至 4096 个航点");
        std::vector<Point> route;
        for (const auto& node : nodes) {
            if (!node["stop"] || !node["stop"].as<bool>()) continue;
            route.push_back({node["x"].as<double>(), node["y"].as<double>(),
                             node["z"].as<double>(), true});
        }
        const auto stops = route.size();
        if (!stops) throw std::runtime_error("此航线没有停留点");
        if (!target || target > stops)
            throw std::runtime_error("停留点编号应为 1 至 " + std::to_string(stops));
        const auto d = indooruav_waypoint::return_budget::stopDistances(route, target - 1);
        if (!d.valid) throw std::runtime_error("停留点坐标或航线长度无效");
        std::cout << stops << " " << static_cast<uint64_t>(std::ceil(d.total_m * 1000.))
                  << " " << static_cast<uint64_t>(std::ceil(d.progress_m * 1000.)) << "\n";
    } catch (const YAML::Exception& e) {
        std::cerr << "无法解析航线，请检查 YAML 和停留点坐标。 " << e.what() << "\n";
        return 1;
    } catch (const std::exception& e) {
        std::cerr << e.what() << "\n";
        return 1;
    }
    return 0;
}
