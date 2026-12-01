#pragma once

#include "map_builder/map_builder.h"
#include <fstream>
#include <visualization_msgs/msg/marker_array.hpp>

class MappingTrace
{
public:
    explicit MappingTrace(const std::string &directory);
    void imu(const IMUData &sample);
    visualization_msgs::msg::MarkerArray frame(const SyncPackage &scan, BuilderStatus stage,
        bool initialized, IESKF &kf, const Config &config, double milliseconds,
        size_t pending_scans, const std::string &world, const builtin_interfaces::msg::Time &stamp);
    LidarDiagnostics measurement;

private:
    std::ofstream frames_, imu_;
};
