#include "utils.h"

#include <algorithm>
#include <cmath>
#include <cctype>
#include <cstdint>
#include <cstring>
#include <limits>
#include <vector>

#include <sensor_msgs/msg/point_field.hpp>

namespace
{
std::string toLower(std::string value)
{
    std::transform(value.begin(), value.end(), value.begin(), [](unsigned char c) {
        return static_cast<char>(std::tolower(c));
    });
    return value;
}

const sensor_msgs::msg::PointField *findField(const sensor_msgs::msg::PointCloud2 &msg, const std::string &name)
{
    if (name.empty())
        return nullptr;

    for (const auto &field : msg.fields)
    {
        if (field.name == name)
            return &field;
    }
    return nullptr;
}

const sensor_msgs::msg::PointField *findField(const sensor_msgs::msg::PointCloud2 &msg, const std::vector<std::string> &names)
{
    for (const auto &name : names)
    {
        if (const auto *field = findField(msg, name))
            return field;
    }
    return nullptr;
}

bool hostIsBigEndian()
{
    const uint16_t value = 0x0102;
    return reinterpret_cast<const uint8_t *>(&value)[0] == 0x01;
}

template <typename T>
T readScalar(const uint8_t *ptr, bool cloud_bigendian)
{
    T value;
    std::memcpy(&value, ptr, sizeof(T));
    if (cloud_bigendian != hostIsBigEndian())
    {
        auto *bytes = reinterpret_cast<uint8_t *>(&value);
        std::reverse(bytes, bytes + sizeof(T));
    }
    return value;
}

bool readFieldAsDouble(const uint8_t *point_data, const sensor_msgs::msg::PointField &field, bool cloud_bigendian, double &value)
{
    const uint8_t *ptr = point_data + field.offset;
    using sensor_msgs::msg::PointField;
    switch (field.datatype)
    {
    case PointField::INT8:
        value = static_cast<double>(readScalar<int8_t>(ptr, cloud_bigendian));
        return true;
    case PointField::UINT8:
        value = static_cast<double>(readScalar<uint8_t>(ptr, cloud_bigendian));
        return true;
    case PointField::INT16:
        value = static_cast<double>(readScalar<int16_t>(ptr, cloud_bigendian));
        return true;
    case PointField::UINT16:
        value = static_cast<double>(readScalar<uint16_t>(ptr, cloud_bigendian));
        return true;
    case PointField::INT32:
        value = static_cast<double>(readScalar<int32_t>(ptr, cloud_bigendian));
        return true;
    case PointField::UINT32:
        value = static_cast<double>(readScalar<uint32_t>(ptr, cloud_bigendian));
        return true;
    case PointField::FLOAT32:
        value = static_cast<double>(readScalar<float>(ptr, cloud_bigendian));
        return true;
    case PointField::FLOAT64:
        value = readScalar<double>(ptr, cloud_bigendian);
        return true;
    default:
        return false;
    }
}

double convertTimeToSeconds(double value, const std::string &unit)
{
    const std::string lower_unit = toLower(unit);
    if (lower_unit == "ns" || lower_unit == "nanosecond" || lower_unit == "nanoseconds")
        return value * 1e-9;
    if (lower_unit == "us" || lower_unit == "microsecond" || lower_unit == "microseconds")
        return value * 1e-6;
    if (lower_unit == "ms" || lower_unit == "millisecond" || lower_unit == "milliseconds")
        return value * 1e-3;
    return value;
}

size_t pointDataOffset(const sensor_msgs::msg::PointCloud2 &msg, size_t index)
{
    const size_t row = index / msg.width;
    const size_t col = index % msg.width;
    return row * msg.row_step + col * msg.point_step;
}
} // namespace

pcl::PointCloud<pcl::PointXYZINormal>::Ptr Utils::livox2PCL(const livox_ros_driver2::msg::CustomMsg::SharedPtr msg, int filter_num, double min_range, double max_range)
{
    pcl::PointCloud<pcl::PointXYZINormal>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZINormal>);
    filter_num = std::max(1, filter_num);
    int point_num = msg->point_num;
    cloud->reserve(point_num / filter_num + 1);
    for (int i = 0; i < point_num; i += filter_num)
    {
        if ((msg->points[i].line < 4) && ((msg->points[i].tag & 0x30) == 0x10 || (msg->points[i].tag & 0x30) == 0x00))
        {

            float x = msg->points[i].x;
            float y = msg->points[i].y;
            float z = msg->points[i].z;
            if (x * x + y * y + z * z < min_range * min_range || x * x + y * y + z * z > max_range * max_range)
                continue;
            pcl::PointXYZINormal p;
            p.x = x;
            p.y = y;
            p.z = z;
            p.intensity = msg->points[i].reflectivity;
            p.curvature = msg->points[i].offset_time / 1000000.0f;
            cloud->push_back(p);
        }
    }
    return cloud;
}

PointCloud2ConvertResult Utils::pointCloud2ToPCL(const sensor_msgs::msg::PointCloud2::SharedPtr msg, const PointCloud2ConvertConfig &config)
{
    PointCloud2ConvertResult result;
    result.cloud.reset(new pcl::PointCloud<pcl::PointXYZINormal>);
    if (!msg)
        return result;

    result.cloud_start_time = Utils::getSec(msg->header);
    const size_t point_num = static_cast<size_t>(msg->width) * static_cast<size_t>(msg->height);
    const int filter_num = std::max(1, config.filter_num);
    if (point_num == 0 || msg->point_step == 0 || msg->width == 0)
        return result;

    const auto *x_field = findField(*msg, "x");
    const auto *y_field = findField(*msg, "y");
    const auto *z_field = findField(*msg, "z");
    if (!x_field || !y_field || !z_field)
        return result;

    const auto *intensity_field = findField(*msg, {config.intensity_field, "intensity", "reflectivity"});
    const auto *ring_field = findField(*msg, {config.ring_field, "ring", "line", "laser_id", "channel"});
    const auto *time_field = findField(*msg, {config.time_field, "timestamp", "time", "t", "offset_time"});
    const bool use_ring_filter = ring_field && (config.ring_filter_min >= 0 || config.ring_filter_max >= 0);
    const double min_range_sq = config.min_range * config.min_range;
    const double max_range_sq = config.max_range * config.max_range;

    auto readPointBase = [&](size_t index, double &x, double &y, double &z, double &ring) -> bool {
        const size_t offset = pointDataOffset(*msg, index);
        if (offset + msg->point_step > msg->data.size())
            return false;
        const uint8_t *point_data = msg->data.data() + offset;
        if (!readFieldAsDouble(point_data, *x_field, msg->is_bigendian, x) ||
            !readFieldAsDouble(point_data, *y_field, msg->is_bigendian, y) ||
            !readFieldAsDouble(point_data, *z_field, msg->is_bigendian, z))
            return false;

        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z))
            return false;

        const double range_sq = x * x + y * y + z * z;
        if (range_sq < min_range_sq || range_sq > max_range_sq)
            return false;

        if (use_ring_filter)
        {
            if (!readFieldAsDouble(point_data, *ring_field, msg->is_bigendian, ring))
                return false;
            if ((config.ring_filter_min >= 0 && ring < config.ring_filter_min) ||
                (config.ring_filter_max >= 0 && ring > config.ring_filter_max))
                return false;
        }

        return true;
    };

    double min_point_time = std::numeric_limits<double>::max();
    bool found_point_time = false;
    if (time_field)
    {
        for (size_t i = 0; i < point_num; i += static_cast<size_t>(filter_num))
        {
            double x = 0.0, y = 0.0, z = 0.0, ring = 0.0;
            if (!readPointBase(i, x, y, z, ring))
                continue;

            const size_t offset = pointDataOffset(*msg, i);
            const uint8_t *point_data = msg->data.data() + offset;
            double raw_time = 0.0;
            if (!readFieldAsDouble(point_data, *time_field, msg->is_bigendian, raw_time))
                continue;

            const double time_sec = convertTimeToSeconds(raw_time, config.time_unit);
            if (!std::isfinite(time_sec))
                continue;

            min_point_time = std::min(min_point_time, time_sec);
            found_point_time = true;
        }
    }

    const std::string time_mode = toLower(config.time_mode);
    bool time_is_absolute = false;
    if (found_point_time)
    {
        if (time_mode == "absolute")
        {
            time_is_absolute = true;
            if (result.cloud_start_time > 100000.0 && min_point_time < 100000.0)
                time_is_absolute = false;
        }
        else if (time_mode == "auto")
        {
            time_is_absolute = min_point_time > 100000.0;
        }

        if (time_is_absolute)
            result.cloud_start_time = min_point_time;
    }

    result.cloud->reserve(point_num / static_cast<size_t>(filter_num) + 1);
    for (size_t i = 0; i < point_num; i += static_cast<size_t>(filter_num))
    {
        double x = 0.0, y = 0.0, z = 0.0, ring = 0.0;
        if (!readPointBase(i, x, y, z, ring))
            continue;

        const size_t offset = pointDataOffset(*msg, i);
        const uint8_t *point_data = msg->data.data() + offset;

        pcl::PointXYZINormal p;
        p.x = static_cast<float>(x);
        p.y = static_cast<float>(y);
        p.z = static_cast<float>(z);
        p.intensity = 0.0f;

        if (intensity_field)
        {
            double intensity = 0.0;
            if (readFieldAsDouble(point_data, *intensity_field, msg->is_bigendian, intensity) && std::isfinite(intensity))
                p.intensity = static_cast<float>(intensity);
        }

        double offset_sec = 0.0;
        if (time_field && found_point_time)
        {
            double raw_time = 0.0;
            if (readFieldAsDouble(point_data, *time_field, msg->is_bigendian, raw_time))
            {
                const double point_time_sec = convertTimeToSeconds(raw_time, config.time_unit);
                offset_sec = time_is_absolute ? point_time_sec - result.cloud_start_time : point_time_sec;
            }
        }
        else if (point_num > 1)
        {
            offset_sec = static_cast<double>(i) / static_cast<double>(point_num - 1) * config.scan_period;
        }

        if (!std::isfinite(offset_sec) || offset_sec < 0.0)
            offset_sec = 0.0;
        p.curvature = static_cast<float>(offset_sec * 1000.0);
        result.cloud->push_back(p);
    }

    return result;
}

double Utils::getSec(const std_msgs::msg::Header &header)
{
    return static_cast<double>(header.stamp.sec) + static_cast<double>(header.stamp.nanosec) * 1e-9;
}
builtin_interfaces::msg::Time Utils::getTime(const double &sec)
{
    builtin_interfaces::msg::Time time_msg;
    time_msg.sec = static_cast<int32_t>(sec);
    time_msg.nanosec = static_cast<uint32_t>((sec - time_msg.sec) * 1e9);
    return time_msg;
}
