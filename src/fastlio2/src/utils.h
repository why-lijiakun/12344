#pragma once
#include <iomanip>
#include <iostream>
#include <string>
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <std_msgs/msg/header.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <builtin_interfaces/msg/time.hpp>

#define RESET "\033[0m"
#define BLACK "\033[30m"  /* Black */
#define RED "\033[31m"    /* Red */
#define GREEN "\033[32m"  /* Green */
#define YELLOW "\033[33m" /* Yellow */
#define BLUE "\033[34m"   /* Blue */
#define PURPLE "\033[35m" /* Purple */
#define CYAN "\033[36m"   /* Cyan */
#define WHITE "\033[37m"  /* White */

struct PointCloud2ConvertConfig
{
    int filter_num = 1;
    double min_range = 0.5;
    double max_range = 100.0;
    double scan_period = 0.1;
    std::string time_field = "timestamp";
    std::string time_unit = "s";
    std::string time_mode = "auto";
    std::string intensity_field = "intensity";
    std::string ring_field = "ring";
    int ring_filter_min = -1;
    int ring_filter_max = -1;
};

struct PointCloud2ConvertResult
{
    pcl::PointCloud<pcl::PointXYZINormal>::Ptr cloud;
    double cloud_start_time = 0.0;
};

class Utils
{
public:
    // static pcl::PointCloud<pcl::PointXYZ>::Ptr convertToPCL(const sensor_msgs::msg::PointCloud2 &msg);
    // static sensor_msgs::msg::PointCloud2 convertToROS(const pcl::PointCloud<pcl::PointXYZ>::Ptr &cloud);
    static double getSec(const std_msgs::msg::Header &header);
    /// @brief 把 Livox 消息筛选成 PCL 点云，将点相对帧首的时间从 ns 转为 ms 存入 curvature。可用 Utils::livox2PCL(...) 调用静态成员函数（第10章，类成员；16.2 指针）。
    static pcl::PointCloud<pcl::PointXYZINormal>::Ptr livox2PCL(const livox_ros_driver2::msg::CustomMsg::SharedPtr msg, int filter_num, double min_range = 0.5, double max_range = 20.0);
    static PointCloud2ConvertResult pointCloud2ToPCL(const sensor_msgs::msg::PointCloud2::SharedPtr msg, const PointCloud2ConvertConfig &config);
    static builtin_interfaces::msg::Time getTime(const double& sec);
};
