// 引入ROS2的C++核心客户端库，用于节点创建、日志、参数等
#include <rclcpp/rclcpp.hpp>
// 引入导航消息类型中的里程计(Odometry)消息，通常来自LIO前端
#include <nav_msgs/msg/odometry.hpp>
// 引入传感器消息类型中的点云(PointCloud2)消息，Mid360输出的原始或去畸变点云
#include <sensor_msgs/msg/point_cloud2.hpp>
// 引入几何消息类型中的带时间戳的位姿消息
#include <geometry_msgs/msg/pose_stamped.hpp>
// 引入几何消息类型中的点消息，常用于可视化标记
#include <geometry_msgs/msg/point.hpp>
// 引入TF2的坐标变换广播器，用于发布 map -> lidar 的TF树
#include <tf2_ros/transform_broadcaster.h>
// 引入消息过滤器中的订阅者，用于后续的时间同步
#include <message_filters/subscriber.h>
// 引入消息过滤器中的同步器，管理多个话题的同步
#include <message_filters/synchronizer.h>
// 引入近似时间同步策略，Lidar和Odom的时间戳很难绝对一致，必须用近似同步
#include <message_filters/sync_policies/approximate_time.h>
// 引入PCL与ROS消息转换的工具，用于 PointCloud2 和 pcl::PointCloud 的互转
#include <pcl_conversions/pcl_conversions.h>
// 引入可视化标记数组消息，用于在RViz中显示闭环的连线和节点
#include <visualization_msgs/msg/marker_array.hpp>
// 引入单一的可视化标记消息
#include <visualization_msgs/msg/marker.hpp>
// 引入标准库队列，用于缓存点云和位姿数据
#include <queue>
// 引入C++17的文件系统库，方便进行目录创建、文件检查等IO操作
#include <filesystem>
// 引入数值极限库，原用于2D地图的极值查找，保留以防扩展需要
#include <limits>
// 引入数学库
#include <cmath>
// 引入我们自己封装的PGO公共头文件（包含数据结构、类型别名等）
#include "pgos/commons.h"
// 引入简单的位姿图优化器核心算法头文件
#include "pgos/simple_pgo.h"
// 引入自定义的服务接口，用于触发保存地图的动作
#include "interface/srv/save_maps.hpp"
// 引入PCL的PCD文件输入输出模块，用于保存3D点云地图
#include <pcl/io/pcd_io.h>
// 引入文件流，用于写入 poses.txt 等文本文件
#include <fstream>
// 引入YAML解析库，用于读取配置文件
#include <yaml-cpp/yaml.h>

// 使用时间字面量命名空间，允许使用 50ms 这种直观的写法
using namespace std::chrono_literals;

// 定义节点的配置结构体，统一管理所有参数
struct NodeConfig
{
    // LIO前端输出的机体坐标系下的点云话题名，默认 "/lio/body_cloud"
    std::string cloud_topic = "/lio/body_cloud";
    // LIO前端输出的里程计话题名，默认 "/lio/odom"
    std::string odom_topic = "/lio/odom";
    // 全局地图的坐标系名称，通常PGO优化的基准就是 "map"
    std::string map_frame = "map";
    // 雷达当前局部坐标系名称，在此对应Mid360
    std::string local_frame = "lidar";
    
    // 退出节点时是否自动保存地图的标志位
    bool auto_save_on_exit = false;
    // 是否保存关键帧的局部点云(patch)，常用于后端离线重建
    bool save_patches = true;
    // 是否拼接并保存一张全局的3D点云地图
    bool save_global_map = true;
    // 地图默认保存的文件夹路径，注意修改为你自己的工作空间路径
    std::string save_dir = "";
    // 全局3D地图的文件名，默认为 map.pcd
    std::string global_map_name = "map.pcd";
};

// 定义节点的状态结构体，用于管理运行时的数据缓存和多线程同步
struct NodeState
{
    // 用于保护共享数据（如队列和缓存位姿）的互斥锁
    std::mutex message_mutex;
    // 带有位姿的点云队列，前端回调往里写，后端定时器从中读
    std::queue<CloudWithPose> cloud_buffer;
    // 记录上一帧消息的时间戳，用于防止时光倒流（乱序消息）
    double last_message_time = 0.0;

    // =======================================================
    // 【高级工程师点评】：你这里做得很棒！TF 独立缓存区。
    // 前端直接从这里读，后端算完往这里写，彻底告别 PGO 内部的大锁阻塞！
    // =======================================================
    // 缓存的旋转矩阵，初始化为单位阵
    Eigen::Matrix3d cached_offset_r = Eigen::Matrix3d::Identity();
    // 缓存的平移向量，初始化为零向量
    Eigen::Vector3d cached_offset_t = Eigen::Vector3d::Zero();
};

// 继承自 rclcpp::Node 的位姿图优化主类
class PGONode : public rclcpp::Node
{
public:
    // 构造函数，初始化节点名称为 "pgo_node"
    PGONode() : Node("pgo_node")
    {
        // 打印节点启动的日志信息
        RCLCPP_INFO(this->get_logger(), "PGO node started.");
        // 调用内部函数，从YAML文件中加载参数
        loadParameters();
        // 实例化 SimplePGO 优化器对象，传入加载好的算法配置
        m_pgo = std::make_shared<SimplePGO>(m_pgo_config);
        
        // 设置服务质量(QoS)，队列长度为10，适配高频传感器数据
        rclcpp::QoS qos = rclcpp::QoS(10);
        // 订阅点云话题，绑定到 m_cloud_sub（消息过滤器订阅者）
        m_cloud_sub.subscribe(this, m_node_config.cloud_topic, qos.get_rmw_qos_profile());
        // 订阅里程计话题，绑定到 m_odom_sub
        m_odom_sub.subscribe(this, m_node_config.odom_topic, qos.get_rmw_qos_profile());
        // 创建闭环可视化Marker的发布者，队列设为10000防止丢失
        m_loop_marker_pub = this->create_publisher<visualization_msgs::msg::MarkerArray>("/pgo/loop_markers", 10000);
        // 实例化TF广播器，用于向系统广播 map -> lidar 的变换
        m_tf_broadcaster = std::make_shared<tf2_ros::TransformBroadcaster>(*this);
        
        // 实例化近似时间同步器，队列大小设为10，同步 m_cloud_sub 和 m_odom_sub
        m_sync = std::make_shared<message_filters::Synchronizer<message_filters::sync_policies::ApproximateTime<sensor_msgs::msg::PointCloud2, nav_msgs::msg::Odometry>>>(message_filters::sync_policies::ApproximateTime<sensor_msgs::msg::PointCloud2, nav_msgs::msg::Odometry>(10), m_cloud_sub, m_odom_sub);
        // 设置年龄惩罚参数，允许的最大时间差，0.1秒对于高速运动的狗子来说是个合理阈值
        m_sync->setAgePenalty(0.1);
        // 注册同步成功后的回调函数，绑定到本类的 syncCB 方法
        m_sync->registerCallback(std::bind(&PGONode::syncCB, this, std::placeholders::_1, std::placeholders::_2));
        
        // 创建一个互斥的回调组，专门给定时器用，防止与前端回调在同一个线程中抢占资源
        m_timer_cb_group = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        // 创建定时器，每50ms（20Hz）触发一次 timerCB，将其分配到独立的回调组中
        m_timer = this->create_wall_timer(50ms, std::bind(&PGONode::timerCB, this), m_timer_cb_group);

        // 创建提供保存地图服务的服务端，绑定到 saveMapsCB 方法
        m_save_map_srv = this->create_service<interface::srv::SaveMaps>("/pgo/save_maps", std::bind(&PGONode::saveMapsCB, this, std::placeholders::_1, std::placeholders::_2));

        // 如果配置项中没有开启退出自动保存功能
        if (!m_node_config.auto_save_on_exit) {
            // 获取当前的patch保存状态，转换为字符串方便打印
            std::string patch_flag = m_node_config.save_patches ? "true" : "false";
            // 打印详细的提示信息，告诉实习生（或者用户）如何手动调用服务保存地图
            RCLCPP_INFO(this->get_logger(), 
                "auto_save_on_exit is FALSE! When mapping is done, run manually:\n"
                " ros2 service call /pgo/save_maps interface/srv/SaveMaps \"{file_path: '%s', save_patches: %s}\"",
                m_node_config.save_dir.c_str(), patch_flag.c_str());
        } else {
            // 如果开启了自动保存，发出警告级别的日志，提醒程序退出时会执行耗时保存操作
            RCLCPP_WARN(this->get_logger(), "auto_save_on_exit is TRUE! Map will be saved to [%s] upon exit.", m_node_config.save_dir.c_str());
        }
    }

    // 析构函数，节点被销毁（如Ctrl+C）时调用
    ~PGONode() {
        // 检查是否配置了退出时自动保存
        if (m_node_config.auto_save_on_exit) {
            // 打印收到中断信号的日志
            RCLCPP_WARN(this->get_logger(), "Interrupt signal received. Executing safe save routine...");
            // 用于接收错误或成功信息的字符串
            std::string msg;
            // 调用 performSave 执行实际的落盘操作，并检查返回值
            if (performSave(m_node_config.save_dir, m_node_config.global_map_name, 
                            m_node_config.save_patches, m_node_config.save_global_map, msg)) {
                // 如果返回true，说明保存成功
                RCLCPP_INFO(this->get_logger(), "Save routine completed successfully.");
            } else {
                // 如果返回false，打印失败原因
                RCLCPP_ERROR(this->get_logger(), "Save routine failed: %s", msg.c_str());
            }
        }
    }

    // 从YAML文件加载所有参数的方法
    void loadParameters()
    {
        // 声明ROS2参数 "config_path"，这是外部Launch文件传进来的配置文件绝对路径
        this->declare_parameter("config_path", "");
        // 用于存储路径的本地变量
        std::string config_path;
        // 获取配置路径
        this->get_parameter<std::string>("config_path", config_path);
        // 使用yaml-cpp库解析该文件
        YAML::Node config = YAML::LoadFile(config_path);
        // 如果文件不存在或格式错误，config将为空
        if (!config)
        {
            // 打印严重警告，说明参数没读到，程序可能行为异常
            RCLCPP_WARN(this->get_logger(), "FAIL TO LOAD YAML FILE!");
            // 退出函数
            return;
        }
        // 打印成功加载参数文件的路径
        RCLCPP_INFO(this->get_logger(), "LOAD FROM YAML CONFIG PATH: %s", config_path.c_str());
        
        // 从YAML中读取前端点云话题名并存入配置结构体
        m_node_config.cloud_topic = config["cloud_topic"].as<std::string>();
        // 从YAML中读取里程计话题名
        m_node_config.odom_topic = config["odom_topic"].as<std::string>();
        // 读取全局坐标系名称
        m_node_config.map_frame = config["map_frame"].as<std::string>();
        // 读取局部坐标系名称
        m_node_config.local_frame = config["local_frame"].as<std::string>();

        // 读取通用保存配置，使用if判断是为了兼容旧版没有这些字段的YAML文件
        if (config["auto_save_on_exit"]) m_node_config.auto_save_on_exit = config["auto_save_on_exit"].as<bool>();
        if (config["save_patches"]) m_node_config.save_patches = config["save_patches"].as<bool>();
        if (config["save_global_map"]) m_node_config.save_global_map = config["save_global_map"].as<bool>();
        if (config["save_dir"]) m_node_config.save_dir = config["save_dir"].as<std::string>();
        if (config["global_map_name"]) m_node_config.global_map_name = config["global_map_name"].as<std::string>();

        // 读取后端PGO优化算法的专业参数：关键帧角度差阈值
        m_pgo_config.key_pose_delta_deg = config["key_pose_delta_deg"].as<double>();
        // 关键帧平移差阈值，走过多少米提取一个关键帧
        m_pgo_config.key_pose_delta_trans = config["key_pose_delta_trans"].as<double>();
        // 闭环检测的物理空间搜索半径，单位：米
        m_pgo_config.loop_search_radius = config["loop_search_radius"].as<double>();
        // 闭环检测的时间差阈值，防止把刚刚走过的同一段路误认为闭环
        m_pgo_config.loop_time_tresh = config["loop_time_tresh"].as<double>();
        // 闭环匹配的得分阈值，ICP或NDT的匹配度低于此值则丢弃
        m_pgo_config.loop_score_tresh = config["loop_score_tresh"].as<double>();
        // 构建闭环局部子地图时，前后取多少个关键帧进行拼接
        m_pgo_config.loop_submap_half_range = config["loop_submap_half_range"].as<int>();
        // 闭环点云匹配前的下采样体素滤波分辨率
        m_pgo_config.submap_resolution = config["submap_resolution"].as<double>();
        // 两次闭环检测之间的最小时间间隔，防止系统频繁优化耗尽CPU
        m_pgo_config.min_loop_detect_duration = config["min_loop_detect_duration"].as<double>();
    }

    // 近似时间同步器的回调函数，同时拿到时间对齐后的点云和位姿
    void syncCB(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &cloud_msg, const nav_msgs::msg::Odometry::ConstSharedPtr &odom_msg)
    {
        // =======================================================
        // 【高级工程师点评】：这就是精髓！锁的范围被极致缩减。
        // 点云的转换和过滤是CPU密集型操作，千万不能放在锁里面！
        // =======================================================
        
        // 创建一个用于压入队列的结构体实例
        CloudWithPose cp;
        // 提取消息的时间戳并存入自建的pose结构体
        cp.pose.setTime(cloud_msg->header.stamp.sec, cloud_msg->header.stamp.nanosec);
        
        // 将里程计中的四元数转换为旋转矩阵
        cp.pose.r = Eigen::Quaterniond(odom_msg->pose.pose.orientation.w, odom_msg->pose.pose.orientation.x,
                                       odom_msg->pose.pose.orientation.y, odom_msg->pose.pose.orientation.z).toRotationMatrix();
        // 将里程计中的平移提取出来，转换为Eigen格式的 Vector3D (V3D)
        cp.pose.t = V3D(odom_msg->pose.pose.position.x, odom_msg->pose.pose.position.y, odom_msg->pose.pose.position.z);
        
        // 创建一个空的PCL格式点云指针，用于存放原始点云
        CloudType::Ptr raw_cloud(new CloudType);
        // 将ROS2消息格式的点云转换为PCL格式
        pcl::fromROSMsg(*cloud_msg, *raw_cloud);

        // 创建一个新的点云指针，用于存放过滤后的点云
        CloudType::Ptr filtered_cloud(new CloudType);
        // 提前分配内存，提高push_back效率，这是一个非常好的C++编程习惯
        filtered_cloud->reserve(raw_cloud->size());

        // 遍历原始点云中的每一个点
        for (const auto& p : raw_cloud->points) {

            if (p.x < -0.2 && p.x > -2.0 && 
                p.y > -0.6 && p.y < 0.6 && 
                p.z > -0.8 && p.z < 1.5) 
            {
                continue; 
            }
            // 将不在包围盒内的有效环境点加入新点云
            filtered_cloud->points.push_back(p);
        }

        // 更新过滤后点云的宽度（点数）
        filtered_cloud->width = filtered_cloud->points.size();
        // 设置高度为1，表示这是无序点云(unorganized point cloud)
        filtered_cloud->height = 1;
        // 继承原始点云的是否稠密属性
        filtered_cloud->is_dense = raw_cloud->is_dense;
        // 继承时间戳、坐标系等头信息
        filtered_cloud->header = raw_cloud->header; 

        // 鲁棒性检查：如果过滤后剩下的点太少（少于100个），这一帧废弃不处理
        if (filtered_cloud->points.size() < 100) {
            return;
        }
        // 将有效点云赋值给缓存结构体
        cp.cloud = filtered_cloud;

        // 定义用于临时接收缓存数据的变量
        Eigen::Matrix3d current_r;
        Eigen::Vector3d current_t;
        
        // 开启作用域，控制互斥锁的生命周期
        {
            // 加锁：仅仅保护队列操作和读取缓存的几纳秒！绝不拖泥带水
            std::lock_guard<std::mutex> lock(m_state.message_mutex);
            // 乱序检查：如果当前帧比上一帧时间还早，说明数据错乱，直接丢弃
            if (cp.pose.second < m_state.last_message_time) return;
            // 更新最新接收时间
            m_state.last_message_time = cp.pose.second;
            // 将点云和位姿推入缓存队列，供后端使用
            m_state.cloud_buffer.push(cp);
            
            // 将后端优化好并写到缓存区的最新修正量，读到局部变量中
            current_r = m_state.cached_offset_r;
            current_t = m_state.cached_offset_t;
        } // 离开作用域，锁自动释放
        
        // 构造ROS2标准时间消息类型，用于TF时间戳
        builtin_interfaces::msg::Time cur_time;
        cur_time.sec = cp.pose.sec;
        cur_time.nanosec = cp.pose.nsec;
        
        // TF 发布操作彻底脱离 m_pgo 对象，实现了前后端的完美解耦！
        sendBroadCastTF(cur_time, current_r, current_t);
    }

    // =======================================================
    // 【高级工程师点评】：直接传入矩阵，杜绝前端回调去访问后端的 m_pgo->offsetR()
    // 这是保证线程安全和系统实时性的最佳实践！
    // =======================================================
    // 广播TF的方法，接收时间、旋转矩阵和平移向量
    void sendBroadCastTF(builtin_interfaces::msg::Time &time, const Eigen::Matrix3d& r, const Eigen::Vector3d& t)
    {
        // 创建TF消息对象
        geometry_msgs::msg::TransformStamped transformStamped;
        // 填入父级坐标系，通常为 "map"
        transformStamped.header.frame_id = m_node_config.map_frame;
        // 填入子级坐标系，通常为 "lidar"
        transformStamped.child_frame_id = m_node_config.local_frame;
        // 填入时间戳，这必须和雷达数据的时间严格一致，Nav2强依赖这东西
        transformStamped.header.stamp = time;
        
        // 将旋转矩阵转换为四元数，ROS标准的姿态表达形式
        Eigen::Quaterniond q(r);
        // 填入平移量的 x, y, z
        transformStamped.transform.translation.x = t.x();
        transformStamped.transform.translation.y = t.y();
        transformStamped.transform.translation.z = t.z();
        // 填入四元数的 x, y, z, w
        transformStamped.transform.rotation.x = q.x();
        transformStamped.transform.rotation.y = q.y();
        transformStamped.transform.rotation.z = q.z();
        transformStamped.transform.rotation.w = q.w();
        
        // 通过广播器将这个变换丢到整个ROS2系统的 /tf 话题中
        m_tf_broadcaster->sendTransform(transformStamped);
    }

    // 发布闭环优化标记，方便你在RViz里面看着图优化是不是连上了
    void publishLoopMarkers(builtin_interfaces::msg::Time &time)
    {
        // 节省算力：如果没有人打开RViz订阅这个话题，就不计算不发布
        if (m_loop_marker_pub->get_subscription_count() == 0) return;
        // 如果PGO后端还没检测出任何历史闭环对，也不发布
        if (m_pgo->historyPairs().size() == 0) return;

        // 创建Marker数组对象，准备装填节点(球)和边(线)
        visualization_msgs::msg::MarkerArray marker_array;
        // 用于显示所有图节点的球体集合
        visualization_msgs::msg::Marker nodes_marker;
        // 用于显示连接图节点的连线集合
        visualization_msgs::msg::Marker edges_marker;
        
        // 配置节点Marker的公共属性
        nodes_marker.header.frame_id = m_node_config.map_frame;
        nodes_marker.header.stamp = time;
        // 命名空间，便于在RViz中分类开关
        nodes_marker.ns = "pgo_nodes";
        nodes_marker.id = 0; // 唯一ID
        // 类型设定为球体列表 (一个Marker对象里包含很多球)
        nodes_marker.type = visualization_msgs::msg::Marker::SPHERE_LIST;
        nodes_marker.action = visualization_msgs::msg::Marker::ADD;
        nodes_marker.pose.orientation.w = 1.0; // 初始化朝向
        // 设定球体的三维比例大小
        nodes_marker.scale.x = 0.2;
        nodes_marker.scale.y = 0.2;
        nodes_marker.scale.z = 0.2;
        // 设定节点颜色为金黄色 (RGBA)
        nodes_marker.color.r = 1.0;
        nodes_marker.color.g = 0.8;
        nodes_marker.color.b = 0.0;
        nodes_marker.color.a = 1.0;

        // 配置边缘(闭环连线)Marker的公共属性
        edges_marker.header.frame_id = m_node_config.map_frame;
        edges_marker.header.stamp = time;
        edges_marker.ns = "pgo_edges";
        edges_marker.id = 1; // 边线独占一个ID
        // 类型设定为线段列表 (每两个点连一条线)
        edges_marker.type = visualization_msgs::msg::Marker::LINE_LIST;
        edges_marker.action = visualization_msgs::msg::Marker::ADD;
        edges_marker.pose.orientation.w = 1.0;
        // 设定线的粗细
        edges_marker.scale.x = 0.1;
        // 设定线的颜色为绿色，表示闭环约束建立成功
        edges_marker.color.r = 0.0;
        edges_marker.color.g = 0.8;
        edges_marker.color.b = 0.0;
        edges_marker.color.a = 1.0;

        // 获取PGO优化器中维护的全局关键帧集合的引用
        std::vector<KeyPoseWithCloud> &poses = m_pgo->keyPoses();
        // 获取检测到的所有闭环对下标集合的引用
        std::vector<std::pair<size_t, size_t>> &pairs = m_pgo->historyPairs();
        
        // 遍历每一个检测到的闭环
        for (size_t i = 0; i < pairs.size(); i++)
        {
            // 获取当前闭环两端节点的索引
            size_t i1 = pairs[i].first;
            size_t i2 = pairs[i].second;
            // 创建临时点存取这两端的全局坐标
            geometry_msgs::msg::Point p1, p2;
            p1.x = poses[i1].t_global.x(); p1.y = poses[i1].t_global.y(); p1.z = poses[i1].t_global.z();
            p2.x = poses[i2].t_global.x(); p2.y = poses[i2].t_global.y(); p2.z = poses[i2].t_global.z();
            
            // 将这两个点加入节点列表（绘制两个球）
            nodes_marker.points.push_back(p1); nodes_marker.points.push_back(p2);
            // 将这两个点加入边列表（两点之间连一线）
            edges_marker.points.push_back(p1); edges_marker.points.push_back(p2);
        }

        // 将准备好的节点和线压入Marker数组
        marker_array.markers.push_back(nodes_marker);
        marker_array.markers.push_back(edges_marker);
        // 通过ROS话题发布出去
        m_loop_marker_pub->publish(marker_array);
    }

    // 后端定时器回调函数，50ms一次，执行图优化核心逻辑
    void timerCB()
    {
        // 声明一个临时变量用于取出当前要处理的数据帧
        CloudWithPose cp;
        // 作用域控制锁
        {
            // 锁定状态共享互斥量
            std::lock_guard<std::mutex> lock(m_state.message_mutex);
            // 如果队列空了，说明前端还没发数据，直接退出不浪费CPU
            if (m_state.cloud_buffer.empty()) return;
            // 提取队列最前面（最早）的一帧数据
            cp = m_state.cloud_buffer.front();
            // 清理缓存队列（因为只处理最新的或者只取走队头丢弃其它，保证实时性）
            // 在实时SLAM中，如果处理不过来通常丢帧，不积压
            while (!m_state.cloud_buffer.empty()) m_state.cloud_buffer.pop();
        }

        // 构造当前帧的时间戳
        builtin_interfaces::msg::Time cur_time;
        cur_time.sec = cp.pose.sec;
        cur_time.nanosec = cp.pose.nsec;
        
        // 尝试把该帧加入后端的关键帧数据库中
        // addKeyPose 内部会判断这帧位移/角度是否足够大，不够大就返回 false 不加
        if (!m_pgo->addKeyPose(cp)) { return; }

        // 如果上面判断成功加入了一个新的关键帧，立刻搜索全局寻找闭环
        m_pgo->searchForLoopPairs();
        // 执行GTSAM或g2o后端的位姿图平滑与更新（这是最耗时的一步！）
        m_pgo->smoothAndUpdate();

        // =======================================================
        // 【高级工程师点评】：后端优化完，立即把新鲜出炉的位姿更新到缓存区。
        // 前端 TF 广播立马就能读到，完全不会因为平滑过程卡顿。完美！
        // =======================================================
        {
            // 短暂加锁写入修正结果
            std::lock_guard<std::mutex> lock(m_state.message_mutex);
            // 获取优化后的全局旋转校正量并缓存
            m_state.cached_offset_r = m_pgo->offsetR();
            // 获取优化后的全局平移校正量并缓存
            m_state.cached_offset_t = m_pgo->offsetT();
        }

        // 把最新的图节点和连线发布给RViz
        publishLoopMarkers(cur_time);
    }

    // 核心的保存地图逻辑被抽离成独立函数，方便在服务回调或退出析构时复用
    bool performSave(const std::string& dir_path, const std::string& map_name, bool do_save_patches, bool do_save_global, std::string& message)
    {
        // 如果后端根本没有任何关键帧，说明还没建图，直接报错返回
        if (m_pgo->keyPoses().size() == 0) {
            message = "NO POSES GENERATED YET!";
            return false;
        }

        // 检查保存路径文件夹是否存在，不存在就创建一个
        if (!std::filesystem::exists(dir_path)) {
            std::filesystem::create_directories(dir_path);
        }

        // 使用 filesystem 构建拼接出各个具体的保存路径
        std::filesystem::path p_dir(dir_path);
        std::filesystem::path patches_dir = p_dir / "patches"; // 存放每个关键帧点云的文件夹
        std::filesystem::path poses_txt_path = p_dir / "poses.txt"; // 存放全局位姿的文件
        std::filesystem::path map_path = p_dir / map_name; // 存放完整点云图的文件

        // 准备一个输出文件流操作对象
        std::ofstream txt_file;
        // 如果要求保存每一个局部的关键帧(patch)
        if (do_save_patches) {
            // 如果历史残留了这个文件夹，强制删掉，保持干净
            if (std::filesystem::exists(patches_dir)) std::filesystem::remove_all(patches_dir);
            // 重新创建该文件夹
            std::filesystem::create_directories(patches_dir);
            // 同理，删除旧的位姿文件
            if (std::filesystem::exists(poses_txt_path)) std::filesystem::remove(poses_txt_path);
            // 打开新的位姿文件准备写入
            txt_file.open(poses_txt_path);
        }

        // 分配一个新内存用来拼接所有的点云，这就是最终的大地图
        CloudType::Ptr ret(new CloudType);
        
        // 遍历所有保存在图里的关键帧
        for (size_t i = 0; i < m_pgo->keyPoses().size(); i++)
        {
            // 获取第 i 个关键帧自身的体坐标系点云
            CloudType::Ptr body_cloud = m_pgo->keyPoses()[i].body_cloud;
            
            // 局部点云保存处理
            if (do_save_patches) {
                // 命名格式： 0.pcd, 1.pcd ...
                std::string patch_name = std::to_string(i) + ".pcd";
                std::filesystem::path patch_path = patches_dir / patch_name;
                // 以二进制格式存储PCD文件（节省空间读取快）
                pcl::io::savePCDFileBinary(patch_path.string(), *body_cloud);
                
                // 将对应索引处的全局优化后位姿提取出来
                Eigen::Quaterniond q(m_pgo->keyPoses()[i].r_global);
                V3D t = m_pgo->keyPoses()[i].t_global;
                
                // 写入文件，格式为: "文件名 x y z qw qx qy qz"
                txt_file << patch_name << " " << t.x() << " " << t.y() << " " << t.z() << " " 
                         << q.w() << " " << q.x() << " " << q.y() << " " << q.z() << std::endl;
            }
            
            // 如果需要保存全局大地图
            if (do_save_global) {
                // 建一个用于中转的全局坐标系点云指针
                CloudType::Ptr world_cloud(new CloudType);
                // 使用PCL提供的空间变换函数，将狗子本体坐标系的雷达点，根据优化后的坐标，变换到全局系下
                pcl::transformPointCloud(*body_cloud, *world_cloud, m_pgo->keyPoses()[i].t_global, Eigen::Quaterniond(m_pgo->keyPoses()[i].r_global));
                // 拼接到总地图点云里面去
                *ret += *world_cloud;
            }
        }

        // 保存完毕后，关闭文本文件流
        if (do_save_patches) txt_file.close();

        // 防止因为某种原因没能拼接点云导致后续段错误
        if (ret->points.empty()) {
            message = "Map is empty, skip saving.";
            return false;
        }

        // 将最终拼接好的巨大点云导出为单个 PCD 文件
        if (do_save_global) {
            pcl::io::savePCDFileBinary(map_path.string(), *ret);
            // 提示用户保存完成的具体路径
            RCLCPP_INFO(this->get_logger(), "Global 3D map saved to: %s", map_path.string().c_str());
        }

        // (注释提示) 原2D PGM地图生成逻辑已根据工程规范安全剥离，交由专门的导航组件处理。

        message = "SAVE SUCCESS.";
        return true;
    }

    // ROS2 Service 回调函数，用于外部指令触发保存地图操作
    void saveMapsCB(const std::shared_ptr<interface::srv::SaveMaps::Request> request, std::shared_ptr<interface::srv::SaveMaps::Response> response)
    {
        // 传递信息的字符串缓冲
        std::string msg;
        // 调用我们刚刚写好的具体保存函数
        bool is_success = performSave(request->file_path, m_node_config.global_map_name, 
                                      request->save_patches, m_node_config.save_global_map, msg);
        // 将成功与否以及附带信息塞给服务的返回包(Response)
        response->success = is_success;
        response->message = msg;
    }

// 类的私有成员变量区
private:
    // 节点基础参数存放实例
    NodeConfig m_node_config;
    // 算法后端特定参数存放实例
    Config m_pgo_config;
    // 维护当前运行时状态(包含缓冲队列和各种锁)的实例
    NodeState m_state;
    // PGO(位姿图优化)核心实例的智能指针，主要算法都封在这里面
    std::shared_ptr<SimplePGO> m_pgo;
    // 定时器智能指针，执行定期图优化
    rclcpp::TimerBase::SharedPtr m_timer;
    // ROS2可视化标记发布者的智能指针
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr m_loop_marker_pub;
    // ROS2服务端智能指针，对外提供保存地图的服务
    rclcpp::Service<interface::srv::SaveMaps>::SharedPtr m_save_map_srv;
    // 消息过滤器订阅者：点云数据
    message_filters::Subscriber<sensor_msgs::msg::PointCloud2> m_cloud_sub;
    // 消息过滤器订阅者：里程计数据
    message_filters::Subscriber<nav_msgs::msg::Odometry> m_odom_sub;
    // TF2广播器，用于发布坐标变换
    std::shared_ptr<tf2_ros::TransformBroadcaster> m_tf_broadcaster;
    // 同步器对象，用来对齐时间差一点点但是描述同一瞬间的雷达与里程计
    std::shared_ptr<message_filters::Synchronizer<message_filters::sync_policies::ApproximateTime<sensor_msgs::msg::PointCloud2, nav_msgs::msg::Odometry>>> m_sync;
    
    // 独立的回调组，保证定时器执行的繁重优化任务不会跟普通的消息接收抢同一个线程池资源
    rclcpp::CallbackGroup::SharedPtr m_timer_cb_group; 
};

// C++主函数入口点
int main(int argc, char **argv)
{
    // 初始化ROS2系统环境，解析命令行参数
    rclcpp::init(argc, argv);
    
    // 实例化我们写好的PGONode节点对象
    auto node = std::make_shared<PGONode>();
    
    // =======================================================
    // 【高级工程师点评】：这里用多线程执行器是非常关键的一步！
    // 这样高频的点云回调和低频耗时的定时器回调才能真正在不同核心并行
    // =======================================================
    // 创建一个多线程执行器(MultiThreadedExecutor)
    rclcpp::executors::MultiThreadedExecutor executor;
    // 将节点挂载到执行器上
    executor.add_node(node);
    // 阻塞式自旋，开启死循环监听事件
    executor.spin(); 
    
    // 当收到关闭信号(如Ctrl+C)跳出spin后，安全关闭ROS2系统
    rclcpp::shutdown();
    // 正常退出返回0
    return 0;
}
