// 【从这里开始学】本文件把“接任务、读定位、规划、控制、安全检查”组织成一个 ROS 2 节点。
// 完整工程还包含其他源码。SLAM 在 fastlio2，地图重定位在 localizer，运动接口在速度桥。
// 本文件调用的算法也分散在同目录的 .cpp 中，可按下面的文件名继续查阅。
//
// 第一遍阅读顺序：main -> TopoNavNode 构造函数 -> handleGoal -> handleAccepted -> executeGoal。
// 第二遍阅读顺序：driveToNode -> PoseProvider::sample -> evaluateArrival -> SegmentController。
// 第三遍阅读顺序：navigation_session.tick -> publishSafetyRuntime -> publishTwist。
// Service 和录点功能可在看懂“从当前位置走到 p2”之后再读。
//
// 输入：目标节点名 p2 + topology.json 中的点/边 + TF 位姿 + 定位质量 + 机体系点云。
// 输出：/cmd_vel_nav 候选速度、Action 进度/结果、路段上下文、安全状态/事件。
// SLAM 连接：localizer 的 map->odom 与 FAST-LIO2 的 odom->body 组合为 map->body。
// A2 连接：/cmd_vel_nav -> 安全监督器 -> /cmd_vel -> 速度桥 -> /api/sport/request。
//
// 【C++ 入门速查】下面的语法都会在实际用到的位置补充解释。
// #include 引入其他文件里的类型/函数声明；<...> 常用于库头文件，"..." 常用于项目头文件。
// {...} 把类、函数或分支中的语句分组；多数语句用分号结尾；// 后面是给人看的注释。
// 类型 变量名：声明一个存数据的变量；double 是小数，bool 是真假，std::string 是字符串。
// = 给变量赋值；== 比较是否相等；!= 比较是否不等；! 取反；&& 为同时满足，|| 为任一满足。
// auto：编译器从右侧推断类型；const：该变量或引用指向的数据在这里不允许修改。
// 对象.成员：访问对象内部数据；指针->成员：先找到指针指向的对象，再访问它的成员。
// const T &：只读引用，借用原对象；T &：可修改引用；T *：保存对象地址的指针。
// std::optional<T>：可能装着一个 T，也可能为空；检查后用 * 或 -> 读取其中的值。
// std::shared_ptr<T>：共享管理对象寿命；std::unique_ptr<T>：一个持有者独占管理对象寿命。
// [](...) {...}：lambda，可写在函数里面的“小函数”；捕获列表决定它能使用哪些外部变量。
// if/else：按条件选择；for/while：循环；return：结束本次函数并返回结果。
// continue：跳到下一轮循环；throw/try/catch：报告和处理无法正常完成的操作。
// 名字末尾的 _：本项目用来标识属于整个节点对象的成员变量，可在多个成员函数中使用。
// 单位：位置 m、朝向 rad、线速度 m/s、角速度 rad/s；yaw 是朝向，wz 是转向速度。
// 本文出现 Q/C/G/P/O/H 时，分别指定位质量、位姿连续性、路线几何、运动进展、障碍、系统健康。
//
// 标准算法，如查找节点、遍历容器和数值限幅。
#include <algorithm>
// 时间点和持续时间，用来计算起步、停车和精调持续了多久。
#include <chrono>
// 数学函数，如距离、角度、平方根和有限值检查。
#include <cmath>
// 固定宽度整数，如 uint32_t/uint64_t，用于编号和计数。
#include <cstdint>
// 文件和目录路径，例如 topology.json 的位置。
#include <filesystem>
// 从磁盘读文件、向磁盘写文件。
#include <fstream>
// std::bind 把成员函数绑定成 ROS 可调用的回调。
#include <functional>
// 数值范围工具；是否在本文件用到，以实际调用为准。
#include <limits>
// shared_ptr、unique_ptr 和 make_shared/make_unique。
#include <memory>
// 互斥锁，保护多个线程共同访问的数据。
#include <mutex>
// 表达“查到了”或“暂时没有结果”，避免使用无效位姿。
#include <optional>
// 把多项误差和参数拼成一条可读的错误信息。
#include <sstream>
// 字符串，例如 p2、map 和 /cmd_vel_nav。
#include <string>
// 为耗时的导航任务创建执行线程，让 ROS 回调还能工作。
#include <thread>
// 按名字查数据的哈希表，类似“节点名 -> 节点”。
#include <unordered_map>
// 可变长度数组，例如规划出来的一串节点。
#include <vector>

// 第三方 JSON 库，用来读取、编辑和保存拓扑点与边。
#include <nlohmann/json.hpp>

// ROS 标准速度消息 Twist，里面有 linear 和 angular 两个三维向量。
#include "geometry_msgs/msg/twist.hpp"
// ROS 2 C++ 节点、日志、发布/订阅和运行循环的基础接口。
#include "rclcpp/rclcpp.hpp"
// Action 服务端，支持接目标、取消、发进度、返结果。
#include "rclcpp_action/rclcpp_action.hpp"
// 点云消息类型，障碍检查从点云中读取 x/y/z。
#include "sensor_msgs/msg/point_cloud2.hpp"
// TF 查询用的时间类型。
#include "tf2/time.h"
// TF 缓冲区，按坐标系和时间查机器人位姿。
#include "tf2_ros/buffer.h"
// 接收 /tf 和 /tf_static，交给 Buffer 保存。
#include "tf2_ros/transform_listener.h"

// 由 NavigateToNode.action 生成的 C++ 类型，包含 Goal、Result、Feedback。
#include "unitree_navigation_msgs/action/navigate_to_node.hpp"
// 到点判定，决定继续走、调位置、调朝向、成功还是超时失败。
#include "unitree_topo_nav/arrival_evaluator.hpp"
// 候选速度来源选择和有效性检查。当前运行使用 SegmentController 的候选。
#include "unitree_topo_nav/command_source_selector.hpp"
// 按拓扑连边和权重寻找节点路径；实现见 graph_planner.cpp。
#include "unitree_topo_nav/graph_planner.hpp"
// 把 localizer 的质量消息转换为“允许运动/停车/故障”等判定。
#include "unitree_topo_nav/localization_quality_adapter.hpp"
// 每个路段的安全状态机，协调正常运行、停车观察和恢复。
#include "unitree_topo_nav/navigation_session.hpp"
// 解析和检查 body 点云，统计各方向和旋转净空里的障碍点。
#include "unitree_topo_nav/obstacle_cloud_adapter.hpp"
// 记录障碍等待轮数，判断是否超过等待上限。
#include "unitree_topo_nav/obstacle_wait_policy.hpp"
// 按同一时间查询 map->body 与 odom->body；实现见 pose_provider.cpp。
#include "unitree_topo_nav/pose_provider.hpp"
// 打包当前任务和路段信息，供监督器核对 route_id/segment_index。
#include "unitree_topo_nav/route_context_builder.hpp"
// 把内部安全判定转换成跨节点传递的消息。
#include "unitree_topo_nav/safety_runtime_adapter.hpp"
// 算 vx/vy/wz 的控制器；控制公式见 segment_controller.cpp。
#include "unitree_topo_nav/segment_controller.hpp"
// 短时起步脉冲状态机，根据位移、转角或超时结束脉冲。
#include "unitree_topo_nav/start_boost_controller.hpp"
// 规划查询服务，只返回节点序列和代价。
#include "unitree_topo_nav/srv/plan_path.hpp"
// 录点服务，请求把当前位置保存成一个拓扑节点。
#include "unitree_topo_nav/srv/record_waypoint.hpp"
// 更换拓扑文件服务，传入要加载的文件路径。
#include "unitree_topo_nav/srv/set_topology_file.hpp"
// 接入边投影、路线可达性和录点间距等几何约束。
#include "unitree_topo_nav/topology_constraints.hpp"
// 从拓扑文件解析节点与边，检查图数据是否有效。
#include "unitree_topo_nav/topology_store.hpp"
// 检查位姿跳变、采样间隔和运动连续性所用的类型。
#include "unitree_topo_nav/tf_jump_guard.hpp"
// 计算中间节点朝向下一条边的航向。
#include "unitree_topo_nav/transition_heading.hpp"
// 录点前核对质量和 map/odom 运动是否一致。
#include "unitree_topo_nav/waypoint_verification.hpp"

// namespace 是命名空间，把本包的名字放在 unitree_topo_nav 范围内，减少和其他包重名。
namespace unitree_topo_nav
{

// 匿名命名空间中的工具函数只在当前 .cpp 使用。
namespace
{

// using 给长类型取短名；:: 表示进入命名空间或类型内部。
using NavigateToNode = unitree_navigation_msgs::action::NavigateToNode;
// 一次导航任务的句柄类型，通过句柄取目标、取消、发反馈或结束任务。
using GoalHandleNavigateToNode = rclcpp_action::ServerGoalHandle<NavigateToNode>;
// 为 JSON 类型取短名，便于操作拓扑文件内容。
using json = nlohmann::json;

// 从四元数 q 计算平面朝向 yaw。四元数表达完整三维旋转，这里只取绕 Z 轴的角度。
// const ... & q 借用原数据且只读；double 是函数返回值的类型。
double quatToYaw(const geometry_msgs::msg::Quaternion & q)
{
  const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
  const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  return std::atan2(siny_cosp, cosy_cosp);
}

// 计算两个点的 XY 平面距离，忽略高度。hypot(dx,dy) 等价于 sqrt(dx*dx+dy*dy)。
double distance2d(const Pose2D & a, const Pose2D & b)
{
  const double dx = a.x - b.x;
  const double dy = a.y - b.y;
  return std::hypot(dx, dy);
}

// 在已加载的拓扑节点里按名字查 p2。返回 optional，让调用者明确处理“找不到”。
std::optional<TopologyNode> findNode(const TopologyMap & topology, const std::string & name)
{
  // auto 推断迭代器类型，可把迭代器理解成容器里的位置。
  // [&] 按引用捕获外部 name，后面的 lambda 逐个测试节点名称。
  const auto it = std::find_if(
    topology.nodes.begin(),
    topology.nodes.end(),
    [&](const TopologyNode & node) {return node.name == name;});
  if (it == topology.nodes.end()) {
    return std::nullopt;
  }
  // 前面已检查不是 end()，现在用 *it 取出找到的节点。
  return *it;
}

// 生成接入拓扑边的投影点，若后面还有目标，就让投影点朝向后续路段。
// 这是本次规划使用的节点对象，函数在内存中组织接入段。
TopologyNode makeStartEdgeProjectionNode(
  const NearestEdgeResult & nearest_edge,
  const TopologyNode & projected_start,
  const std::optional<TopologyNode> & first_route_target)
{
  TopologyNode projection = projected_start;
  projection.pose = nearest_edge.projection;
  // optional 放进 if 会检查是否有值，有值后用 -> 访问其中节点的 pose。
  if (first_route_target) {
    const double dx = first_route_target->pose.x - projection.pose.x;
    const double dy = first_route_target->pose.y - projection.pose.y;
    if (std::hypot(dx, dy) > 1e-9) {
      projection.pose.yaw = std::atan2(dy, dx);
    }
  }
  return projection;
}

// 准备返回给调用者的节点名列表，把规划内部生成的临时起点从开头去掉。
// vector<string> 可理解为一串字符串；auto node_names 会复制原列表再修改副本。
std::vector<std::string> externalPlannedNodes(
  const PlannedPath & planned,
  const ProjectedStartGraph & projected_start)
{
  auto node_names = planned.node_names;
  if (projected_start.temporary_start_node && !node_names.empty() &&
    node_names.front() == projected_start.start_node)
  {
    node_names.erase(node_names.begin());
  }
  return node_names;
}

// 创建空拓扑的 JSON 内容，给 nodes/edges/tasks 准备空数组，地图名取父目录名。
json makeEmptyTopologyJson(const std::filesystem::path & path)
{
  return json{
    {"map_name", path.parent_path().filename().string()},
    {"nodes", json::array()},
    {"edges", json::array()},
    {"tasks", json::array()},
  };
}

// 读取拓扑 JSON，缺文件时返回空结构，缺少必要数组时补齐。
// ifstream 是输入文件流；throw 把打开/解析失败交给上层 catch 处理。
json readTopologyJson(const std::filesystem::path & path)
{
  if (!std::filesystem::exists(path)) {
    return makeEmptyTopologyJson(path);
  }

  std::ifstream input(path);
  if (!input) {
    throw std::runtime_error("failed to open topology file: " + path.string());
  }
  json root = json::parse(input);
  if (!root.contains("nodes") || !root["nodes"].is_array()) {
    root["nodes"] = json::array();
  }
  if (!root.contains("edges") || !root["edges"].is_array()) {
    root["edges"] = json::array();
  }
  if (!root.contains("tasks") || !root["tasks"].is_array()) {
    root["tasks"] = json::array();
  }
  if (!root.contains("map_name") || !root["map_name"].is_string()) {
    root["map_name"] = path.parent_path().filename().string();
  }
  return root;
}

// 把 JSON 保存到路径 path。void 表示成功时没有返回值，失败通过异常报告。
// root.dump(2) 按两个空格缩进生成可阅读的 JSON 文本。
void writeTopologyJson(const std::filesystem::path & path, const json & root)
{
  if (!path.parent_path().empty()) {
    std::filesystem::create_directories(path.parent_path());
  }
  std::ofstream output(path);
  if (!output) {
    throw std::runtime_error("failed to write topology file: " + path.string());
  }
  output << root.dump(2) << '\n';
}

}  // namespace

// 本工程导航学习入口，沿 executeGoal() -> driveToNode() -> publishTwist() 阅读。
// 输入：NavigateToNode.action 给目标名 p2，topology.json 给点位和连边，TF 给当前位姿。
// SLAM 接入：FAST-LIO2 的 odom->body 与 localizer 的 map->odom 组合成 map->body。
// 控制：比较当前位姿与路段目标，SegmentController 算出机体系 vx/vy 和转向角速度 wz。
// A2 接入：/cmd_vel_nav -> nav_safety_supervisor -> /cmd_vel -> unitree_cmd_vel_bridge
// -> /api/sport/request；桥把 vx/vy/wz 写成 Move 请求的 x/y/z，z 表示角速度。
// class 定义对象类型；public 继承让本类拥有 ROS 节点提供的功能。
class TopoNavNode : public rclcpp::Node
{
 // public 下的成员可从类外访问，例如 main 可以创建本类对象。
 public:
  // 构造函数在节点对象创建时自动执行；这里负责参数、TF、发布者、订阅者等初始化。
  TopoNavNode()
  // 初始化基类 rclcpp::Node，并注册节点名 topo_nav_node。
  : Node("topo_nav_node"),
    // TF 缓冲区保存收到的坐标变换；监听器负责接收 TF 并写入缓冲区。
    tf_buffer_(this->get_clock()),
    tf_listener_(tf_buffer_)
  {
    // 一、基础配置：拓扑文件、速度话题、坐标系和运行模式。
    // this 是当前节点对象指针。declare_parameter<T>(名字,默认值) 注册并读取参数。
    // <T> 指定类型；代码默认值可被 launch/YAML 覆盖，应以实际启动配置为准。
    topology_file_ = this->declare_parameter<std::string>("topology_file", "");
    cmd_vel_topic_ = this->declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel_nav");
    robot_model_ = this->declare_parameter<std::string>("robot_model", "g1");
    drive_mode_ = this->declare_parameter<std::string>("drive_mode", "forward_only");
    body_frame_ = this->declare_parameter<std::string>("body_frame", "body");
    map_frame_ = this->declare_parameter<std::string>("map_frame", "map");
    odom_frame_ = this->declare_parameter<std::string>("odom_frame", "odom");

    // 二、TF 跳变检查：限制里程计、地图位姿的单次跳变、窗口跳变和变化速率。
    tf_jump_guard_config_.odom_translation_jump_m =
      this->declare_parameter<double>("odom_body_translation_jump_m", 0.35);
    tf_jump_guard_config_.odom_yaw_jump_rad =
      this->declare_parameter<double>("odom_body_yaw_jump_rad", 0.60);
    tf_jump_guard_config_.map_translation_jump_m =
      this->declare_parameter<double>("map_body_translation_jump_m", 0.35);
    tf_jump_guard_config_.map_yaw_jump_rad =
      this->declare_parameter<double>("map_body_yaw_jump_rad", 0.60);
    tf_jump_guard_config_.window_sec =
      this->declare_parameter<double>("tf_guard_window_sec", 0.5);
    tf_jump_guard_config_.odom_window_translation_m =
      this->declare_parameter<double>("odom_body_window_translation_m", 1.0);
    tf_jump_guard_config_.odom_window_yaw_rad =
      this->declare_parameter<double>("odom_body_window_yaw_rad", 1.0);
    tf_jump_guard_config_.map_window_translation_m =
      this->declare_parameter<double>("map_body_window_translation_m", 1.0);
    tf_jump_guard_config_.map_window_yaw_rad =
      this->declare_parameter<double>("map_body_window_yaw_rad", 1.0);
    tf_jump_guard_config_.map_odom_window_translation_mismatch =
      this->declare_parameter<double>("map_odom_window_translation_mismatch", 0.5);
    tf_jump_guard_config_.map_odom_window_yaw_mismatch_rad =
      this->declare_parameter<double>("map_odom_window_yaw_mismatch_rad", 0.5);
    tf_jump_guard_config_.max_sample_gap_sec =
      this->declare_parameter<double>("tf_max_sample_gap_sec", 1.0);
    tf_jump_guard_config_.max_odom_translation_rate_mps =
      this->declare_parameter<double>("tf_max_odom_translation_rate_mps", 2.0);
    tf_jump_guard_config_.max_odom_yaw_rate_radps =
      this->declare_parameter<double>("tf_max_odom_yaw_rate_radps", 2.0);
    tf_jump_guard_config_.max_map_translation_rate_mps =
      this->declare_parameter<double>("tf_max_map_translation_rate_mps", 2.0);
    tf_jump_guard_config_.max_map_yaw_rate_radps =
      this->declare_parameter<double>("tf_max_map_yaw_rate_radps", 2.0);
    navigation_session_config_.normal_tf = tf_jump_guard_config_;
    pose_provider_config_.lookup_timeout_sec =
      this->declare_parameter<double>("tf_lookup_timeout_sec", 0.20);
    pose_provider_config_.source_stale_timeout_sec =
      this->declare_parameter<double>("tf_source_stale_timeout_sec", 0.50);
    pose_provider_config_.source_future_tolerance_sec =
      this->declare_parameter<double>("tf_source_future_tolerance_sec", 0.05);
    // auto & 是引用别名，下面对 stopped_tf 的赋值直接写回会话配置子对象。
    // 这些参数控制停车后观察多久、多少新样本、允许漂移多少。
    auto & stopped_tf = navigation_session_config_.stopped_tf;
    stopped_tf.observe_window_sec =
      this->declare_parameter<double>("stopped_tf_observe_window_sec", 0.50);
    stopped_tf.observe_timeout_sec =
      this->declare_parameter<double>("stopped_tf_observe_timeout_sec", 5.00);
    stopped_tf.sample_stale_timeout_sec =
      this->declare_parameter<double>("stopped_tf_sample_stale_timeout_sec", 0.50);
    stopped_tf.healthy_hold_sec =
      this->declare_parameter<double>("stopped_tf_healthy_hold_sec", 1.50);
    // 先读取有符号整数并检查正数，再转为无符号计数；static_cast 显式转换类型。
    const int stopped_tf_minimum_fresh_samples =
      this->declare_parameter<int>("stopped_tf_minimum_fresh_samples", 6);
    stopped_tf.minimum_fresh_samples = stopped_tf_minimum_fresh_samples > 0 ?
      static_cast<std::uint32_t>(stopped_tf_minimum_fresh_samples) : 0U;
    stopped_tf.max_stopped_window_odom_translation_m = this->declare_parameter<double>(
      "stopped_tf_max_odom_window_translation_m", 0.05);
    stopped_tf.max_stopped_window_odom_yaw_rad = this->declare_parameter<double>(
      "stopped_tf_max_odom_window_yaw_rad", 0.10);
    stopped_tf.max_stopped_window_map_translation_m = this->declare_parameter<double>(
      "stopped_tf_max_map_window_translation_m", 0.05);
    stopped_tf.max_stopped_window_map_yaw_rad = this->declare_parameter<double>(
      "stopped_tf_max_map_window_yaw_rad", 0.10);
    // hard_* 为硬故障界限；单样本或时间窗口达到界限会触发锁定，恢复还需满足更严格条件。
    stopped_tf.hard_odom_single_translation_m = this->declare_parameter<double>(
      "stopped_tf_hard_odom_single_translation_m", 0.35);
    stopped_tf.hard_odom_single_yaw_rad = this->declare_parameter<double>(
      "stopped_tf_hard_odom_single_yaw_rad", 0.60);
    stopped_tf.hard_map_single_translation_m = this->declare_parameter<double>(
      "stopped_tf_hard_map_single_translation_m", 1.00);
    stopped_tf.hard_map_single_yaw_rad = this->declare_parameter<double>(
      "stopped_tf_hard_map_single_yaw_rad", 0.60);
    stopped_tf.hard_odom_window_translation_m = this->declare_parameter<double>(
      "stopped_tf_hard_odom_window_translation_m", 1.00);
    stopped_tf.hard_odom_window_yaw_rad = this->declare_parameter<double>(
      "stopped_tf_hard_odom_window_yaw_rad", 1.00);
    stopped_tf.hard_map_window_translation_m = this->declare_parameter<double>(
      "stopped_tf_hard_map_window_translation_m", 1.00);
    stopped_tf.hard_map_window_yaw_rad = this->declare_parameter<double>(
      "stopped_tf_hard_map_window_yaw_rad", 1.00);
    // net 是停车起点到当前的净移动，cumulative 是每小步累计，可发现来回晃动。
    stopped_tf.max_stopped_net_translation_m = this->declare_parameter<double>(
      "stopped_tf_max_net_translation_m", 0.15);
    stopped_tf.max_stopped_net_yaw_rad = this->declare_parameter<double>(
      "stopped_tf_max_net_yaw_rad", 0.30);
    stopped_tf.max_stopped_cumulative_path_m = this->declare_parameter<double>(
      "stopped_tf_max_cumulative_path_m", 0.30);
    stopped_tf.max_stopped_cumulative_yaw_rad = this->declare_parameter<double>(
      "stopped_tf_max_cumulative_yaw_rad", 0.60);
    // 恢复要比较当前位姿和可信基准的沿线、横向、朝向差值；innovation 指这种差。
    stopped_tf.max_recovery_along_innovation_m = this->declare_parameter<double>(
      "stopped_tf_max_recovery_along_innovation_m", 0.20);
    stopped_tf.max_recovery_cross_innovation_m = this->declare_parameter<double>(
      "stopped_tf_max_recovery_cross_innovation_m", 0.15);
    stopped_tf.max_recovery_yaw_innovation_rad = this->declare_parameter<double>(
      "stopped_tf_max_recovery_yaw_innovation_rad", 0.30);
    stopped_tf.hard_along_innovation_m = this->declare_parameter<double>(
      "stopped_tf_hard_along_innovation_m", 1.00);
    stopped_tf.hard_cross_innovation_m = this->declare_parameter<double>(
      "stopped_tf_hard_cross_innovation_m", 1.00);
    stopped_tf.hard_yaw_innovation_rad = this->declare_parameter<double>(
      "stopped_tf_hard_yaw_innovation_rad", 0.60);
    // 停车观察是否参考全局 map 位姿，按当前型号 YAML 选择。
    stopped_tf.use_map_body_evidence = this->declare_parameter<bool>(
      "stopped_tf_use_map_body_evidence", true);

    // 三、路由上下文、控制频率和最终到点容差。
    // 恢复允许偏离原路段的范围；下面的走廊参数用于发布上下文，当前不直接生成绕障轨迹。
    route_recovery_tolerance_m_ =
      this->declare_parameter<double>("route_recovery_tolerance_m", 1.00);
    route_context_builder_config_.corridor_half_width =
      this->declare_parameter<double>("route_context_corridor_half_width", 1.00);
    route_context_builder_config_.absolute_max_deviation =
      this->declare_parameter<double>("route_context_absolute_max_deviation", 2.00);
    control_rate_hz_ = this->declare_parameter<double>("control_rate_hz", 20.0);
    localization_quality_topic_ =
      this->declare_parameter<std::string>(
      "localization_quality_topic", "/localizer/quality");
    // Q 质量门配置：多久没有新消息停车、连续失败多少次停车、成功多少次检查恢复。
    // 本节点质量门与独立 nav_safety_supervisor 各自检查，参数需分别核实。
    LocalizationQualityGateConfig localization_quality_config;
    localization_quality_config.stale_suspect_timeout_sec =
      this->declare_parameter<double>(
      "localization_quality_stale_suspect_timeout_sec", 1.5);
    localization_quality_config.stale_hard_timeout_sec =
      this->declare_parameter<double>(
      "localization_quality_stale_hard_timeout_sec", 2.5);
    localization_quality_config.suspect_consecutive_failures =
      this->declare_parameter<int>(
      "localization_quality_suspect_consecutive_failures", 1);
    localization_quality_config.hard_consecutive_failures =
      this->declare_parameter<int>(
      "localization_quality_hard_consecutive_failures", 2);
    localization_quality_config.recovery_consecutive_successes =
      this->declare_parameter<int>(
      "localization_quality_recovery_consecutive_successes", 2);
    localization_quality_config.producer_lost_after_failures =
      this->declare_parameter<int>(
      "localization_quality_producer_lost_after_failures", 2);
    localization_quality_config.producer_recover_after_successes =
      this->declare_parameter<int>(
      "localization_quality_producer_recover_after_successes", 2);
    // 旧 goal_* 用于默认值回退及部分会话几何输入；实际最终点判定看 precise_* 和 relaxed_*。
    goal_xy_tolerance_ = this->declare_parameter<double>("goal_xy_tolerance", 0.2);
    goal_yaw_tolerance_ = this->declare_parameter<double>("goal_yaw_tolerance", 0.15);
    // 进入这段距离后开始点位调整，下面 precise 为最终点精度，coarse 为中间点精度。
    arrival_config_.line_follow_position_tolerance =
      this->declare_parameter<double>("line_follow_position_tolerance", 0.10);
    arrival_config_.precise_xy_tolerance =
      this->declare_parameter<double>("precise_xy_tolerance", 0.02);
    arrival_config_.precise_yaw_tolerance =
      this->declare_parameter<double>("precise_yaw_tolerance", 0.05);
    arrival_config_.coarse_xy_tolerance =
      this->declare_parameter<double>("coarse_xy_tolerance", goal_xy_tolerance_);
    arrival_config_.coarse_yaw_tolerance =
      this->declare_parameter<double>("coarse_yaw_tolerance", goal_yaw_tolerance_);
    // 最终点先尝试 precise 精度，fine 超时后允许 relaxed 精度，两阶段分别有时限。
    // 实现见 arrival_evaluator.cpp，这里只把参数读入 ArrivalConfig。
    arrival_config_.final_relaxed_xy_tolerance =
      this->declare_parameter<double>(
      "final_relaxed_xy_tolerance", arrival_config_.final_relaxed_xy_tolerance);
    arrival_config_.final_relaxed_yaw_tolerance =
      this->declare_parameter<double>(
      "final_relaxed_yaw_tolerance", arrival_config_.final_relaxed_yaw_tolerance);
    // 中间点面向下一段时的角度容差；最终点对齐拓扑里记录的 yaw。
    transit_heading_tolerance_ =
      this->declare_parameter<double>(
      "transit_heading_tolerance", arrival_config_.coarse_yaw_tolerance);
    arrival_config_.fine_adjust_timeout_sec =
      this->declare_parameter<double>("fine_adjust_timeout_sec", 10.0);
    arrival_config_.final_adjust_timeout_sec =
      this->declare_parameter<double>("final_adjust_timeout_sec", 20.0);
    arrival_config_.coarse_adjust_timeout_sec = this->declare_parameter<double>("coarse_adjust_timeout_sec", 25.0);
    // 接入边距离使用三维位置，点的高度也会影响能否接入；录点最小间距控制点的疏密。
    max_start_edge_distance_ = this->declare_parameter<double>("max_start_edge_distance", 1.0);
    min_waypoint_distance_ = this->declare_parameter<double>("min_waypoint_distance", 1.0);
    // 录点质量检查开关和阈值；行进中另有定位质量门检查。
    waypoint_verification_enabled_ =
      this->declare_parameter<bool>("waypoint_verification_enabled", true);
    waypoint_verification_config_.quality_stale_timeout_sec =
      this->declare_parameter<double>("waypoint_quality_stale_timeout_sec", 2.0);
    waypoint_verification_config_.max_map_odom_translation_mismatch_m =
      this->declare_parameter<double>(
      "waypoint_max_map_odom_translation_mismatch_m", 1.0);
    waypoint_verification_config_.max_map_odom_yaw_mismatch_rad =
      this->declare_parameter<double>(
      "waypoint_max_map_odom_yaw_mismatch_rad", 0.30);
    waypoint_verification_ = WaypointVerification(waypoint_verification_config_);
    // 控制参数：max_* 为上限，min_* 为小幅非零修正的速度下限；x/y 是平移，wz 是转向。
    // 沿边和精调怎样使用这些值，见 segment_controller.cpp。
    controller_config_.max_vx = this->declare_parameter<double>("max_vx", 0.35);
    controller_config_.max_vy = this->declare_parameter<double>("max_vy", 0.2);
    controller_config_.max_wz = this->declare_parameter<double>("max_wz", 0.5);
    controller_config_.min_vx = this->declare_parameter<double>("min_vx", 0.10);
    controller_config_.min_wz = this->declare_parameter<double>("min_wz", 0.10);
    controller_config_.min_vy = this->declare_parameter<double>("min_vy", controller_config_.min_vx);
    // boost 为从静止开始迈步的短时速度脉冲，位移/转角达标或超时后退出。
    start_boost_vx_ = this->declare_parameter<double>("start_boost_vx", 0.36);
    start_boost_timeout_sec_ =
      this->declare_parameter<double>("start_boost_timeout_sec", 1.0);
    start_boost_confirm_distance_m_ =
      this->declare_parameter<double>("start_boost_confirm_distance_m", 0.05);
    start_boost_wz_ = this->declare_parameter<double>("start_boost_wz", 0.75);
    start_yaw_boost_timeout_sec_ =
      this->declare_parameter<double>("start_yaw_boost_timeout_sec", 1.0);
    start_yaw_boost_confirm_rad_ =
      this->declare_parameter<double>("start_yaw_boost_confirm_rad", 1.047);
    // 比例增益 kp 将误差转换成速度。kp_y 沿边时转成航向修正，精调时转成横移速度。
    controller_config_.kp_x = this->declare_parameter<double>("kp_x", 0.8);
    controller_config_.kp_y = this->declare_parameter<double>("kp_y", 0.8);
    controller_config_.kp_yaw = this->declare_parameter<double>("kp_yaw", 1.5);
    // 朝向偏得太大先原地转，max_line_heading_correction 限制横向误差带来的额外目标航向。
    controller_config_.heading_align_tolerance =
      this->declare_parameter<double>("heading_align_tolerance", 0.8);
    controller_config_.max_line_heading_correction =
      this->declare_parameter<double>("max_line_heading_correction", 0.6);
    // 允许末端精调倒退/横移；正常沿边跟踪以前进和转向为主。
    controller_config_.allow_reverse = this->declare_parameter<bool>("allow_reverse", false);
    controller_config_.allow_strafe = this->declare_parameter<bool>("allow_strafe", false);

    // 当前配置只实现 forward_only；其他 drive_mode 会输出警告，不会切换控制算法。
    if (drive_mode_ != "forward_only") {
      RCLCPP_WARN(
        this->get_logger(),
        "drive_mode '%s' is not implemented yet; topo_nav_node will use forward_only control",
        drive_mode_.c_str());
    }

    // 障碍 ROI 是 body 坐标中的检测框，x 前、y 左、z 上。先读前方框和机身尺寸。
    obstacle_cloud_topic_ =
      this->declare_parameter<std::string>("obstacle_cloud_topic", "/fastlio2/body_cloud");
    const double obstacle_min_x = this->declare_parameter<double>("obstacle_min_x", 0.25);
    const double obstacle_max_x = this->declare_parameter<double>("obstacle_max_x", 0.9);
    const double obstacle_min_y = this->declare_parameter<double>("obstacle_min_y", -0.35);
    const double obstacle_max_y = this->declare_parameter<double>("obstacle_max_y", 0.35);
    const double obstacle_min_z = this->declare_parameter<double>("obstacle_min_z", -0.5);
    const double obstacle_max_z = this->declare_parameter<double>("obstacle_max_z", 0.5);
    const double robot_body_length = this->declare_parameter<double>("robot_body_length", 1.0);
    const double robot_body_width = this->declare_parameter<double>("robot_body_width", 0.6);
    const double obstacle_side_margin =
      this->declare_parameter<double>("obstacle_side_margin", 0.2);

    // {...} 按结构体字段顺序初始化 x/y/z 上下界和验证标志。下面依次配置前后左右四向框。
    obstacle_roi_config_.front = {
      obstacle_min_x, obstacle_max_x,
      obstacle_min_y, obstacle_max_y,
      obstacle_min_z, obstacle_max_z,
      this->declare_parameter<bool>("obstacle_front_roi_verified", false)};
    obstacle_roi_config_.rear = {
      this->declare_parameter<double>("obstacle_rear_min_x", -0.5),
      this->declare_parameter<double>("obstacle_rear_max_x", -0.25),
      this->declare_parameter<double>("obstacle_rear_min_y", -0.35),
      this->declare_parameter<double>("obstacle_rear_max_y", 0.35),
      obstacle_min_z, obstacle_max_z,
      this->declare_parameter<bool>("obstacle_rear_roi_verified", false)};
    obstacle_roi_config_.left = {
      this->declare_parameter<double>("obstacle_left_min_x", -0.5),
      this->declare_parameter<double>("obstacle_left_max_x", 0.5),
      this->declare_parameter<double>("obstacle_left_min_y", 0.25),
      this->declare_parameter<double>("obstacle_left_max_y", 0.5),
      obstacle_min_z, obstacle_max_z,
      this->declare_parameter<bool>("obstacle_left_roi_verified", false)};
    obstacle_roi_config_.right = {
      this->declare_parameter<double>("obstacle_right_min_x", -0.5),
      this->declare_parameter<double>("obstacle_right_max_x", 0.5),
      this->declare_parameter<double>("obstacle_right_min_y", -0.5),
      this->declare_parameter<double>("obstacle_right_max_y", -0.25),
      obstacle_min_z, obstacle_max_z,
      this->declare_parameter<bool>("obstacle_right_roi_verified", false)};
    // 旋转净空检查还需要机身长宽、旋转中心、额外余量和高度范围。
    obstacle_rotation_roi_config_ = {
      robot_body_length,
      robot_body_width,
      this->declare_parameter<double>("rotation_center_x", 0.0),
      this->declare_parameter<double>("rotation_center_y", 0.0),
      this->declare_parameter<double>("rotation_clearance_margin", obstacle_side_margin),
      obstacle_min_z,
      obstacle_max_z,
      this->declare_parameter<bool>("obstacle_rotation_roi_verified", false)};
    // 扩展平移检测框宽度，至少覆盖机身半宽和安全余量；非法配置交安全门阻断。
    const auto expanded_obstacle_roi = expandTranslationSafetyWidth(
      obstacle_roi_config_, robot_body_width, obstacle_side_margin);
    if (expanded_obstacle_roi) {
      obstacle_roi_config_ = *expanded_obstacle_roi;
    } else {
      obstacle_gate_config_.configuration_valid = false;
    }
    // 障碍点数达到阈值就阻挡对应方向；点云过期和覆盖是否验证也参与判定。
    const int obstacle_min_points = this->declare_parameter<int>("obstacle_min_points", 5);
    obstacle_gate_config_.obstacle_min_points = obstacle_min_points > 0 ?
      static_cast<std::uint32_t>(obstacle_min_points) : 0U;
    obstacle_gate_config_.cloud_stale_timeout_sec =
      this->declare_parameter<double>("obstacle_cloud_stale_timeout_sec", 0.5);
    obstacle_gate_config_.require_verified_coverage =
      this->declare_parameter<bool>("obstacle_require_verified_coverage", false);
    obstacle_wait_sec_ = this->declare_parameter<double>("obstacle_wait_sec", 5.0);

    // 障碍等待参数：每次等待固定时长，超过次数上限后导航失败。
    obstacle_max_wait_count_ =
      static_cast<unsigned int>(this->declare_parameter<int>("obstacle_max_wait_count", 6));

    // 下面配置 ROS 通信名字，消息内容类型则由 .action/.srv 定义。
    const auto action_name =
      this->declare_parameter<std::string>("navigate_action_name", "/navigate_to_node");
    const auto set_topology_service =
      this->declare_parameter<std::string>("set_topology_service", "/topo_nav/set_topology_file");
    const auto plan_path_service =
      this->declare_parameter<std::string>("plan_path_service", "/topo_nav/plan_path");
    const auto record_waypoint_service =
      this->declare_parameter<std::string>("record_waypoint_service", "/topo_nav/record_waypoint");

    // 四、创建安全适配器和定位质量门。
    // 它们负责把点云、TF 和 localization 质量证据转换为统一导航决策。
    // make_unique 创建由 unique_ptr 独占管理的对象，对象寿命随持有者管理。
    obstacle_cloud_adapter_ =
      std::make_unique<ObstacleCloudAdapter>(
      body_frame_, obstacle_roi_config_, obstacle_rotation_roi_config_);
    obstacle_safety_runtime_ = std::make_unique<ObstacleSafetyRuntime>(
      obstacle_roi_config_, obstacle_rotation_roi_config_, obstacle_gate_config_);
    localization_quality_gate_ =
      std::make_unique<LocalizationQualityCommandGate>(localization_quality_config);

    // 五、创建发布者。/cmd_vel_nav 是导航候选速度，最终机器人速度由安全监督器门控。
    // create_publisher<T>(话题名,10) 创建消息类型 T 的发布者，10 为历史队列深度。
    cmd_pub_ = this->create_publisher<geometry_msgs::msg::Twist>(cmd_vel_topic_, 10);
    safety_status_pub_ =
      this->create_publisher<unitree_navigation_msgs::msg::NavigationSafetyStatus>(
      this->declare_parameter<std::string>(
        "safety_status_topic", "/topo_nav/safety_status"),
      10);
    safety_event_pub_ = this->create_publisher<unitree_navigation_msgs::msg::SafetyEvent>(
      this->declare_parameter<std::string>("safety_event_topic", "/topo_nav/safety_event"),
      10);
    route_context_pub_ =
      this->create_publisher<unitree_navigation_msgs::msg::RouteContext>(
      this->declare_parameter<std::string>("route_context_topic", "/topo_nav/route_context"),
      10);
    // 六、创建订阅者：接收定位质量和机器人机体系障碍点云。
    // std::bind 绑定成员函数和 this，_1 将接收消息参数；ROS 收到消息才调用回调。
    if (!localization_quality_topic_.empty()) {
      localization_quality_sub_ =
        this->create_subscription<unitree_navigation_msgs::msg::LocalizationQuality>(
        localization_quality_topic_,
        localizationQualitySubscriptionQos(),
        std::bind(
          &TopoNavNode::localizationQualityCallback, this, std::placeholders::_1));
    }
    if (!obstacle_cloud_topic_.empty()) {
      obstacle_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        obstacle_cloud_topic_,
        rclcpp::SensorDataQoS(),
        std::bind(&TopoNavNode::obstacleCloudCallback, this, std::placeholders::_1));
    }

    // 七、创建 Service：切换拓扑、规划路径和录入航点。
    // 服务回调 _1/_2 接收 request/response，一次请求对应一次响应。
    set_topology_service_ = this->create_service<unitree_topo_nav::srv::SetTopologyFile>(
      set_topology_service,
      std::bind(&TopoNavNode::handleSetTopologyFile, this, std::placeholders::_1, std::placeholders::_2));
    plan_path_service_ = this->create_service<unitree_topo_nav::srv::PlanPath>(
      plan_path_service,
      std::bind(&TopoNavNode::handlePlanPath, this, std::placeholders::_1, std::placeholders::_2));
    record_waypoint_service_ = this->create_service<unitree_topo_nav::srv::RecordWaypoint>(
      record_waypoint_service,
      std::bind(&TopoNavNode::handleRecordWaypoint, this, std::placeholders::_1, std::placeholders::_2));

    // 八、创建导航 Action Server，接收目标节点并启动 executeGoal() 执行导航。
    // 登记 Action 接单、取消和开始执行三个回调，登记时不会立即跑任务。
    navigate_action_server_ = rclcpp_action::create_server<NavigateToNode>(
      this,
      action_name,
      std::bind(&TopoNavNode::handleGoal, this, std::placeholders::_1, std::placeholders::_2),
      std::bind(&TopoNavNode::handleCancel, this, std::placeholders::_1),
      std::bind(&TopoNavNode::handleAccepted, this, std::placeholders::_1));

    // 九、启动时加载 topology.json；加载失败只记录错误，不让构造函数抛出异常。
    if (!topology_file_.empty()) {
      try {
        loadTopology(topology_file_, true);
      } catch (const std::exception & e) {
        RCLCPP_ERROR(this->get_logger(), "Failed to load topology_file '%s': %s", topology_file_.c_str(), e.what());
      }
    }

    RCLCPP_INFO(
      this->get_logger(),
      "topo_nav_node started, robot_model=%s, drive_mode=%s, action=%s, topology_file=%s, cmd_vel=%s",
      robot_model_.c_str(),
      drive_mode_.c_str(),
      action_name.c_str(),
      topology_file_.empty() ? "<empty>" : topology_file_.c_str(),
      cmd_vel_topic_.c_str());
  }

 // private 下的成员由类内部使用，将具体实现封装在节点对象里。
 private:
  // 【拓扑管理】从文件生成可规划的内存图，必要时创建空文件，再更新名字索引。
  // std::lock_guard 进入作用域就加锁，离开自动解锁；std::move 把 loaded 的内容转交成员。
  void loadTopology(const std::filesystem::path & path, bool create_if_missing)
  {
    if (path.empty()) {
      throw std::runtime_error("topology_path is empty");
    }
    if (!std::filesystem::exists(path)) {
      if (!create_if_missing) {
        throw std::runtime_error("topology file does not exist: " + path.string());
      }
      writeTopologyJson(path, makeEmptyTopologyJson(path));
    }

    auto loaded = topology_store_.load(path);
    std::lock_guard<std::mutex> lock(topology_mutex_);
    topology_ = std::move(loaded);
    topology_file_ = path.string();
    rebuildNodeIndexLocked();
  }

  // 取得拓扑的一份副本。成员函数末尾 const 表示这里不修改普通成员。
  // 先加锁再复制，导航线程就可以持有自己的图，避免读取到一半更新的数据。
  TopologyMap topologySnapshot() const
  {
    std::lock_guard<std::mutex> lock(topology_mutex_);
    return topology_;
  }

  // 清空并重建“名字 -> 节点”索引。函数名 Locked 提醒调用者先持有拓扑锁。
  // for (const auto & node : ...) 依次只读借用每一个节点。
  void rebuildNodeIndexLocked()
  {
    nodes_by_name_.clear();
    for (const auto & node : topology_.nodes) {
      nodes_by_name_[node.name] = node;
    }
  }

  // 【定位入口】查询机器人 body 在指定 parent_frame 下的位置和 yaw。
  // parent_frame=map 得全局位姿，=odom 得局部里程计位姿；失败返回空 optional。
  // error_message 是可选输出指针，默认 nullptr 表示调用者不接收详细错误。
  std::optional<Pose2D> lookupBodyPose(
    const std::string & parent_frame,
    std::string * error_message = nullptr)
  {
    try {
      // 参数依次是目标系、源系、查询时间、等待时长。TimePointZero 表示最新可用变换。
      const auto tf = tf_buffer_.lookupTransform(
        parent_frame,
        body_frame_,
        tf2::TimePointZero,
        tf2::durationFromSec(0.2));

      Pose2D pose;
      pose.x = tf.transform.translation.x;
      pose.y = tf.transform.translation.y;
      pose.z = tf.transform.translation.z;
      pose.yaw = quatToYaw(tf.transform.rotation);
      // NaN/无穷大不能拿来控制；! 是取反，|| 是任意条件成立，&& 是条件都成立。
      if (
        !std::isfinite(pose.x) || !std::isfinite(pose.y) || !std::isfinite(pose.z) ||
        !std::isfinite(pose.yaw))
      {
        if (error_message != nullptr) {
          *error_message = "non-finite " + parent_frame + " -> " + body_frame_ + " transform";
        }
        return std::nullopt;
      }
      // 正常返回有值的 optional，catch 接住查询异常后用 nullopt 返回无结果。
      return pose;
    } catch (const std::exception & e) {
      if (error_message != nullptr) {
        *error_message = e.what();
      }
      return std::nullopt;
    }
  }

  // 查询 map->body，供规划查询和录点使用；行进控制使用下方更严格的 PoseProvider。
  std::optional<Pose2D> lookupCurrentPose(std::string * error_message = nullptr)
  {
    return lookupBodyPose(map_frame_, error_message);
  }

  // 录点前检查：地图位姿、里程计和定位质量能否支持保存当前点。
  // 这里只组装证据，具体比较由 waypoint_verification.cpp 完成。
  WaypointVerificationDecision verifyWaypointEvidence(const Pose2D & map_pose)
  {
    WaypointEvidence evidence;
    evidence.pose_ready = true;
    evidence.map_body = {map_pose.x, map_pose.y, map_pose.yaw};

    std::string odom_error;
    const auto odom_pose = lookupBodyPose(odom_frame_, &odom_error);
    if (!odom_pose) {
      WaypointVerificationDecision decision;
      decision.reason = WaypointVerificationReason::kPoseUnavailable;
      decision.message = odom_error;
      return decision;
    }
    evidence.odom_body = {odom_pose->x, odom_pose->y, odom_pose->yaw};
    evidence.source_stamp_sec = this->now().seconds();
    evidence.steady_stamp_sec = steadyNowSeconds();

    const auto quality = evaluateLocalizationQualityRuntime(
      LocalizationQualityCommandCheckpoint::kFinalCommandPublish);
    evidence.quality_healthy =
      quality.action == LocalizationQualityGateAction::kAllowCommand;
    evidence.quality_fresh =
      quality.gate_decision.steady_age_sec <=
      waypoint_verification_config_.quality_stale_timeout_sec;
    return waypoint_verification_.evaluate(evidence, evidence.steady_stamp_sec);
  }

  // 向导航输出话题发布全零 Twist，用于完成、取消、等待和故障停车。
  // 本项目默认发布 /cmd_vel_nav，独立监督器再输出最终 /cmd_vel。
  void publishZeroCmd()
  {
    geometry_msgs::msg::Twist cmd;
    cmd_pub_->publish(cmd);
  }

  // 把内部 VelocityCommand 转成 ROS 标准 Twist 并发布，供安全监督器消费。
  void publishTwist(const VelocityCommand & command)
  {
    // 导航输出为机体系速度；angular.z 是 rad/s，目标 yaw 由控制器转换为该角速度。
    geometry_msgs::msg::Twist msg;
    msg.linear.x = command.vx;
    msg.linear.y = command.vy;
    msg.angular.z = command.wz;
    cmd_pub_->publish(msg);
  }

  // 读取单调时钟秒数，用来计时和判断接收数据是否过期。
  // static 表示这个工具函数不需要访问某个节点对象；它与 ROS 消息时间是不同时间基准。
  static double steadyNowSeconds()
  {
    return std::chrono::duration<double>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
  }

  // 把安全模块的 x/y/yaw 加上单独传入的 z，转换为导航模块的位姿类型。
  // converted 是局部变量，return 时把结果交回调用者。
  static Pose2D toPose2D(
    const unitree_nav_safety::PlanarPose & pose,
    double z)
  {
    Pose2D converted;
    converted.x = pose.x;
    converted.y = pose.y;
    converted.z = z;
    converted.yaw = pose.yaw;
    return converted;
  }

  // 把导航位姿缩成安全模块需要的 x/y/yaw；{...} 按成员顺序初始化返回对象。
  static unitree_nav_safety::PlanarPose toSafetyPose(const Pose2D & pose)
  {
    return {pose.x, pose.y, pose.yaw};
  }

  // 把同一时刻的 map/odom 位姿及时间戳，打包成路段状态机的一次位姿样本。
  static SessionPoseSample toSessionPose(const CoherentPoseSample & sample)
  {
    SessionPoseSample converted;
    converted.map_body = sample.map_body;
    converted.odom_body = sample.odom_body;
    converted.source_stamp_sec = sample.source_stamp_sec;
    converted.steady_stamp_sec = sample.steady_stamp_sec;
    converted.unique_source_sample = sample.unique_source_sample;
    return converted;
  }

  // 提取质量门的结论和序号，路段状态机据此决定正常走、等待恢复或终止。
  static QualitySafetyView toQualityView(const LocalizationQualityDecision & decision)
  {
    QualitySafetyView view;
    view.evidence_state = decision.evidence_state;
    view.safety_state = decision.safety_state;
    view.command_allowed = decision.command_allowed;
    view.recovery_check_required = decision.recovery_check_required;
    view.hard_fault_latched = decision.hard_fault_latched;
    view.level1_recovery_eligible = decision.level1_recovery_eligible;
    view.sequence = decision.sequence;
    return view;
  }

  // 组装状态机一轮 tick 的所有输入：取消、路段编号、时间、位姿、质量、障碍和候选速度。
  // 函数只准备输入；navigation_session.tick(input) 才推进状态并产出速度决策。
  NavigationSessionTickInput makeSessionInput(
    const PoseProviderResult & pose_result,
    const LocalizationQualityRuntimeDecision & quality,
    const ObstacleRuntimeDecision & obstacle,
    const VelocityCommand & candidate,
    std::uint32_t segment_index,
    double steady_now_sec,
    bool cancel_requested) const
  {
    NavigationSessionTickInput input;
    input.cancel_requested = cancel_requested;
    input.active_segment_index = segment_index;
    input.steady_now_sec = steady_now_sec;
    input.pose_ready = pose_result.ready();
    if (pose_result.ready()) {
      input.pose = toSessionPose(pose_result.sample);
    }
    input.quality = toQualityView(quality.gate_decision);
    // “能可靠判断障碍”和“当前方向没有障碍”分别填写，输入丢失不能当作道路畅通。
    input.obstacle_evidence_valid =
      obstacle.gate_decision.cloud_valid &&
      obstacle.action != ObstacleGateAction::kFailSensor &&
      obstacle.action != ObstacleGateAction::kFailCommand;
    input.obstacle_clear = obstacle.action == ObstacleGateAction::kPublishCommand;
    // 此字段这里只检查 ROS 上下文；TF、点云和 Q 的有效期由它们各自的检查负责。
    input.required_inputs_fresh = rclcpp::ok();
    input.candidate_command = {candidate.vx, candidate.vy, candidate.wz};
    return input;
  }

  // 构造仅用于障碍证据检查的探测命令；零候选也可能需要检查前方。
  // 这个返回值送入障碍判断，真实输出仍由路段控制和安全状态机决定。
  VelocityCommand obstacleEvidenceCandidate(const VelocityCommand & candidate) const
  {
    const auto probe = obstacleEvidenceProbeCommand(
      {candidate.vx, candidate.vy, candidate.wz}, controller_config_.max_vx);
    return {probe.vx, probe.vy, probe.wz};
  }

  // 分配一个非零安全会话编号。++ 后缀表示先返回旧值，再把成员值加一。
  std::uint64_t allocateSessionId()
  {
    const std::lock_guard<std::mutex> lock(active_goal_mutex_);
    if (next_session_id_ == 0U) {
      next_session_id_ = 1U;
    }
    return next_session_id_++;
  }

  // 分配一次完整导航的 route_id。每条实际执行路段另用 segment_index 区分。
  std::uint64_t allocateRouteId()
  {
    const std::lock_guard<std::mutex> lock(active_goal_mutex_);
    if (next_route_id_ == 0U) {
      next_route_id_ = 1U;
    }
    return next_route_id_++;
  }

  // 发布“正在执行哪条任务、哪一段、起终点在哪里”。
  // RouteContextBuilder 在 route_context_builder.cpp；编号一致性供独立监督器检查。
  void publishRouteContext(
    std::uint64_t route_id,
    std::uint32_t segment_index,
    const TopologyNode & segment_start,
    const TopologyNode & target,
    const std::optional<TopologyNode> & next_node,
    bool final_goal)
  {
    if (!route_context_pub_) {
      return;
    }
    try {
      RouteContextBuilder builder(route_context_builder_config_);
      auto msg = builder.buildFollowEdge(
        route_id, segment_index, segment_start, target, next_node, final_goal);
      msg.header.stamp = this->now();
      msg.header.frame_id = map_frame_;
      route_context_pub_->publish(msg);
    } catch (const std::exception & e) {
      RCLCPP_ERROR_THROTTLE(
        this->get_logger(),
        *this->get_clock(),
        2000,
        "Failed to build RouteContext for route=%lu segment=%u: %s",
        static_cast<unsigned long>(route_id),
        segment_index,
        e.what());
    }
  }

  // 按候选 vx/vy/wz 的运动方向检查最新点云和净空，得出放行、等障碍或输入故障。
  // 同时传 ROS 时间和单调时间，以便检查点云源时间与接收时间。
  ObstacleRuntimeDecision evaluateObstacleRuntime(
    const VelocityCommand & command)
  {
    const unitree_nav_safety::VelocityCommand safety_command{
      command.vx, command.vy, command.wz};
    return obstacle_safety_runtime_->evaluate(
      safety_command,
      obstacle_cloud_adapter_->snapshot(),
      this->now().seconds(),
      steadyNowSeconds());
  }

  // 向质量门取当前判定；checkpoint 表示这次是在起步、控制中还是最终发布前检查。
  LocalizationQualityRuntimeDecision evaluateLocalizationQualityRuntime(
    LocalizationQualityCommandCheckpoint checkpoint)
  {
    return localization_quality_gate_->evaluate(checkpoint);
  }

  // 汇总位姿、质量、障碍和会话输出，交 SafetyCoordinator 判定，并发布安全状态。
  // event 是 optional，只有产生状态变化事件时才另外发布 SafetyEvent。
  unitree_nav_safety::SafetyCoordinatorDecision publishSafetyRuntime(
    std::uint64_t route_id,
    std::uint32_t segment_index,
    const PoseProviderResult & pose_result,
    const LocalizationQualityRuntimeDecision & quality,
    const ObstacleRuntimeDecision & obstacle,
    const NavigationSessionTickOutput & output)
  {
    SafetyRuntimeContext context;
    context.route_id = route_id;
    context.segment_index = segment_index;
    context.pose_ready = pose_result.ready();
    context.pose_message = pose_result.message;
    auto input = makeSafetyCoordinatorInput(context, quality, obstacle, output);
    auto decision = safety_coordinator_.evaluate(input);
    const auto stamp = this->now();
    safety_status_pub_->publish(
      toNavigationSafetyStatusMsg(decision.status, stamp, map_frame_));
    // has_value() 检查 optional 里有没有事件，有事件时才用 * 解包发布。
    if (decision.event.has_value()) {
      safety_event_pub_->publish(toSafetyEventMsg(*decision.event, stamp, map_frame_));
    }
    return decision;
  }

  // 把质量门的故障代码和原因拼接成可查日志的字符串。
  static std::string localizationQualityFailureMessage(
    const LocalizationQualityRuntimeDecision & runtime)
  {
    return runtime.failure_code + ": " +
           localizationQualityReasonCode(runtime.gate_decision.reason);
  }

  // 【订阅回调】收到 /localizer/quality 后更新质量证据缓存。
  // 回调由 ROS 执行器调用；当前函数只更新证据，控制循环之后读取判断。
  void localizationQualityCallback(
    const unitree_navigation_msgs::msg::LocalizationQuality::SharedPtr msg)
  {
    localization_quality_gate_->updateEvidence(*msg);
  }

  // 对未验证的四向 ROI、旋转保护缺失等情况打印限频警告。
  // THROTTLE 表示控制重复日志间隔，例如 5000 对应 5000 毫秒。
  void logObstacleGateLimitations(
    const unitree_nav_safety::DirectionalGateDecision & decision)
  {
    if (decision.unverified_directions != unitree_nav_safety::kDirectionNone) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(),
        *this->get_clock(),
        5000,
        "Task 7A test profile is using unverified translation ROI mask=0x%02x; "
        "bridge-off test only",
        static_cast<unsigned int>(decision.unverified_directions));
    }
    if (decision.rotation_unchecked) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(),
        *this->get_clock(),
        5000,
        "Angular command is not protected by a configured rotation swept ROI; "
        "bridge-off test only");
    }
    if (decision.rotation_unverified) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(),
        *this->get_clock(),
        5000,
        "Task 7B test profile is using unverified rotation swept ROI; "
        "bridge-off test only");
    }
  }

  // 【订阅回调】收到 body 点云后解析各方向障碍点并记录接收时间。
  // frame 错误或 x/y/z 数据布局不能解析时记录原因，后续安全门据此阻断速度。
  void obstacleCloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    obstacle_cloud_adapter_->update(*msg, steadyNowSeconds());
    const auto health = obstacle_cloud_adapter_->snapshot();
    if (!health.frame_valid) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(),
        *this->get_clock(),
        2000,
        "Obstacle cloud '%s' frame '%s' does not match required body frame '%s'",
        obstacle_cloud_topic_.c_str(),
        msg->header.frame_id.c_str(),
        body_frame_.c_str());
    } else if (!health.parse_valid) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(),
        *this->get_clock(),
        2000,
        "Failed to parse x/y/z fields from obstacle cloud '%s'",
        obstacle_cloud_topic_.c_str());
    }
  }

  // 【切图服务】request 带 topology_path，response 返回加载结果和节点/边数。
  // 任务执行期间拒绝切换拓扑，避免同一次任务的点位突然变化。
  void handleSetTopologyFile(
    const std::shared_ptr<unitree_topo_nav::srv::SetTopologyFile::Request> request,
    std::shared_ptr<unitree_topo_nav::srv::SetTopologyFile::Response> response)
  {
    // 加锁检查任务状态，避免另一个线程同时接任务或切换拓扑，退出作用域自动解锁。
    const std::lock_guard<std::mutex> active_goal_lock(active_goal_mutex_);
    if (active_goal_reserved_) {
      publishZeroCmd();
      response->success = false;
      response->message = "cannot switch topology while a navigation goal is active";
      response->node_count = 0;
      response->edge_count = 0;
      return;
    }
    try {
      loadTopology(std::filesystem::path(request->topology_path), true);
      const auto snapshot = topologySnapshot();
      response->success = true;
      response->message = "topology loaded";
      response->node_count = static_cast<uint32_t>(snapshot.nodes.size());
      response->edge_count = static_cast<uint32_t>(snapshot.edges.size());
    } catch (const std::exception & e) {
      response->success = false;
      response->message = e.what();
      response->node_count = 0;
      response->edge_count = 0;
    }
  }

  // 【规划查询服务】输入起点名和目标名，输出节点列表与总权重。
  // 起点为空时从实时位姿选接入边；起点非空时直接在拓扑图中规划。
  void handlePlanPath(
    const std::shared_ptr<unitree_topo_nav::srv::PlanPath::Request> request,
    std::shared_ptr<unitree_topo_nav::srv::PlanPath::Response> response)
  {
    const auto topology = topologySnapshot();
    if (topology.nodes.empty()) {
      response->success = false;
      response->message = "topology has no nodes";
      return;
    }

    std::string start_node = request->start_node;
    TopologyMap planning_topology = topology;
    std::optional<ProjectedStartGraph> projected_start;
    std::optional<PlannedPath> projected_path;
    // 起点为空表示从机器人当前 TF 位姿选接入边，指定起点名则直接在图上规划。
    if (start_node.empty()) {
      std::string tf_error;
      const auto current_pose = lookupCurrentPose(&tf_error);
      if (!current_pose) {
        response->success = false;
        response->message = "cannot lookup current pose: " + tf_error;
        return;
      }
      const auto selected = selectRouteAwareStartPlan(
        topology, *current_pose, request->target_node, max_start_edge_distance_,
        controller_config_.max_vx, controller_config_.max_wz);
      if (!selected.success) {
        response->success = false;
        response->message = selected.message;
        return;
      }
      projected_start = selected.projected_start;
      projected_path = selected.path;
      start_node = projected_start->start_node;
      planning_topology = projected_start->topology;
    }

    // 条件 ? A : B 是三元表达式：有投影路径就用它，否则调用 GraphPlanner。
    const auto planned = projected_path ? *projected_path :
      GraphPlanner(planning_topology).plan(start_node, request->target_node);
    response->success = planned.success;
    response->message = planned.message;
    response->node_names = projected_start ?
      externalPlannedNodes(planned, *projected_start) : planned.node_names;
    response->total_weight = planned.total_weight;
  }

  // 【录点服务】把当前 map->body 位姿保存成命名节点，可选从已有点连一条边。
  // 依次检查名称、位姿、质量、重名和间距，再写文件并重新加载内存拓扑。
  void handleRecordWaypoint(
    const std::shared_ptr<unitree_topo_nav::srv::RecordWaypoint::Request> request,
    std::shared_ptr<unitree_topo_nav::srv::RecordWaypoint::Response> response)
  {
    const auto node_name = trim(request->node_name);
    const auto connect_from = trim(request->connect_from);
    if (node_name.empty()) {
      response->success = false;
      response->message = "node_name is empty";
      response->topology_path = topology_file_;
      return;
    }
    if (topology_file_.empty()) {
      response->success = false;
      response->message = "topology_file is not set";
      response->topology_path = topology_file_;
      return;
    }

    std::string tf_error;
    const auto current_pose = lookupCurrentPose(&tf_error);
    if (!current_pose) {
      response->success = false;
      response->message = "cannot lookup current pose: " + tf_error;
      response->topology_path = topology_file_;
      return;
    }

    if (waypoint_verification_enabled_) {
      const auto verification = verifyWaypointEvidence(*current_pose);
      if (!verification.allowed) {
        response->success = false;
        response->message = waypointVerificationReasonCode(verification.reason) +
          std::string(": ") + verification.message;
        response->topology_path = topology_file_;
        RCLCPP_WARN(
          this->get_logger(),
          "Waypoint verification rejected: %s",
          response->message.c_str());
        return;
      }
    }

    try {
      const std::filesystem::path path(topology_file_);
      auto root = readTopologyJson(path);

      // 引用直接指向 root 内的数组，后面的 push_back 会修改准备保存的 JSON。
      auto & nodes = root["nodes"];
      auto & edges = root["edges"];
      // 把反复使用的重名检查写成 lambda，捕获 [&] 使它可访问局部 nodes 数组。
      const auto node_exists = [&](const std::string & name) {
        return std::any_of(nodes.begin(), nodes.end(), [&](const json & node) {
          return node.value("name", node.value("id", "")) == name;
        });
      };
      if (node_exists(node_name)) {
        response->success = false;
        response->message = "node already exists: " + node_name;
        response->topology_path = topology_file_;
        return;
      }
      if (request->create_edge && !connect_from.empty() && !node_exists(connect_from)) {
        response->success = false;
        response->message = "connect_from node not found: " + connect_from;
        response->topology_path = topology_file_;
        return;
      }

      TopologyMap existing_topology;
      for (const auto & raw_node : nodes) {
        const auto existing_name = raw_node.value("name", raw_node.value("id", ""));
        const auto parsed = nodeFromJson(nodes, existing_name);
        if (parsed) {
          existing_topology.nodes.push_back(*parsed);
        }
      }
      // 检查和已有点的距离，避免在一个位置密集重复录点。
      const auto spacing =
        validateWaypointSpacing(existing_topology, *current_pose, min_waypoint_distance_);
      if (!spacing.valid) {
        response->success = false;
        response->message =
          "waypoint is too close to node '" + spacing.nearest_node + "': " +
          std::to_string(spacing.distance) + "m < " +
          std::to_string(spacing.min_distance) + "m";
        response->topology_path = topology_file_;
        return;
      }

      // 写入当前 map 位姿。lookupBodyPose 当前填 x/y/z/yaw，roll/pitch 保持 Pose2D 的默认值。
      nodes.push_back(json{
        {"name", node_name},
        {"x", current_pose->x},
        {"y", current_pose->y},
        {"z", current_pose->z},
        {"roll", current_pose->roll},
        {"pitch", current_pose->pitch},
        {"yaw", current_pose->yaw},
      });

      if (request->create_edge && !connect_from.empty() && connect_from != node_name) {
        const auto start_node = nodeFromJson(nodes, connect_from);
        if (!start_node) {
          throw std::runtime_error("connect_from node disappeared while recording edge");
        }
        // 三维距离公式：pow(a,2) 是平方，sqrt 是开平方。
        const double length = std::sqrt(
          std::pow(current_pose->x - start_node->pose.x, 2.0) +
          std::pow(current_pose->y - start_node->pose.y, 2.0) +
          std::pow(current_pose->z - start_node->pose.z, 2.0));
        auto edge_name = connect_from + "_to_" + node_name;
        int suffix = 2;
        // 边名冲突时追加 _2、_3；suffix++ 先用当前数字，再加一。
        while (edgeNameExists(edges, edge_name)) {
          edge_name = connect_from + "_to_" + node_name + "_" + std::to_string(suffix++);
        }
        // 新增双向边，权重先设为距离；speed 字段写进文件，当前段控制尚未使用它限速。
        edges.push_back(json{
          {"name", edge_name},
          {"start_node", connect_from},
          {"end_node", node_name},
          {"length", length},
          {"weight", length},
          {"speed", 0.3},
          {"avoid_method", 0},
          {"obstacle_policy", "stop_wait"},
          {"bidirectional", true},
        });
      }

      root["metadata"] = json{
        {"updated_at", this->now().seconds()},
        {"node_count", nodes.size()},
        {"edge_count", edges.size()},
        {"task_count", root["tasks"].size()},
        {"topology_path", topology_file_},
      };
      // 先写磁盘文件，再重新加载校验内存图；任一步异常由下方 catch 报告。
      writeTopologyJson(path, root);
      loadTopology(path, false);

      response->success = true;
      response->message = "waypoint recorded from map->body";
      response->topology_path = topology_file_;
    } catch (const std::exception & e) {
      response->success = false;
      response->message = e.what();
      response->topology_path = topology_file_;
    }
  }

  // 去除字符串首尾空白，例如把 " p2 " 变为 "p2"。
  // 正向/反向迭代器表示从两端找第一个非空白字符，再截取这段字符串。
  static std::string trim(const std::string & value)
  {
    // [] 表示不捕获外部变量；从头和从尾各找第一个非空白字符。
    const auto begin = std::find_if_not(value.begin(), value.end(), [](unsigned char c) {
      return std::isspace(c) != 0;
    });
    const auto end = std::find_if_not(value.rbegin(), value.rend(), [](unsigned char c) {
      return std::isspace(c) != 0;
    }).base();
    if (begin >= end) {
      return "";
    }
    return std::string(begin, end);
  }

  // 用 any_of 遍历 JSON 边数组，只要有一个名字相同就返回 true。
  static bool edgeNameExists(const json & edges, const std::string & name)
  {
    return std::any_of(edges.begin(), edges.end(), [&](const json & edge) {
      return edge.value("name", edge.value("id", "")) == name;
    });
  }

  // 从 JSON 数组找节点并取出位姿，兼容位姿放在 pose 子对象或节点顶层两种写法。
  // 字段缺失时 value(key, default) 提供默认值，找不到节点则返回 nullopt。
  static std::optional<TopologyNode> nodeFromJson(const json & nodes, const std::string & name)
  {
    for (const auto & raw : nodes) {
      if (raw.value("name", raw.value("id", "")) != name) {
        continue;
      }
      TopologyNode node;
      node.name = name;
      const auto pose = raw.contains("pose") && raw["pose"].is_object() ? raw["pose"] : raw;
      node.pose.x = pose.value("x", 0.0);
      node.pose.y = pose.value("y", 0.0);
      node.pose.z = pose.value("z", 0.0);
      node.pose.roll = pose.value("roll", 0.0);
      node.pose.pitch = pose.value("pitch", 0.0);
      node.pose.yaw = pose.value("yaw", 0.0);
      return node;
    }
    return std::nullopt;
  }

  // 路段执行的三种返回值。enum class 是带作用域的枚举，用名字表达结果。
  enum class DriveStatus
  {
    kSucceeded,
    kFailed,
    kCanceled,
  };

  // 【C++ 资源管理】任务结束时自动释放“已有目标占用”的标记。
  // 对象在 executeGoal 栈上创建，任意 return 或异常展开导致它销毁时都会调用析构函数。
  class ActiveGoalLease
  {
public:
    // explicit 禁止从节点指针隐式转换，owner_ 保存所属节点地址。
    explicit ActiveGoalLease(TopoNavNode * owner)
    : owner_(owner)
    {
    }

    // ~类名 是析构函数，局部对象退出作用域自动调用，这种资源管理方式叫 RAII。
    ~ActiveGoalLease()
    {
      if (owner_ != nullptr) {
        owner_->releaseActiveGoal();
      }
    }

    // = delete 禁止复制构造，避免两份对象重复释放同一任务标记。
    ActiveGoalLease(const ActiveGoalLease &) = delete;
    // operator= 是赋值操作，这里同样禁止复制赋值。
    ActiveGoalLease & operator=(const ActiveGoalLease &) = delete;

private:
    TopoNavNode * owner_;
  };

  // 在互斥锁保护下清除任务占用，允许下一次导航请求被接受。
  void releaseActiveGoal()
  {
    const std::lock_guard<std::mutex> lock(active_goal_mutex_);
    active_goal_reserved_ = false;
  }

  // 【Action 接单】检查目标非空且没有其他任务，预留占用后允许执行。
  // 这里检查请求能否接下，目标存在性、定位和可达性在 executeGoal 中继续检查。
  rclcpp_action::GoalResponse handleGoal(
    // 省略形参名表示本函数不使用 UUID，实际目标由后面的 goal 参数提供。
    const rclcpp_action::GoalUUID &,
    std::shared_ptr<const NavigateToNode::Goal> goal)
  {
    if (trim(goal->target_node).empty()) {
      RCLCPP_WARN(this->get_logger(), "Reject empty navigate_to_node goal");
      return rclcpp_action::GoalResponse::REJECT;
    }
    const std::lock_guard<std::mutex> lock(active_goal_mutex_);
    if (active_goal_reserved_) {
      RCLCPP_WARN(this->get_logger(), "Reject overlapping navigate_to_node goal");
      return rclcpp_action::GoalResponse::REJECT;
    }
    active_goal_reserved_ = true;
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  // 【Action 取消】先发零速并接受取消请求。执行线程还会检查 is_canceling 并返回取消结果。
  rclcpp_action::CancelResponse handleCancel(
    const std::shared_ptr<GoalHandleNavigateToNode>)
  {
    publishZeroCmd();
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  // 【Action 开始执行】ROS 接受目标后在这里开启导航工作线程。
  // [this, goal_handle] 按值捕获节点指针和任务句柄；detach 让线程独立运行。
  void handleAccepted(const std::shared_ptr<GoalHandleNavigateToNode> goal_handle)
  {
    // 按值捕获任务句柄保持它存活，this 仍是节点指针；detach 让新线程独立运行。
    // 节点对象的寿命由外部管理，独立线程不会自动为 this 延长寿命。
    std::thread([this, goal_handle]() {executeGoal(goal_handle);}).detach();
  }

  // 起步检查返回的“数据包”。struct 把状态、可选位姿、说明文字放在一起。
  struct InitialSafetyResult
  {
    DriveStatus status{DriveStatus::kFailed};
    std::optional<Pose2D> map_body_pose;
    std::string message;
  };

  // 【执行前检查】持续保持零速，用 TF、Q 和障碍证据推进起步安全会话。
  // 状态正常且位姿有效才返回起始位姿；取消和硬故障会返回对应失败结果。
  InitialSafetyResult waitForInitialSafety(
    const std::shared_ptr<GoalHandleNavigateToNode> goal_handle,
    PoseProvider & pose_provider,
    std::uint64_t route_id,
    const std::string & target_node)
  {
    // Rate 设置期望循环节奏，末尾 sleep 等待剩余周期；处理太慢时实际频率仍会降低。
    rclcpp::Rate rate(std::max(1.0, control_rate_hz_));
    std::unique_ptr<NavigationSession> session;
    // constexpr 是编译期常量；0U 是无符号的零，本工程用路段 0 标记起步检查。
    constexpr std::uint32_t kPreflightSegmentIndex = 0U;

    while (rclcpp::ok()) {
      if (goal_handle->is_canceling()) {
        publishZeroCmd();
        return {DriveStatus::kCanceled, std::nullopt, "navigation canceled"};
      }

      const double steady_now = steadyNowSeconds();
      const auto pose_result = pose_provider.sample(steady_now);
      // 连首份有效 TF 都没有就失败，避免凭空构造可信起始位姿。
      if (!pose_result.ready() && !session) {
        publishZeroCmd();
        return {
          DriveStatus::kFailed, std::nullopt,
          "SAFETY_TF_EVIDENCE_UNAVAILABLE: " + pose_result.message};
      }

      // 首份 TF 有效后才建立安全会话，后面的循环复用会话以累积观察历史。
      if (!session) {
        NavigationSessionContext context;
        context.session_id = allocateSessionId();
        context.segment_index = kPreflightSegmentIndex;
        context.segment_start = pose_result.sample.map_body;
        context.segment_target = pose_result.sample.map_body;
        context.target_tolerance_m = std::max(0.05, goal_xy_tolerance_);
        context.route_recovery_tolerance_m = route_recovery_tolerance_m_;
        session = std::make_unique<NavigationSession>(context, navigation_session_config_);
      }

      const auto quality = evaluateLocalizationQualityRuntime(
        LocalizationQualityCommandCheckpoint::kActionInitialization);
      // {} 先创建零候选，再构造障碍检查命令；起步检查全程发布零速。
      const VelocityCommand probe = obstacleEvidenceCandidate({});
      const auto obstacle = evaluateObstacleRuntime(probe);
      logObstacleGateLimitations(obstacle.gate_decision);
      auto input = makeSessionInput(
        pose_result, quality, obstacle, {}, kPreflightSegmentIndex, steady_now,
        goal_handle->is_canceling());
      // tick 推进状态机一轮，决定正常、继续等待恢复、取消或终止。
      const auto output = session->tick(input);
      const auto safety_decision = publishSafetyRuntime(
        route_id, kPreflightSegmentIndex, pose_result, quality, obstacle, output);
      publishZeroCmd();

      // 会话确认恢复条件后提交核对过的质量 sequence，使 Q 门与安全会话恢复一致。
      if (output.commit_quality_recovery) {
        localization_quality_gate_->completeProtectiveRecovery(
          output.quality_recovery_sequence);
      }
      if (output.directive == SessionActionDirective::kCanceled) {
        return {DriveStatus::kCanceled, std::nullopt, "navigation canceled"};
      }
      if (output.directive == SessionActionDirective::kAborted) {
        std::string message = navigationSessionReasonCode(output.reason);
        if (!pose_result.ready() && !pose_result.message.empty()) {
          message += ": " + pose_result.message;
        } else if (!quality.failure_code.empty()) {
          message += ": " + localizationQualityFailureMessage(quality);
        } else if (!obstacle.failure_code.empty()) {
          message += ": " + obstacle.failure_code;
        }
        return {DriveStatus::kFailed, std::nullopt, message};
      }
      // 协调器锁定故障时结束本段，上层会据此返回 Action 失败。
      if (safety_decision.status.global_state == unitree_nav_safety::SafetyState::kFaultLocked) {
        return {
          DriveStatus::kFailed, std::nullopt,
          safety_decision.status.fault_code.empty() ?
          std::string("SAFETY_FAULT_LOCKED") : safety_decision.status.fault_code};
      }

      publishFeedback(
        goal_handle,
        navigationSessionReasonCode(output.reason),
        "",
        target_node,
        0.0,
        0U);

      // 只有正常、无观察阶段、无异常原因且位姿有效，才向上层返回可以起步。
      if (output.safety_state == unitree_nav_safety::SafetyState::kNormal &&
        output.phase == unitree_nav_safety::StopObservationPhase::kInactive &&
        output.reason == NavigationSessionReason::kNone &&
        pose_result.ready())
      {
        return {
          DriveStatus::kSucceeded,
          toPose2D(pose_result.sample.map_body, pose_result.sample.map_body_z),
          ""};
      }
      rate.sleep();
    }

    return {DriveStatus::kFailed, std::nullopt, "rclcpp shutdown during safety preflight"};
  }

  // 【完整任务主流程】把“去 p2”组织成起步检查、路径规划、接入边和逐段执行。
  // goal_handle 管理这次 Action，可取目标、发反馈、检查取消并设置最终结果。
  void executeGoal(const std::shared_ptr<GoalHandleNavigateToNode> goal_handle)
  {
    // 1. 从 action 取目标名，例如 p2；Goal/Feedback/Result 定义在消息包的 .action 文件。
    // 局部资源管理对象保证 executeGoal 从任意 return 离开时都释放目标占用。
    ActiveGoalLease active_goal_lease(this);
    const auto goal = goal_handle->get_goal();
    auto result = std::make_shared<NavigateToNode::Result>();
    const auto target_node = trim(goal->target_node);
    std::string drive_error_message;

    // 局部 lambda 复用失败收尾逻辑，[&] 借用任务和结果对象，先停车再返回取消/失败。
    auto finish_abort = [&](const std::string & message) {
        publishZeroCmd();
        result->success = false;
        if (goal_handle->is_canceling()) {
          result->message = "navigation canceled";
          goal_handle->canceled(result);
        } else {
          result->message = message;
          goal_handle->abort(result);
        }
      };
    // 成功也先停车，并再核对取消，避免取消已经到达却把任务报成功。
    auto finish_success = [&]() {
        publishZeroCmd();
        if (goal_handle->is_canceling()) {
          result->success = false;
          result->message = "navigation canceled";
          goal_handle->canceled(result);
        } else {
          result->success = true;
          result->message = "topology navigation finished";
          goal_handle->succeed(result);
        }
      };

    const auto topology = topologySnapshot();
    if (topology.nodes.empty()) {
      finish_abort("topology has no nodes");
      return;
    }

    // 2. 从 TF 读取 SLAM+定位结果。PoseProvider 在同一时间取 map->body 和 odom->body，
    //    前者用于地图导航，后者辅助检查运动连续性；waitForInitialSafety 检查起步条件。
    PoseProvider pose_provider(
      tf_buffer_, {map_frame_, odom_frame_, body_frame_}, pose_provider_config_,
      [this]() {return this->now().seconds();});
    const auto route_id = allocateRouteId();
    const auto initial_safety = waitForInitialSafety(
      goal_handle, pose_provider, route_id, target_node);
    if (initial_safety.status == DriveStatus::kCanceled) {
      publishZeroCmd();
      result->success = false;
      result->message = initial_safety.message;
      goal_handle->canceled(result);
      return;
    }
    if (initial_safety.status != DriveStatus::kSucceeded ||
      !initial_safety.map_body_pose)
    {
      finish_abort(initial_safety.message);
      return;
    }
    // 3. 在 topology.json 加载的内存拓扑里查 p2，取得它的 x/y/z 和 yaw。
    const auto requested_target = findNode(topology, target_node);
    if (!requested_target) {
      finish_abort("target node not found: " + target_node);
      return;
    }

    // 4. 从当前位置选择可接入边，规划到 p2 的节点序列；下方逐段调用 driveToNode()。
    const auto selected_start = selectRouteAwareStartPlan(
      topology, *initial_safety.map_body_pose, target_node, max_start_edge_distance_,
      controller_config_.max_vx, controller_config_.max_wz);
    if (!selected_start.success) {
      finish_abort(selected_start.message);
      return;
    }

    // const auto & 借用 selected_start 的子对象，省去复制，且在此处禁止修改。
    const auto & start_edge = selected_start.selected_edge;
    const auto & projected_start = selected_start.projected_start;
    const auto & planned = selected_start.path;
    result->planned_nodes = externalPlannedNodes(planned, projected_start);

    publishFeedback(
      goal_handle, "planned", start_edge.edge_name, target_node, planned.total_weight,
      0);

    const auto projected_start_node = findNode(
      projected_start.topology, projected_start.start_node);
    if (!projected_start_node) {
      finish_abort("projected start node missing from planning topology");
      return;
    }

    // 规划起点可能是边上的临时投影，索引 1 才是后面的第一个目标，先检查长度再读取。
    std::optional<TopologyNode> first_route_target;
    if (planned.node_names.size() > 1U) {
      first_route_target = findNode(projected_start.topology, planned.node_names[1U]);
      if (!first_route_target) {
        finish_abort("planned node missing from topology: " + planned.node_names[1U]);
        return;
      }
    }

    // 把当前机器人位姿组织成临时节点，共用 driveToNode 来执行接入段。
    TopologyNode initial_pose_node;
    initial_pose_node.name = "__navigation_start_pose__";
    initial_pose_node.pose = *initial_safety.map_body_pose;
    const auto edge_projection = makeStartEdgeProjectionNode(
      start_edge, *projected_start_node, first_route_target);

    publishFeedback(
      goal_handle, "joining_nearest_edge", start_edge.edge_name, target_node,
      start_edge.distance, 0);

    // 特殊情况：路线只剩起点/投影节点，直接按最终点规则执行到投影点并收尾。
    if (planned.node_names.size() <= 1U) {
      const auto drive_status = driveToNode(
        goal_handle, pose_provider, route_id, 1U, initial_pose_node, edge_projection,
        std::nullopt, true, drive_error_message);
      if (drive_status == DriveStatus::kSucceeded) {
        finish_success();
        return;
      }
      finishDriveFailure(goal_handle, result, drive_status, drive_error_message);
      return;
    }

    // 先走当前位置到边上投影点，末尾 true 选择接入段的到达判定模式。
    auto drive_status = driveToNode(
      goal_handle, pose_provider, route_id, 1U, initial_pose_node, edge_projection,
      first_route_target, false, drive_error_message, true);
    if (drive_status != DriveStatus::kSucceeded) {
      finishDriveFailure(goal_handle, result, drive_status, drive_error_message);
      return;
    }

    // 沿节点序列逐段 previous -> target 执行；size_t 是容器下标类型，++i 每轮加一。
    for (std::size_t i = 1; i < planned.node_names.size(); ++i) {
      const auto previous = i == 1U ?
        std::optional<TopologyNode>{edge_projection} :
        findNode(projected_start.topology, planned.node_names[i - 1U]);
      const auto target = findNode(projected_start.topology, planned.node_names[i]);
      if (!previous) {
        finish_abort("planned node missing from topology: " + planned.node_names[i - 1U]);
        return;
      }
      if (!target) {
        finish_abort("planned node missing from topology: " + planned.node_names[i]);
        return;
      }

      // 最后一段采用最终点精度；中间段还读取 next_node，决定转弯后的朝向。
      const bool final_goal = (i + 1U) == planned.node_names.size();
      std::optional<TopologyNode> next_node;
      if (!final_goal) {
        next_node = findNode(projected_start.topology, planned.node_names[i + 1U]);
        if (!next_node) {
          finish_abort("planned node missing from topology: " + planned.node_names[i + 1U]);
          return;
        }
      }
      drive_status = driveToNode(
        goal_handle, pose_provider, route_id, static_cast<std::uint32_t>(i + 1U),
        *previous, *target, next_node, final_goal, drive_error_message);
      if (drive_status == DriveStatus::kSucceeded) {
        continue;
      }

      finishDriveFailure(goal_handle, result, drive_status, drive_error_message);
      return;
    }

    // 只有所有段都成功，才把整个 Action 报告成功。
    finish_success();
  }

  // 【单段闭环】执行一条固定起点到目标的路段，通常每秒循环 control_rate_hz_ 次。
  // segment_start/target 为地图位姿，next_node 用于中间点朝向，final_goal 表示本段到最终目标。
  // drive_error_message 用引用把失败原因带回；join_start_projection=true 表示接入段。
  // 本函数依次读定位、判断到点、算候选速度、做安全检查、叠加起步脉冲、再检查并发布。
  DriveStatus driveToNode(
    const std::shared_ptr<GoalHandleNavigateToNode> goal_handle,
    PoseProvider & pose_provider,
    std::uint64_t route_id,
    std::uint32_t segment_index,
    const TopologyNode & segment_start,
    const TopologyNode & target,
    const std::optional<TopologyNode> & next_node,
    bool final_goal,
    std::string & drive_error_message,
    bool join_start_projection = false)
  {
    // 局部控制器按参数算候选速度，实际公式在 segment_controller.cpp。
    SegmentController controller(controller_config_);
    // 当前选取段控制器来源，并校验路段编号和速度数值。
    CommandSourceSelector command_source_selector;
    ObstacleWaitPolicy obstacle_wait_policy(obstacle_max_wait_count_);
    StartBoostController start_boost_controller(
      {start_boost_timeout_sec_, start_boost_confirm_distance_m_},
      {start_yaw_boost_timeout_sec_, start_yaw_boost_confirm_rad_});
    // Rate 设置期望循环节奏，末尾 sleep 等待剩余周期；处理太慢时实际频率仍会降低。
    rclcpp::Rate rate(std::max(1.0, control_rate_hz_));
    // optional 时间点为空表示还没开始计时，reset() 清空，* 解包读取计时起点。
    std::optional<std::chrono::steady_clock::time_point> final_adjust_start;
    std::optional<std::chrono::steady_clock::time_point> start_boost_start;
    bool forward_motion_active = false;
    bool yaw_boost_active = false;
    std::optional<std::chrono::steady_clock::time_point> start_yaw_boost_start;
    std::optional<std::chrono::steady_clock::time_point> obstacle_wait_start;
    Pose2D arrival_pose = target.pose;
    ArrivalConfig segment_arrival_config = arrival_config_;
    const bool precise_arrival = final_goal;
    // 嵌套 ?: 在接入段、中间点、最终点三种模式中选择；用枚举表达模式。
    const auto arrival_mode = join_start_projection ?
      ArrivalMode::kProjectionJoin :
      (precise_arrival ? ArrivalMode::kPreciseWithFallback : ArrivalMode::kCoarse);
    const auto transit_heading = next_node ? headingToNextNode(target, *next_node) : std::nullopt;
    // 中间点使用 coarse 专用超时，最终点使用 fine/relaxed 两阶段规则。
    if (!precise_arrival) {
      segment_arrival_config.final_adjust_timeout_sec = arrival_config_.coarse_adjust_timeout_sec;
    }
    // 中间点朝向下一条边；最终点用 topology.json 记录的目标 yaw。
    if (!final_goal) {
      if (transit_heading) {
        arrival_pose.yaw = *transit_heading;
        if (!join_start_projection) {
          segment_arrival_config.coarse_yaw_tolerance = transit_heading_tolerance_;
        }
      }
    }
    drive_error_message.clear();

    // 把本段起终点等信息交给安全会话，后面每轮 tick 都使用同一段基准。
    NavigationSessionContext session_context;
    session_context.session_id = allocateSessionId();
    session_context.segment_index = segment_index;
    session_context.segment_start = toSafetyPose(segment_start.pose);
    session_context.segment_target = toSafetyPose(target.pose);
    // 这个节点容差供恢复几何检查使用，到点判定仍取 segment_arrival_config 的值。
    session_context.target_tolerance_m =
      std::isfinite(target.xy_tolerance) && target.xy_tolerance > 0.0 ?
      target.xy_tolerance : std::max(0.01, goal_xy_tolerance_);
    session_context.route_recovery_tolerance_m = route_recovery_tolerance_m_;
    NavigationSession navigation_session(session_context, navigation_session_config_);
    publishRouteContext(route_id, segment_index, segment_start, target, next_node, final_goal);

    // 局部 lambda 同时复位平移和转向起步脉冲的时间、位移及标志。
    const auto reset_both_boosts = [&]() {
        start_boost_controller.reset();
        start_boost_start.reset();
        forward_motion_active = false;
        start_boost_controller.resetYawBoost();
        start_yaw_boost_start.reset();
        yaw_boost_active = false;
      };
    // 按值接收本轮候选速度，需要时叠加起步脉冲并返回新速度。
    // 起步进度参考 odom 位移/转角，减少全局定位修正的影响。
    const auto apply_boosts = [&](VelocityCommand command, const Pose2D & odom_body_pose) {
        // 当前实现仅在正向 vx 时进入 boost 分支；零速或倒退会复位两类 boost 并返回。
        if (command.vx <= 0.0) {
          reset_both_boosts();
          return command;
        }
        // 从停止到前进时记录 odom 起点和单调时间，持续前进期间不重复重建。
        if (!forward_motion_active) {
          start_boost_controller.begin(odom_body_pose);
          start_boost_start = std::chrono::steady_clock::now();
          forward_motion_active = true;
        }
        // 时间点相减得到持续时间，duration<double>(...).count() 转成秒。
        const double elapsed_sec = start_boost_start ?
          std::chrono::duration<double>(
          std::chrono::steady_clock::now() -
          *start_boost_start).count() :
          0.0;
        const auto boost_decision = start_boost_controller.update(odom_body_pose, elapsed_sec);
        // 起步有效时覆盖 vx，clamp 限幅到 max_vx；最终发布前还要重新检查安全。
        if (boost_decision == StartBoostDecision::kBoosting) {
          command.vx = std::clamp(
            start_boost_vx_, 0.0, std::fabs(controller_config_.max_vx));
        }
        // 浮点数用小阈值判断近零，避免很小的残差被当成有效转向命令。
        constexpr double kWzEpsilon = 1e-6;
        if (std::fabs(command.wz) <= kWzEpsilon) {
          start_boost_controller.resetYawBoost();
          start_yaw_boost_start.reset();
          yaw_boost_active = false;
        } else {
          if (!yaw_boost_active) {
            start_boost_controller.beginYawBoost(odom_body_pose.yaw);
            start_yaw_boost_start = std::chrono::steady_clock::now();
            yaw_boost_active = true;
          }
          const double yaw_elapsed_sec = start_yaw_boost_start ?
            std::chrono::duration<double>(
            std::chrono::steady_clock::now() -
            *start_yaw_boost_start).count() :
            0.0;
          // 角脉冲也按时间/转角退出；copysign 保留原候选的转向正负号。
          if (start_boost_controller.updateYawBoost(odom_body_pose.yaw, yaw_elapsed_sec) ==
            StartYawBoostDecision::kBoosting)
          {
            command.wz = std::copysign(
              std::clamp(start_boost_wz_, 0.0, controller_config_.max_wz),
              command.wz);
          }
        }
        return command;
      };

    // 状态机要求重置时清除 boost、精调和障碍等待的本地计时，防止沿用旧状态。
    const auto reset_control_timing = [&]() {
        reset_both_boosts();
        final_adjust_start.reset();
        obstacle_wait_start.reset();
      };

    // 把 TF、Q 或障碍的详细原因补到错误信息，供上层 Action 结果使用。
    const auto make_session_error = [&](
      const NavigationSessionTickOutput & output,
      const PoseProviderResult & pose_result,
      const LocalizationQualityRuntimeDecision & quality,
      const ObstacleRuntimeDecision & obstacle) {
        std::string message = navigationSessionReasonCode(output.reason);
        if (!pose_result.ready() && !pose_result.message.empty()) {
          message += ": " + pose_result.message;
        } else if (!quality.failure_code.empty()) {
          message += ": " + localizationQualityFailureMessage(quality);
        } else if (!obstacle.failure_code.empty()) {
          message += ": " + obstacle.failure_code + ": " +
            unitree_nav_safety::directionalGateReasonCode(
            obstacle.gate_decision.reason);
        }
        return message;
      };

    // 零速停障并按实际时间记等待轮数；空 optional 表示继续等待，有值表示失败结束。
    const auto handle_obstacle_wait = [&](double xy_error) -> std::optional<DriveStatus> {
        reset_both_boosts();
        publishZeroCmd();
        publishFeedback(
          goal_handle,
          "blocked_waiting",
          segment_start.name,
          target.name,
          xy_error,
          obstacle_wait_policy.waitCount());
        const auto now = std::chrono::steady_clock::now();
        // 第一次停障先记起点并返回空值，上层保持任务活动，下一轮再检查。
        if (!obstacle_wait_start) {
          obstacle_wait_start = now;
          return std::nullopt;
        }
        if (now - *obstacle_wait_start < std::chrono::duration<double>(obstacle_wait_sec_)) {
          return std::nullopt;
        }
        obstacle_wait_start = now;
        // 等满一轮才增加策略计数，超过上限给出失败。
        const auto decision = obstacle_wait_policy.update(true);
        if (decision != ObstacleDecision::kFailed) {
          return std::nullopt;
        }
        drive_error_message = "obstacle still exists after wait limit";
        publishFeedback(
          goal_handle,
          "blocked_failed",
          segment_start.name,
          target.name,
          xy_error,
          obstacle_wait_policy.waitCount());
        return DriveStatus::kFailed;
      };

    while (rclcpp::ok()) {
      if (goal_handle->is_canceling()) {
        reset_control_timing();
        publishZeroCmd();
        return DriveStatus::kCanceled;
      }

      const double steady_now = steadyNowSeconds();
      // 5. 路段控制每轮读取当前位姿，形成“观测位置 -> 算速度 -> 再观测位置”的闭环。
      const auto pose_result = pose_provider.sample(steady_now);
      // 根据是否正在停障，标记本次质量判断的检查位置。
      const auto checkpoint = obstacle_wait_start ?
        LocalizationQualityCommandCheckpoint::kObstacleWaitLoop :
        LocalizationQualityCommandCheckpoint::kMainControlLoop;
      const auto localization_quality = evaluateLocalizationQualityRuntime(
        checkpoint);
      // 初始无位姿，只有有效样本才填值，使用前先检查 optional。
      std::optional<Pose2D> current_pose;
      std::optional<Pose2D> current_odom_pose;
      if (pose_result.ready()) {
        current_pose = toPose2D(
          pose_result.sample.map_body, pose_result.sample.map_body_z);
        current_odom_pose = toPose2D(pose_result.sample.odom_body, 0.0);
      }

      // XY 用平面距离，yaw 先归一化到 ±pi 附近再取绝对值，避免跨角度边界的误差。
      // 无位姿时填的 0 只是占位，后面的安全检查仍会阻断，不能据此确认到点。
      const double xy_error = current_pose ? distance2d(*current_pose, target.pose) : 0.0;
      const double yaw_error = current_pose ?
        std::fabs(normalizeAngle(arrival_pose.yaw - current_pose->yaw)) : 0.0;
      const auto now = std::chrono::steady_clock::now();
      double final_adjust_elapsed = 0.0;
      if (final_adjust_start) {
        final_adjust_elapsed = std::chrono::duration<double>(now - *final_adjust_start).count();
      }

      // evaluateArrival 选控制分支，具体速度数值由下面的控制器算出。
      ArrivalStatus arrival_status;
      if (current_pose) {
        arrival_status = evaluateArrival(
          segment_arrival_config,
          arrival_mode,
          xy_error,
          yaw_error,
          final_adjust_start.has_value(),
          final_adjust_elapsed);
      }

      // 首次由沿边进入精调时开启计时并重算状态，后续使用同一个精调起点。
      if (
        current_pose &&
        !final_adjust_start &&
        arrival_status.decision != ArrivalDecision::kFollowLine &&
        arrival_status.decision != ArrivalDecision::kSucceeded &&
        arrival_status.decision != ArrivalDecision::kFailed)
      {
        final_adjust_start = now;
        final_adjust_elapsed = 0.0;
        arrival_status = evaluateArrival(
          segment_arrival_config,
          arrival_mode,
          xy_error,
          yaw_error,
          true,
          final_adjust_elapsed);
      }

      // 6. 到点判定决定沿边跟踪、位置精调或朝向精调，控制器据此产生候选 vx/vy/wz。
      VelocityCommand candidate_command;
      if (current_pose && arrival_status.decision == ArrivalDecision::kFollowLine) {
        candidate_command = controller.computeLineCommand(
          *current_pose, segment_start.pose, target.pose);
      } else if (arrival_status.decision == ArrivalDecision::kAdjustPosition) {
        candidate_command = controller.computeFinalPositionCommand(*current_pose, target.pose);
      } else if (current_pose && arrival_status.decision == ArrivalDecision::kAdjustYaw) {
        if (!final_goal && transit_heading) {
          arrival_status.state = "aligning_next_segment";
        }
        candidate_command = controller.computeYawCommand(*current_pose, arrival_pose);
      }

      // 给候选命令带上 route/segment 身份，检查来源和数值是否有效。
      CommandSelectionRequest command_request;
      command_request.route_id = route_id;
      command_request.segment_index = segment_index;
      command_request.fallback_command = candidate_command;
      const auto selected_command = command_source_selector.selectFallback(command_request);
      if (!selected_command.valid) {
        drive_error_message = "SAFETY_COMMAND_INVALID: " + selected_command.reason;
        publishZeroCmd();
        return DriveStatus::kFailed;
      }
      candidate_command = selected_command.command;

      publishRouteContext(route_id, segment_index, segment_start, target, next_node, final_goal);

      // 第一遍安全检查：本轮最新 TF、Q、方向障碍和候选速度送入安全会话。
      auto obstacle_runtime = evaluateObstacleRuntime(
        obstacleEvidenceCandidate(candidate_command));
      logObstacleGateLimitations(obstacle_runtime.gate_decision);
      auto session_input = makeSessionInput(
        pose_result, localization_quality, obstacle_runtime, candidate_command,
        segment_index, steady_now, goal_handle->is_canceling());
      // 会话给出批准速度、停车阶段、取消/终止指令，再交协调器融合并发布安全总状态。
      auto session_output = navigation_session.tick(session_input);
      const auto safety_decision = publishSafetyRuntime(
        route_id, segment_index, pose_result, localization_quality,
        obstacle_runtime, session_output);
      // 安全会话要求重置运动基准时，清空当前本地计时。
      if (session_output.reset_motion_state) {
        reset_control_timing();
      }
      // 提交已经由会话验证的质量序号，使 Q 门进入对应恢复状态。
      if (session_output.commit_quality_recovery) {
        localization_quality_gate_->completeProtectiveRecovery(
          session_output.quality_recovery_sequence);
      }
      // 取消结束本段，先发零速再返回取消状态。
      if (session_output.directive == SessionActionDirective::kCanceled) {
        publishZeroCmd();
        return DriveStatus::kCanceled;
      }
      // 硬故障等终止条件结束本段，详细原因带回上层。
      if (session_output.directive == SessionActionDirective::kAborted) {
        drive_error_message = make_session_error(
          session_output, pose_result, localization_quality, obstacle_runtime);
        publishZeroCmd();
        return DriveStatus::kFailed;
      }
      // 协调器锁定故障时结束本段，上层会据此返回 Action 失败。
      if (safety_decision.status.global_state == unitree_nav_safety::SafetyState::kFaultLocked) {
        drive_error_message = safety_decision.status.fault_code.empty() ?
          "SAFETY_FAULT_LOCKED" : safety_decision.status.fault_code;
        publishZeroCmd();
        return DriveStatus::kFailed;
      }
      // 软停车/恢复观察保留任务，发零速并等待；continue 跳到下一轮 while。
      if (session_output.safety_state != unitree_nav_safety::SafetyState::kNormal ||
        session_output.phase != unitree_nav_safety::StopObservationPhase::kInactive)
      {
        // obstacle wait clock persists across safety stops
        publishZeroCmd();
        publishFeedback(
          goal_handle,
          navigationSessionReasonCode(session_output.reason),
          segment_start.name,
          target.name,
          xy_error,
          obstacle_wait_policy.waitCount());
        rate.sleep();
        continue;
      }

      // 当前方向受阻时执行零速等待，sleep 后 continue 下一轮采样。
      if (obstacle_runtime.action == ObstacleGateAction::kWaitForObstacle) {
        const auto wait_status = handle_obstacle_wait(xy_error);
        if (wait_status) {
          return *wait_status;
        }
        rate.sleep();
        continue;
      }

      // 前面的安全检查也通过才确认到点，发进度和零速，再返回本段成功。
      if (arrival_status.decision == ArrivalDecision::kSucceeded) {
        reset_control_timing();
        publishFeedback(
          goal_handle,
          arrival_status.state,
          target.name,
          target.name,
          0.0,
          obstacle_wait_policy.waitCount());
        publishZeroCmd();
        return DriveStatus::kSucceeded;
      }
      // 到点精调超时且未达标，保存残余误差并返回失败。
      if (arrival_status.decision == ArrivalDecision::kFailed) {
        reset_control_timing();
        drive_error_message = makeArrivalFailureMessage(target, precise_arrival, xy_error, yaw_error);
        publishFeedback(
          goal_handle,
          arrival_status.state,
          segment_start.name,
          target.name,
          xy_error,
          obstacle_wait_policy.waitCount());
        publishZeroCmd();
        return DriveStatus::kFailed;
      }

      // 叠加起步脉冲可能改变速度，接下来要对修改后的候选再做检查。
      if (current_odom_pose) {
        candidate_command = apply_boosts(candidate_command, *current_odom_pose);
      }
      // 第二遍安全检查：刷新 TF/Q/点云，对 boost 后候选再次 tick，缩小检查到发布的证据空窗。
      const double final_steady_now = steadyNowSeconds();
      const auto final_pose_result = pose_provider.sample(final_steady_now);
      const auto final_quality = evaluateLocalizationQualityRuntime(
        LocalizationQualityCommandCheckpoint::kFinalCommandPublish);
      auto final_obstacle = evaluateObstacleRuntime(
        obstacleEvidenceCandidate(candidate_command));
      logObstacleGateLimitations(final_obstacle.gate_decision);
      auto final_input = makeSessionInput(
        final_pose_result, final_quality, final_obstacle, candidate_command,
        segment_index, final_steady_now, goal_handle->is_canceling());
      session_output = navigation_session.tick(final_input);
      const auto final_safety_decision = publishSafetyRuntime(
        route_id, segment_index, final_pose_result, final_quality,
        final_obstacle, session_output);
      // 安全会话要求重置运动基准时，清空当前本地计时。
      if (session_output.reset_motion_state) {
        reset_control_timing();
      }
      // 提交已经由会话验证的质量序号，使 Q 门进入对应恢复状态。
      if (session_output.commit_quality_recovery) {
        localization_quality_gate_->completeProtectiveRecovery(
          session_output.quality_recovery_sequence);
      }
      // 取消结束本段，先发零速再返回取消状态。
      if (session_output.directive == SessionActionDirective::kCanceled) {
        publishZeroCmd();
        return DriveStatus::kCanceled;
      }
      // 硬故障等终止条件结束本段，详细原因带回上层。
      if (session_output.directive == SessionActionDirective::kAborted) {
        drive_error_message = make_session_error(
          session_output, final_pose_result, final_quality, final_obstacle);
        publishZeroCmd();
        return DriveStatus::kFailed;
      }
      // 最终检查产生硬故障就停车，先前算出的速度也不再发布。
      if (final_safety_decision.status.global_state == unitree_nav_safety::SafetyState::kFaultLocked) {
        drive_error_message = final_safety_decision.status.fault_code.empty() ?
          "SAFETY_FAULT_LOCKED" : final_safety_decision.status.fault_code;
        publishZeroCmd();
        return DriveStatus::kFailed;
      }
      // 软停车/恢复观察保留任务，发零速并等待；continue 跳到下一轮 while。
      if (session_output.safety_state != unitree_nav_safety::SafetyState::kNormal ||
        session_output.phase != unitree_nav_safety::StopObservationPhase::kInactive)
      {
        // obstacle wait clock persists across safety stops
        publishZeroCmd();
        publishFeedback(
          goal_handle,
          navigationSessionReasonCode(session_output.reason),
          segment_start.name,
          target.name,
          xy_error,
          obstacle_wait_policy.waitCount());
        rate.sleep();
        continue;
      }
      // 最终点云检查受阻，同样执行零速停障等待。
      if (final_obstacle.action == ObstacleGateAction::kWaitForObstacle) {
        const auto wait_status = handle_obstacle_wait(xy_error);
        if (wait_status) {
          return *wait_status;
        }
        rate.sleep();
        continue;
      }
      // 两遍检查通过后清除本次等待起点，并告知等待策略障碍已解除。
      obstacle_wait_start.reset();
      obstacle_wait_policy.update(false);
      if (goal_handle->is_canceling()) {
        reset_control_timing();
        publishZeroCmd();
        return DriveStatus::kCanceled;
      }
      // 7. 通过本节点定位/TF/障碍检查后的速度发往 /cmd_vel_nav，再由独立监督器门控。
      publishTwist(
        {session_output.command.vx,
          session_output.command.vy,
          session_output.command.wz});
      publishFeedback(
        goal_handle,
        arrival_status.state,
        segment_start.name,
        target.name,
        xy_error,
        obstacle_wait_policy.waitCount());
      // 本轮等待到下个控制周期；ROS 上下文关闭则退出 while 并报告失败。
      rate.sleep();
    }

    drive_error_message = "rclcpp shutdown during navigation";
    return DriveStatus::kFailed;
  }

  // 把路段失败统一转为 Action 的 canceled 或 abort 结果，并先发布零速。
  void finishDriveFailure(
    const std::shared_ptr<GoalHandleNavigateToNode> goal_handle,
    const std::shared_ptr<NavigateToNode::Result> result,
    DriveStatus drive_status,
    const std::string & drive_error_message)
  {
    publishZeroCmd();
    if (drive_status == DriveStatus::kCanceled || goal_handle->is_canceling()) {
      result->success = false;
      result->message = "navigation canceled";
      goal_handle->canceled(result);
    } else {
      result->success = false;
      result->message = drive_error_message;
      goal_handle->abort(result);
    }
  }

  // 把未到点时的残余位置/角度误差和容差拼成错误信息，便于判断差多少。
  // ostringstream 支持连续用 << 追加数字和文字，最后用 str() 取出字符串。
  std::string makeArrivalFailureMessage(
    const TopologyNode & target,
    bool final_goal,
    double xy_error,
    double yaw_error) const
  {
    std::ostringstream stream;
    // << 把文字、节点名和误差依次写入字符串流，str() 再取出整条错误。
    stream << "failed to reach node '" << target.name << "': xy_error=" << xy_error
           << "m, yaw_error=" << yaw_error << "rad";
    if (final_goal) {
      stream << ", precise_xy_tolerance=" << arrival_config_.precise_xy_tolerance
             << "m, precise_yaw_tolerance=" << arrival_config_.precise_yaw_tolerance
             << "rad";
    }
    stream << ", coarse_xy_tolerance=" << arrival_config_.coarse_xy_tolerance
           << "m, coarse_yaw_tolerance=" << arrival_config_.coarse_yaw_tolerance
           << "rad";
    if (
      arrival_config_.final_relaxed_xy_tolerance >= 0.0 &&
      arrival_config_.final_relaxed_yaw_tolerance >= 0.0)
    {
      stream << ", final_relaxed_xy_tolerance=" << arrival_config_.final_relaxed_xy_tolerance
             << "m, final_relaxed_yaw_tolerance="
             << arrival_config_.final_relaxed_yaw_tolerance << "rad";
    }
    return stream.str();
  }

  // 为当前 Action 创建进度消息，交给 goal_handle 发送。
  // Feedback 的 current_node/target_node 在行进时描述当前路段，distance_remaining 为本段 XY 距离；
  // 调用者也会在 planned 阶段传路径代价，读日志时应结合 state 理解字段。
  void publishFeedback(
    const std::shared_ptr<GoalHandleNavigateToNode> goal_handle,
    const std::string & state,
    const std::string & current_node,
    const std::string & target_node,
    double distance_remaining,
    uint32_t obstacle_wait_count)
  {
    // make_shared 创建共享消息对象，填完 -> 成员后通过任务句柄发送。
    auto feedback = std::make_shared<NavigateToNode::Feedback>();
    feedback->state = state;
    feedback->current_node = current_node;
    feedback->target_node = target_node;
    // static_cast<float> 把 double 转为接口的 float32，max 确保反馈值非负。
    feedback->distance_remaining = static_cast<float>(std::max(0.0, distance_remaining));
    feedback->obstacle_wait_count = obstacle_wait_count;
    goal_handle->publish_feedback(feedback);
  }

  // 【成员变量】这些数据随整个节点存在；与函数内部临时变量的寿命不同。
  // 花括号中的数字是类内默认值，构造函数随后会读取参数覆盖它们。
  // mutable 允许 const 成员函数也给锁加锁；保护内存拓扑。
  mutable std::mutex topology_mutex_;
  // 拓扑文件解析和校验器。
  TopologyStore topology_store_;
  // 当前加载的节点与边。
  TopologyMap topology_;
  // unordered_map 为按节点名字索引的哈希表。
  std::unordered_map<std::string, TopologyNode> nodes_by_name_;
  // 拓扑文件路径。
  std::string topology_file_;
  // 候选速度话题，默认 /cmd_vel_nav。
  std::string cmd_vel_topic_;
  // 型号标记，运动 API 的具体选择由速度桥完成。
  std::string robot_model_;
  // 当前模式名称，支持 forward_only。
  std::string drive_mode_;
  // 机器人机体坐标系名。
  std::string body_frame_;
  // 目标点和全局定位使用的地图坐标系。
  std::string map_frame_;
  // 局部连续里程计坐标系。
  std::string odom_frame_;
  // 行进中的 TF 跳变、速率和窗口阈值。
  TfJumpGuardConfig tf_jump_guard_config_;
  // TF 查询超时、时效和时间容差。
  PoseProviderConfig pose_provider_config_;
  // 正常运行与停车恢复的安全配置。
  NavigationSessionConfig navigation_session_config_;
  // 对外发布的路段上下文配置。
  RouteContextBuilderConfig route_context_builder_config_;
  // 恢复时允许偏离原路段的距离。
  double route_recovery_tolerance_m_{1.0};
  // 期望控制循环频率，单位 Hz。
  double control_rate_hz_{20.0};
  // 兼容位置容差，部分会话还使用它作几何输入。
  double goal_xy_tolerance_{0.2};
  // 兼容角度容差，作默认值回退。
  double goal_yaw_tolerance_{0.15};
  // 接入段、中间点和最终点的到点判定配置。
  ArrivalConfig arrival_config_;
  // 中间点朝向下一段的容差。
  double transit_heading_tolerance_{0.15};
  // 起步允许接入的最大三维距离。
  double max_start_edge_distance_{1.0};
  // 新录点与旧点的最小间距。
  double min_waypoint_distance_{1.0};
  // 录点前是否检查定位证据。
  bool waypoint_verification_enabled_{true};
  // 录点检查阈值。
  WaypointVerificationConfig waypoint_verification_config_;
  // 录点证据检查对象。
  WaypointVerification waypoint_verification_;
  // 速度上下限和控制增益集合。
  SegmentControllerConfig controller_config_;
  // 正向起步脉冲线速度。
  double start_boost_vx_{0.36};
  // 正向脉冲最长时间。
  double start_boost_timeout_sec_{1.0};
  // 正向脉冲达到该位移可提前结束。
  double start_boost_confirm_distance_m_{0.05};
  // 起转脉冲角速度。
  double start_boost_wz_{0.75};
  // 起转脉冲最长时间。
  double start_yaw_boost_timeout_sec_{1.0};
  // 起转脉冲确认转角。
  double start_yaw_boost_confirm_rad_{1.047};

  // 定位质量消息输入话题。
  std::string localization_quality_topic_;
  // 独占指针保存 Q 门对象，维护质量证据和恢复状态。
  std::unique_ptr<LocalizationQualityCommandGate> localization_quality_gate_;

  // body 去畸变点云输入话题。
  std::string obstacle_cloud_topic_;
  // 前后左右平移检测框。
  unitree_nav_safety::DirectionalObstacleRoiConfig obstacle_roi_config_;
  // 旋转扫掠空间配置。
  unitree_nav_safety::RotationSweptRoiConfig obstacle_rotation_roi_config_;
  // 点数、有效期、覆盖验证等障碍门参数。
  unitree_nav_safety::DirectionalCommandGateConfig obstacle_gate_config_;
  // 一轮停障等待时间。
  double obstacle_wait_sec_{5.0};
  // 最大等待轮数，unsigned int 为无符号整数类型。
  unsigned int obstacle_max_wait_count_{6};
  // 解析 ROS 点云并缓存障碍点数和有效性。
  std::unique_ptr<ObstacleCloudAdapter> obstacle_cloud_adapter_;
  // 按运动方向评估点云证据并决定放行/等待/故障。
  std::unique_ptr<ObstacleSafetyRuntime> obstacle_safety_runtime_;
  // 融合安全证据与锁存故障的协调器。
  unitree_nav_safety::SafetyCoordinator safety_coordinator_;

  // 保护目标占用和编号，避免多线程竞争。
  mutable std::mutex active_goal_mutex_;
  // 是否已有目标接单，true 时拒绝重叠任务。
  bool active_goal_reserved_{false};
  // 下一安全会话编号，64 位无符号整数。
  std::uint64_t next_session_id_{1U};
  // 下一完整任务编号，从非零值开始。
  std::uint64_t next_route_id_{1U};

  // Twist 发布者共享指针，发布候选速度。
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  // 发布任务/路段上下文。
  rclcpp::Publisher<unitree_navigation_msgs::msg::RouteContext>::SharedPtr route_context_pub_;
  // 发布安全总状态。
  rclcpp::Publisher<unitree_navigation_msgs::msg::NavigationSafetyStatus>::SharedPtr
    safety_status_pub_;
  // 发布安全事件。
  rclcpp::Publisher<unitree_navigation_msgs::msg::SafetyEvent>::SharedPtr safety_event_pub_;
  // 保留质量订阅对象，维持消息回调。
  rclcpp::Subscription<unitree_navigation_msgs::msg::LocalizationQuality>::SharedPtr
    localization_quality_sub_;
  // 保留点云订阅对象。
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr obstacle_sub_;
  // 保留拓扑切换服务。
  rclcpp::Service<unitree_topo_nav::srv::SetTopologyFile>::SharedPtr set_topology_service_;
  // 保留路径查询服务。
  rclcpp::Service<unitree_topo_nav::srv::PlanPath>::SharedPtr plan_path_service_;
  // 保留录点服务。
  rclcpp::Service<unitree_topo_nav::srv::RecordWaypoint>::SharedPtr record_waypoint_service_;
  // 保留 Action 服务端及接单/取消/执行回调。
  rclcpp_action::Server<NavigateToNode>::SharedPtr navigate_action_server_;
  // 保存收到的 TF 历史。
  tf2_ros::Buffer tf_buffer_;
  // 监听 TF，并交给 Buffer 缓存。
  tf2_ros::TransformListener tf_listener_;
};

}  // namespace unitree_topo_nav

// 【程序入口】操作系统从 main 开始执行。argc/argv 保存命令行参数。
// init 初始化 ROS，make_shared 创建节点对象并执行构造函数，spin 等待并派发回调。
// 导航任务由 Action 接单后启动的线程执行，shutdown 释放 ROS 上下文，return 0 表示正常退出。
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<unitree_topo_nav::TopoNavNode>());
  rclcpp::shutdown();
  return 0;
}
