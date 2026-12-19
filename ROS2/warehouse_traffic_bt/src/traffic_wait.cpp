// Chờ giao thông cho người mới đọc code
// 1. Đọc trạng thái RUN/SLOW/WAIT của đúng robot.
// 2. WAIT: halt cây con để FollowPath được hủy và controller ngừng đếm tiến triển.
// 3. Trả RUNNING giữ NavigateToPose đang hoạt động. RUN/SLOW tick cây con lại.
// Mọi lệnh vận tốc vẫn chịu traffic_gate và Collision Monitor.
#include <chrono>
#include <cmath>
#include <string>
#include <behaviortree_cpp_v3/bt_factory.h>
#include <behaviortree_cpp_v3/decorator_node.h>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

using namespace std::chrono_literals;

class TrafficWait : public BT::DecoratorNode
{
public:
  TrafficWait(const std::string & name, const BT::NodeConfiguration & config)
  : BT::DecoratorNode(name, config)
  {
    auto parent = config.blackboard->get<rclcpp::Node::SharedPtr>("node");
    // Node riêng tránh spin callback của navigator từ bên trong tick BT.
    node_ = std::make_shared<rclcpp::Node>("traffic_wait_listener", parent->get_namespace(),
      rclcpp::NodeOptions().use_global_arguments(false));
    executor_.add_node(node_);
    ack_ = node_->create_publisher<std_msgs::msg::String>("traffic_wait_state", 1);
    sub_ = node_->create_subscription<std_msgs::msg::String>("traffic_motion", 1,
      [this](std_msgs::msg::String::ConstSharedPtr msg) {
        try {
          auto row = nlohmann::json::parse(msg->data);
          const auto mode = row.at("state").get<std::string>();
          if (mode != "RUN" && mode != "SLOW" && mode != "WAIT") {return;}
          if (!row.at("goal").is_array() || row.at("goal").size() != 2) {return;}
          mode_ = mode;
          token_ = row.at("token").get<std::string>();
          x_ = row["goal"][0].get<double>();
          y_ = row["goal"][1].get<double>();
          received_ = std::chrono::steady_clock::now();
        } catch (const nlohmann::json::exception &) {
          mode_ = "WAIT";
        }
      });
  }

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<geometry_msgs::msg::PoseStamped>("goal")};
  }

  BT::NodeStatus tick() override
  {
    executor_.spin_some();
    auto goal = getInput<geometry_msgs::msg::PoseStamped>("goal");
    const bool fresh = std::chrono::steady_clock::now()-received_ <= 350ms;
    const bool same_goal = goal && std::hypot(goal.value().pose.position.x-x_,
      goal.value().pose.position.y-y_) < 0.01;
    if (!fresh || !same_goal || mode_ == "WAIT") {
      // haltChild chờ thủ tục hủy action của node BT Nav2 trước khi báo held.
      haltChild();
      const auto now = std::chrono::steady_clock::now();
      // Chỉ ACK ngay khi đổi lượt chờ, rồi nhắc lại 4 Hz. Tránh phát JSON
      // ở mọi tick BT 100 Hz trong suốt thời gian xe đứng nhường.
      if (token_ != ack_token_ || now-ack_at_ >= 250ms) {
        std_msgs::msg::String msg;
        msg.data = nlohmann::json{{"token", token_}, {"held", true}}.dump();
        ack_->publish(msg);
        ack_token_ = token_;
        ack_at_ = now;
      }
      return BT::NodeStatus::RUNNING;
    }
    const auto result = child_node_->executeTick();
    if (result != BT::NodeStatus::RUNNING) {resetChild();}
    return result;
  }

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr ack_;
  std::string mode_{"WAIT"}, token_, ack_token_;
  double x_{0.}, y_{0.};
  std::chrono::steady_clock::time_point received_{}, ack_at_{};
};

BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<TrafficWait>("TrafficWait");
}
