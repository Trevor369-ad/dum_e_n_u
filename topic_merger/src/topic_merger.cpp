#include <algorithm>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp/generic_publisher.hpp"
#include "rclcpp/generic_subscription.hpp"
#include "rclcpp/serialized_message.hpp"

class TopicMerger : public rclcpp::Node
{
public:
  TopicMerger() : Node("topic_merger")
  {
    topic_a_ = declare_parameter<std::string>("topic_a", "/joint_cmd_a");
    topic_b_ = declare_parameter<std::string>("topic_b", "/joint_cmd_b");
    output_topic_ = declare_parameter<std::string>("output_topic", "/joint_cmd_merged");
    msg_type_ = declare_parameter<std::string>("msg_type", "sensor_msgs/msg/JointState");
    const int depth = declare_parameter<int>("queue_depth", 10);
    // "best_effort" or "reliable". Best-effort input matches either kind of publisher.
    const std::string in_rel = declare_parameter<std::string>("input_reliability", "best_effort");
    const std::string out_rel = declare_parameter<std::string>("output_reliability", "reliable");

    const auto in_qos = make_qos(depth, in_rel);
    const auto out_qos = make_qos(depth, out_rel);

    pub_ = create_generic_publisher(output_topic_, msg_type_, out_qos);

    sub_a_ = create_generic_subscription(
      topic_a_, msg_type_, in_qos,
      [this](std::shared_ptr<rclcpp::SerializedMessage> msg) { forward(msg, topic_a_); });

    sub_b_ = create_generic_subscription(
      topic_b_, msg_type_, in_qos,
      [this](std::shared_ptr<rclcpp::SerializedMessage> msg) { forward(msg, topic_b_); });

    RCLCPP_INFO(get_logger(), "Merging [%s] + [%s] -> [%s] (type: %s, in: %s, out: %s)",
      topic_a_.c_str(), topic_b_.c_str(), output_topic_.c_str(), msg_type_.c_str(),
      in_rel.c_str(), out_rel.c_str());
  }

private:
  static rclcpp::QoS make_qos(int depth, std::string reliability)
  {
    std::transform(reliability.begin(), reliability.end(), reliability.begin(), ::tolower);
    rclcpp::QoS qos(rclcpp::KeepLast(static_cast<size_t>(std::max(depth, 1))));
    if (reliability == "best_effort") {
      qos.best_effort();
    } else {
      qos.reliable();
    }
    return qos;
  }

  void forward(const std::shared_ptr<rclcpp::SerializedMessage> & msg, const std::string & src)
  {
    RCLCPP_DEBUG(get_logger(), "Got message from %s", src.c_str());
    pub_->publish(*msg);
  }

  std::string topic_a_, topic_b_, output_topic_, msg_type_;
  std::shared_ptr<rclcpp::GenericPublisher> pub_;
  std::shared_ptr<rclcpp::GenericSubscription> sub_a_, sub_b_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TopicMerger>());
  rclcpp::shutdown();
  return 0;
}