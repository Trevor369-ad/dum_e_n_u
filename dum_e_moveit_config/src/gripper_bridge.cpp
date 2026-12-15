#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <string>
#include <vector>
#include <algorithm>
#include <cmath>

class GripperBridge : public rclcpp::Node
{
public:
  GripperBridge() : Node("gripper_bridge"), last_pos_(-1000.0f)
  {
    // --- CONFIGURATION ---
    // Change the default here if your URDF uses a different name!
    this->declare_parameter<std::string>("gripper_joint_name", "DUM-E_link1_DUM-E_finger1_link_joint");
    joint_name_ = this->get_parameter("gripper_joint_name").as_string();

    std::string cmd_topic = "/dum_e/gripper_cmd";

    // --- PUBLISHERS & SUBSCRIBERS ---
    publisher_ = this->create_publisher<std_msgs::msg::Float32MultiArray>(cmd_topic, 10);
    
    subscriber_ = this->create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", 10,
      std::bind(&GripperBridge::joint_state_callback, this, std::placeholders::_1)
    );

    RCLCPP_INFO(this->get_logger(), "ESP32 Gripper Bridge Started (C++).");
    RCLCPP_INFO(this->get_logger(), "Listening for '%s' -> Forwarding to %s", joint_name_.c_str(), cmd_topic.c_str());
  }

private:
  void joint_state_callback(const sensor_msgs::msg::JointState::SharedPtr msg)
  {
    // Look for the gripper joint in the incoming /joint_states array
    auto it = std::find(msg->name.begin(), msg->name.end(), joint_name_);
    
    if (it != msg->name.end())
    {
      // Get the index of the found joint
      int index = std::distance(msg->name.begin(), it);

      // Safety check: ensure position array is populated
      if (index < (int)msg->position.size())
      {
        float current_pos = static_cast<float>(msg->position[index]);

        // IMPORTANT WIFI OPTIMIZATION: 
        // Only send a message over UDP WiFi if the position has actually changed.
        if (std::abs(current_pos - last_pos_) > 0.0001f)
        {
          std_msgs::msg::Float32MultiArray out_msg;
          out_msg.data.push_back(current_pos); // Push the single float into the array
          
          publisher_->publish(out_msg);
          last_pos_ = current_pos;
        }
      }
    }
  }

  std::string joint_name_;
  float last_pos_;
  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr publisher_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr subscriber_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<GripperBridge>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}