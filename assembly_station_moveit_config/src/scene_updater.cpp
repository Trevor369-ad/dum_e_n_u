#include <rclcpp/rclcpp.hpp>
#include <moveit_msgs/msg/collision_object.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <geometry_msgs/msg/pose.hpp>

#include <string>
#include <sstream>
#include <vector>
#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>
#include <fcntl.h>

class SceneUpdater : public rclcpp::Node
{
public:
    SceneUpdater() : Node("scene_updater")
    {
        // 1. Declare Parameters
        this->declare_parameter<int>("udp_port", 5005);
        this->declare_parameter<std::string>("base_frame", "dum_e_base_link");
        
        this->declare_parameter<std::string>("obj1_name", "object1");
        this->declare_parameter<std::vector<double>>("obj1_dimensions", {0.05, 0.05, 0.05});
        
        this->declare_parameter<std::string>("obj2_name", "object2");
        this->declare_parameter<std::vector<double>>("obj2_dimensions", {0.05, 0.05, 0.05});

        // 2. Fetch Initial Parameters
        udp_port_ = this->get_parameter("udp_port").as_int();
        base_frame_ = this->get_parameter("base_frame").as_string();

        publisher_ = this->create_publisher<moveit_msgs::msg::CollisionObject>("/collision_object", 10);

        // 3. Setup Non-Blocking UDP Socket
        sockfd_ = socket(AF_INET, SOCK_DGRAM, 0);
        fcntl(sockfd_, F_SETFL, O_NONBLOCK); 
        
        sockaddr_in servaddr{};
        servaddr.sin_family = AF_INET;
        servaddr.sin_addr.s_addr = INADDR_ANY;
        servaddr.sin_port = htons(udp_port_);
        bind(sockfd_, (const struct sockaddr *)&servaddr, sizeof(servaddr));

        RCLCPP_INFO(this->get_logger(), "Scene Updater listening on UDP port %d (No-JSON)", udp_port_);

        // 4. Timer loop (10Hz)
        timer_ = this->create_wall_timer(std::chrono::milliseconds(100), std::bind(&SceneUpdater::poll_udp, this));
    }

    ~SceneUpdater() {
        close(sockfd_);
    }

private:
    
    void poll_udp()
    {
        char buffer[1024];
        struct sockaddr_in cliaddr;
        socklen_t len = sizeof(cliaddr);
        
        std::string latest_data = "";

        // DRAIN THE BUFFER: Read continuously until the OS buffer is empty
        while (true) {
            int n = recvfrom(sockfd_, (char *)buffer, sizeof(buffer) - 1, MSG_DONTWAIT, (struct sockaddr *)&cliaddr, &len);
            if (n > 0) {
                buffer[n] = '\0';
                latest_data = std::string(buffer);
            } else {
                break; // EWOULDBLOCK / EAGAIN (Buffer is empty)
            }
        }
        
        // ONLY process if we received something in this 100ms tick
        if (!latest_data.empty()) {
            RCLCPP_INFO(this->get_logger(), "UDP Rx: %s", latest_data.c_str());
            
            std::stringstream ss(latest_data);
            std::string item;
            
            while (std::getline(ss, item, '|')) {
                size_t colon_idx = item.find(':');
                if (colon_idx != std::string::npos) {
                    std::string obj_id = item.substr(0, colon_idx);
                    std::string coords_str = item.substr(colon_idx + 1);
                    
                    std::stringstream ss_coords(coords_str);
                    std::string val;
                    std::vector<double> coords;
                    
                    try {
                        while (std::getline(ss_coords, val, ',')) coords.push_back(std::stod(val));
                    } catch (...) { continue; }
                    
                    if (coords.size() == 3) {
                        if (obj_id == "obj1") {
                            spawn_object(this->get_parameter("obj1_name").as_string(), coords, this->get_parameter("obj1_dimensions").as_double_array());
                        } else if (obj_id == "obj2") {
                            spawn_object(this->get_parameter("obj2_name").as_string(), coords, this->get_parameter("obj2_dimensions").as_double_array());
                        }
                    }
                }
            }
        }
    }

    void spawn_object(const std::string& obj_id, const std::vector<double>& coords, const std::vector<double>& dimensions)
    {
        moveit_msgs::msg::CollisionObject obj;
        obj.id = obj_id;
        obj.header.frame_id = base_frame_;
        obj.operation = moveit_msgs::msg::CollisionObject::ADD;

        shape_msgs::msg::SolidPrimitive box;
        box.type = shape_msgs::msg::SolidPrimitive::BOX;
        box.dimensions = { dimensions[0], dimensions[1], dimensions[2] };

        geometry_msgs::msg::Pose pose;
        pose.position.x = coords[0];
        pose.position.y = coords[1];
        pose.position.z = coords[2];
        pose.orientation.w = 1.0;

        obj.primitives.push_back(box);
        obj.primitive_poses.push_back(pose);

        publisher_->publish(obj);
    }

    int sockfd_;
    int udp_port_;
    std::string base_frame_;
    rclcpp::Publisher<moveit_msgs::msg::CollisionObject>::SharedPtr publisher_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SceneUpdater>());
    rclcpp::shutdown();
    return 0;
}