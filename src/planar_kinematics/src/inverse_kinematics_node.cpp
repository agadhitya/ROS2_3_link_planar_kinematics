#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "planar_kinematics/planar.hpp"

class InverseKinematicsNode : public rclcpp::Node {
public:
    InverseKinematicsNode() 
    : Node("inverse_kinematics_node"), robot(0.3, 0.3, 0.1) {
        subscription_ = this->create_subscription<std_msgs::msg::Float64MultiArray>(
            "ee_pose", 10,
            std::bind(&InverseKinematicsNode::pose_callback, this, std::placeholders::_1));
    }

private:
    void pose_callback(const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
        if (msg->data.size() < 3) {
            RCLCPP_WARN(this->get_logger(), "Received pose message with insufficient data");
            return;
        }

        Pose2D target;
        target.x   = msg->data[0];
        target.y   = msg->data[1];
        target.phi = msg->data[2];

        std::vector<Planar3Link::JointAngles> sols;

        bool success = robot.inverseKinAnalytic(target, sols);

    if (success && !sols.empty()) {
        Planar3Link::JointAngles solution = sols.front();

        RCLCPP_INFO(this->get_logger(),
            "IK solution found: θ1=%.3f θ2=%.3f θ3=%.3f",
            solution[0], solution[1], solution[2]);
    } else {
        RCLCPP_WARN(this->get_logger(),
            "IK did not converge for target (x=%.2f, y=%.2f, phi=%.2f)",
            target.x, target.y, target.phi);
    }
        }

    rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr subscription_;
    Planar3Link robot;
};

int main(int argc, char *argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<InverseKinematicsNode>());
    rclcpp::shutdown();
    return 0;
}
