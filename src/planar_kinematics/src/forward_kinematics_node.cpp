#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "planar_kinematics/planar.hpp"


class ForwardKinematicsNode : public rclcpp::Node {
public:
    ForwardKinematicsNode() : Node("forward_kinematics_node"), robot_(0.3, 0.3, 0.1) {
        publisher_ = this->create_publisher<std_msgs::msg::Float64MultiArray>("ee_pose", 10);

        this->declare_parameter<double>("theta1", 0.0);
        this->declare_parameter<double>("theta2", 0.0);
        this->declare_parameter<double>("theta3", 0.0);

        timer_ = this->create_wall_timer(std::chrono::seconds(1),
            std::bind(&ForwardKinematicsNode::publish_pose, this));
    }

private:
    void publish_pose() {
        double t1 = this->get_parameter("theta1").as_double();
        double t2 = this->get_parameter("theta2").as_double();
        double t3 = this->get_parameter("theta3").as_double();

        Planar3Link::JointAngles thetas;
        thetas << t1, t2, t3;

        Pose2D pose = robot_.forwardKin(thetas);

        std_msgs::msg::Float64MultiArray msg;
        msg.data = {pose.x, pose.y, pose.phi};

        RCLCPP_INFO(this->get_logger(), "Publishing Pose: [%.2f, %.2f, %.2f]", 
                    pose.x, pose.y, pose.phi);
        publisher_->publish(msg);
    }

    Planar3Link robot_;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr publisher_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char *argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ForwardKinematicsNode>());
    rclcpp::shutdown();
    return 0;
}
