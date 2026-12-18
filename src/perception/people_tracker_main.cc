#include <rclcpp/rclcpp.hpp>

#include <social_nav/perception/people_tracker_node.hh>

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<SocialNav::PeopleTrackerNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
