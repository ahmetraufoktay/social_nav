// Perfect-perception experiment: publishes the Gazebo actors' true poses as the
// same HumanStateArray that human_detector publishes, so the social layer can
// be tested without any detection or tracking error.
//
// ONLY for experiments (upper bound): the actors are visible everywhere, also
// behind walls. Limit it with max_range to see only people near the robot.

#include <algorithm>
#include <cmath>
#include <deque>
#include <map>
#include <string>

#include <geometry_msgs/msg/pose_array.hpp>
#include <human_state_msgs/msg/human_state_array.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>

namespace SocialNav {

class ActorHumans : public rclcpp::Node {
  public:
    ActorHumans() : Node("actor_humans") {
        // The Gazebo world frame coincides with the map frame in this project.
        frame_ = declare_parameter<std::string>("frame", "map");
        rate_ = declare_parameter<double>("rate", 10.0);
        v_min_ = declare_parameter<double>("v_min", 0.3);
        max_range_ = declare_parameter<double>("max_range", 0.0); // 0 = all

        pub_ = create_publisher<human_state_msgs::msg::HumanStateArray>(
            "/human_detector/poses", rclcpp::QoS(10));
        sub_ = create_subscription<geometry_msgs::msg::PoseArray>(
            "/actors/poses", rclcpp::QoS(10),
            [this](geometry_msgs::msg::PoseArray::ConstSharedPtr m) {
                cb_(m);
            });
        robot_sub_ = create_subscription<nav_msgs::msg::Odometry>(
            "/sim_ground_truth_pose", rclcpp::SensorDataQoS(),
            [this](nav_msgs::msg::Odometry::ConstSharedPtr m) { robot_ = m; });
    }

  private:
    struct Sample {
        double t, x, y;
    };
    struct State {
        std::deque<Sample> samples; // last WINDOW seconds
        double vx = 0.0, vy = 0.0, yaw = 0.0;
        bool has_heading = false;
    };
    static constexpr double WINDOW = 0.2;    // s, velocity estimation
    static constexpr double MAX_SPEED = 4.0; // m/s, faster means a teleport

    void cb_(geometry_msgs::msg::PoseArray::ConstSharedPtr msg) {
        const double t = rclcpp::Time(msg->header.stamp).seconds();
        if (t < last_t_) { // simulation was reset
            states_.clear();
            last_pub_ = -1.0;
        }
        last_t_ = t;

        // Actors have no id in the message: their order is fixed.
        for (size_t i = 0; i < msg->poses.size(); ++i)
            update_(states_[i], t, msg->poses[i].position.x,
                    msg->poses[i].position.y);

        if (last_pub_ >= 0.0 && t - last_pub_ < 1.0 / rate_ - 1e-6)
            return;
        last_pub_ = t;

        human_state_msgs::msg::HumanStateArray out;
        out.header.stamp = msg->header.stamp;
        out.header.frame_id = frame_;
        for (size_t i = 0; i < msg->poses.size(); ++i) {
            const State &s = states_[i];
            const double x = s.samples.back().x, y = s.samples.back().y;
            if (max_range_ > 0.0) {
                if (!robot_)
                    continue;
                const auto &r = robot_->pose.pose.position;
                if (std::hypot(x - r.x, y - r.y) > max_range_)
                    continue;
            }
            human_state_msgs::msg::HumanState h;
            h.id = static_cast<uint32_t>(i);
            h.pose.position.x = x;
            h.pose.position.y = y;
            h.pose.orientation.w = 1.0;
            if (s.has_heading) {
                h.pose.orientation.z = std::sin(s.yaw / 2.0);
                h.pose.orientation.w = std::cos(s.yaw / 2.0);
            }
            h.velocity.x = s.vx;
            h.velocity.y = s.vy;
            h.heading_valid = s.has_heading;
            h.misses = 0;
            out.humans.push_back(h);
        }
        pub_->publish(out);
    }

    void update_(State &s, double t, double x, double y) const {
        if (!s.samples.empty()) {
            const Sample &p = s.samples.back();
            const double dt = t - p.t;
            if (dt <= 0.0)
                return;
            if (std::hypot(x - p.x, y - p.y) > MAX_SPEED * std::max(dt, 0.02))
                s.samples.clear(); // jumped: start over
        }
        s.samples.push_back({t, x, y});
        while (s.samples.size() > 2 && t - s.samples.front().t > WINDOW)
            s.samples.pop_front();

        const Sample &a = s.samples.front();
        const double dt = t - a.t;
        if (dt < 0.02) {
            s.vx = s.vy = 0.0;
            return;
        }
        s.vx = (x - a.x) / dt;
        s.vy = (y - a.y) / dt;
        if (std::hypot(s.vx, s.vy) > v_min_) {
            s.yaw = std::atan2(s.vy, s.vx);
            s.has_heading = true;
        }
    }

    std::string frame_;
    double rate_, v_min_, max_range_;
    double last_t_{0.0}, last_pub_{-1.0};
    std::map<size_t, State> states_;
    nav_msgs::msg::Odometry::ConstSharedPtr robot_;

    rclcpp::Publisher<human_state_msgs::msg::HumanStateArray>::SharedPtr pub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr robot_sub_;
};

} // namespace SocialNav

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SocialNav::ActorHumans>());
    rclcpp::shutdown();
    return 0;
}
