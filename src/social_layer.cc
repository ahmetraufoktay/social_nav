#include "social_costmap_layer/social_layer.hh"

#include <algorithm>
#include <cmath>
#include <limits>

#include "human_state_msgs/msg/human_state_array.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/utils.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace social_costmap_layer {

namespace {
struct Instance {
    const human_state_msgs::msg::HumanState *human;
    double x, y, amplitude;
    bool body;
};
} // namespace

SocialLayer::SocialLayer() {}

void SocialLayer::human_cb_(
    const human_state_msgs::msg::HumanStateArray::ConstSharedPtr &msg) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    latest_humans_ = msg;
    if (history_max_cost_ > 0.0) {
        history_queue_.push_back(msg);
        if (history_queue_.size() > 200) {
            history_queue_.pop_front();
        }
    }
}

void SocialLayer::onInitialize() {
    auto node = node_.lock();
    if (!node) {
        return;
    }

    declareParameter("people_timeout", rclcpp::ParameterValue(1.0));
    node->get_parameter(name_ + "." + "people_timeout", people_timeout_);
    declareParameter("prediction_time", rclcpp::ParameterValue(0.0));
    node->get_parameter(name_ + "." + "prediction_time", prediction_time_);
    declareParameter("history_max_cost", rclcpp::ParameterValue(0.0));
    node->get_parameter(name_ + "." + "history_max_cost", history_max_cost_);
    declareParameter("history_decay", rclcpp::ParameterValue(45.0));
    node->get_parameter(name_ + "." + "history_decay", history_decay_);
    history_max_cost_ = std::clamp(history_max_cost_, 0.0, 250.0);
    history_decay_ = std::max(history_decay_, 1.0);

    human_sub_ =
        node->create_subscription<human_state_msgs::msg::HumanStateArray>(
            "/human_detector/poses", rclcpp::QoS(10),
            std::bind(&SocialLayer::human_cb_, this, std::placeholders::_1));

    declareParameter("enabled", rclcpp::ParameterValue(true));
    declareParameter("sigma_side", rclcpp::ParameterValue(0.40));
    declareParameter("sigma_front_base", rclcpp::ParameterValue(0.80));
    declareParameter("sigma_rear", rclcpp::ParameterValue(0.40));
    declareParameter("velocity_weight", rclcpp::ParameterValue(0.50));
    declareParameter("body_radius", rclcpp::ParameterValue(0.30));
    declareParameter("max_social_cost", rclcpp::ParameterValue(200.0));
    declareParameter("cutoff_radius", rclcpp::ParameterValue(2.50));
    declareParameter("gauss_power", rclcpp::ParameterValue(1.0));

    node->get_parameter(name_ + "." + "enabled", enabled_);
    node->get_parameter(name_ + "." + "sigma_side", sigma_side_);
    node->get_parameter(name_ + "." + "sigma_front_base", sigma_front_base_);
    node->get_parameter(name_ + "." + "sigma_rear", sigma_rear_);
    node->get_parameter(name_ + "." + "velocity_weight", velocity_weight_);
    node->get_parameter(name_ + "." + "body_radius", body_radius_);
    node->get_parameter(name_ + "." + "max_social_cost", max_social_cost_);
    node->get_parameter(name_ + "." + "cutoff_radius", cutoff_radius_);
    node->get_parameter(name_ + "." + "gauss_power", gauss_power_);
    gauss_power_ = std::max(gauss_power_, 0.1);

    // Value of cells that enter a rolling window; left uninitialized otherwise.
    default_value_ = nav2_costmap_2d::FREE_SPACE;
    matchSize();
    current_ = true;
}

void SocialLayer::transform_humans_(
    const human_state_msgs::msg::HumanStateArray::ConstSharedPtr &msg) {
    humans_in_global_.clear();
    if (!msg || msg->humans.empty()) {
        return;
    }

    // Drop detections that stopped being updated (e.g. the detector died).
    const rclcpp::Time stamp(msg->header.stamp, clock_->get_clock_type());
    if ((clock_->now() - stamp).seconds() > people_timeout_) {
        return;
    }

    geometry_msgs::msg::TransformStamped tf;
    try {
        tf = tf_->lookupTransform(
            layered_costmap_->getGlobalFrameID(), msg->header.frame_id,
            tf2_ros::fromMsg(msg->header.stamp), tf2::durationFromSec(0.05));
    } catch (const tf2::TransformException &e) {
        RCLCPP_WARN_THROTTLE(logger_, *clock_, 2000,
                             "SocialLayer: humans ignored, no transform: %s",
                             e.what());
        return;
    }

    for (const auto &human : msg->humans) {
        auto h = human;
        tf2::doTransform(human.pose, h.pose, tf);
        tf2::doTransform(human.velocity, h.velocity, tf);
        humans_in_global_.push_back(h);
    }
}

void SocialLayer::update_history_() {
    std::deque<human_state_msgs::msg::HumanStateArray::ConstSharedPtr> queue;
    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        queue.swap(history_queue_);
    }

    for (const auto &msg : queue) {
        const double t = rclcpp::Time(msg->header.stamp).seconds();
        if (t < last_history_stamp_) { // simulation was reset
            heat_.clear();
            last_history_stamp_ = 0.0;
        }
        const double dt = std::clamp(t - last_history_stamp_, 0.0, 0.3);
        last_history_stamp_ = t;

        geometry_msgs::msg::TransformStamped tf;
        try {
            tf = tf_->lookupTransform(layered_costmap_->getGlobalFrameID(),
                                      msg->header.frame_id,
                                      tf2_ros::fromMsg(msg->header.stamp));
        } catch (const tf2::TransformException &) {
            continue;
        }

        const int reach =
            static_cast<int>(std::ceil(2.0 * HEAT_SIGMA / HEAT_RES));
        for (const auto &human : msg->humans) {
            if (human.misses > 0) {
                continue; // only where somebody was really seen
            }
            geometry_msgs::msg::Pose pose;
            tf2::doTransform(human.pose, pose, tf);
            const int cx =
                static_cast<int>(std::floor(pose.position.x / HEAT_RES));
            const int cy =
                static_cast<int>(std::floor(pose.position.y / HEAT_RES));
            for (int i = cx - reach; i <= cx + reach; ++i) {
                for (int j = cy - reach; j <= cy + reach; ++j) {
                    const double dx = (i + 0.5) * HEAT_RES - pose.position.x;
                    const double dy = (j + 0.5) * HEAT_RES - pose.position.y;
                    const double w = std::exp(-(dx * dx + dy * dy) /
                                              (2.0 * HEAT_SIGMA * HEAT_SIGMA));
                    HeatCell &c = heat_[heat_key_(i, j)];
                    c.value *=
                        std::exp(-std::max(0.0, t - c.stamp) / history_decay_);
                    c.value +=
                        (1.0 - c.value) * w * (1.0 - std::exp(-dt / HEAT_RISE));
                    c.stamp = t;
                }
            }
        }
    }

    const double now = clock_->now().seconds();
    for (auto it = heat_.begin(); it != heat_.end();) {
        const double v =
            it->second.value *
            std::exp(-std::max(0.0, now - it->second.stamp) / history_decay_);
        it = v < HEAT_MIN ? heat_.erase(it) : std::next(it);
    }
}

void SocialLayer::updateBounds(double robot_x, double robot_y,
                               [[maybe_unused]] double robot_yaw, double *min_x,
                               double *min_y, double *max_x, double *max_y) {
    if (!enabled_) {
        return;
    }

    // A rolling costmap moves with the robot; every layer has to follow it.
    if (layered_costmap_->isRolling()) {
        updateOrigin(robot_x - getSizeInMetersX() / 2.0,
                     robot_y - getSizeInMetersY() / 2.0);
    }

    human_state_msgs::msg::HumanStateArray::ConstSharedPtr humans;
    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        humans = latest_humans_;
    }

    if (has_last_bounds_) {
        touch(last_min_x_, last_min_y_, min_x, min_y, max_x, max_y);
        touch(last_max_x_, last_max_y_, min_x, min_y, max_x, max_y);
    }

    transform_humans_(humans);
    if (history_max_cost_ > 0.0) {
        update_history_();
    }

    if (humans_in_global_.empty() && heat_.empty()) {
        has_last_bounds_ = false;
        return;
    }

    double curr_min_x = std::numeric_limits<float>::max();
    double curr_min_y = std::numeric_limits<float>::max();
    double curr_max_x = std::numeric_limits<float>::lowest();
    double curr_max_y = std::numeric_limits<float>::lowest();

    for (const auto &human : humans_in_global_) {
        double hx = human.pose.position.x;
        double hy = human.pose.position.y;

        // Also cover the places where the person is predicted to be.
        double ex = hx + human.velocity.x * prediction_time_;
        double ey = hy + human.velocity.y * prediction_time_;

        double p_min_x = std::min(hx, ex) - cutoff_radius_;
        double p_min_y = std::min(hy, ey) - cutoff_radius_;
        double p_max_x = std::max(hx, ex) + cutoff_radius_;
        double p_max_y = std::max(hy, ey) + cutoff_radius_;

        touch(p_min_x, p_min_y, min_x, min_y, max_x, max_y);
        touch(p_max_x, p_max_y, min_x, min_y, max_x, max_y);

        curr_min_x = std::min(curr_min_x, p_min_x);
        curr_min_y = std::min(curr_min_y, p_min_y);
        curr_max_x = std::max(curr_max_x, p_max_x);
        curr_max_y = std::max(curr_max_y, p_max_y);
    }

    for (const auto &[key, cell] : heat_) {
        const double x = static_cast<int32_t>(key >> 32) * HEAT_RES;
        const double y = static_cast<int32_t>(key & 0xffffffff) * HEAT_RES;
        touch(x, y, min_x, min_y, max_x, max_y);
        touch(x + HEAT_RES, y + HEAT_RES, min_x, min_y, max_x, max_y);
        curr_min_x = std::min(curr_min_x, x);
        curr_min_y = std::min(curr_min_y, y);
        curr_max_x = std::max(curr_max_x, x + HEAT_RES);
        curr_max_y = std::max(curr_max_y, y + HEAT_RES);
    }

    last_min_x_ = curr_min_x;
    last_min_y_ = curr_min_y;
    last_max_x_ = curr_max_x;
    last_max_y_ = curr_max_y;
    has_last_bounds_ = true;
}

void SocialLayer::updateCosts(nav2_costmap_2d::Costmap2D &master_grid,
                              int min_i, int min_j, int max_i, int max_j) {
    if (!enabled_) {
        return;
    }

    int size_x = static_cast<int>(getSizeInCellsX());
    int size_y = static_cast<int>(getSizeInCellsY());
    min_i = std::max(0, min_i);
    min_j = std::max(0, min_j);
    max_i = std::min(size_x, max_i);
    max_j = std::min(size_y, max_j);

    for (int j = min_j; j < max_j; ++j) {
        for (int i = min_i; i < max_i; ++i) {
            setCost(i, j, nav2_costmap_2d::FREE_SPACE);
        }
    }

    // Places where people walk all the time: passable, but expensive.
    if (!heat_.empty()) {
        const double now = clock_->now().seconds();
        for (int j = min_j; j < max_j; ++j) {
            for (int i = min_i; i < max_i; ++i) {
                double wx, wy;
                mapToWorld(i, j, wx, wy);
                const auto it = heat_.find(
                    heat_key_(static_cast<int>(std::floor(wx / HEAT_RES)),
                              static_cast<int>(std::floor(wy / HEAT_RES))));
                if (it == heat_.end()) {
                    continue;
                }
                const double v =
                    it->second.value *
                    std::exp(-std::max(0.0, now - it->second.stamp) /
                             history_decay_);
                setCost(i, j,
                        static_cast<unsigned char>(v * history_max_cost_));
            }
        }
    }

    std::vector<Instance> instances;
    for (const auto &human : humans_in_global_) {
        const double x = human.pose.position.x;
        const double y = human.pose.position.y;
        instances.push_back({&human, x, y, max_social_cost_, true});
        if (!human.heading_valid ||
            std::hypot(human.velocity.x, human.velocity.y) < 0.2) {
            continue;
        }
        for (double t = 0.5; t <= prediction_time_ + 1e-6; t += 0.5) {
            instances.push_back(
                {&human, x + human.velocity.x * t, y + human.velocity.y * t,
                 max_social_cost_ * (1.0 - 0.5 * t / prediction_time_), false});
        }
    }

    for (const auto &inst : instances) {
        const auto &human = *inst.human;
        double hx = inst.x;
        double hy = inst.y;

        int h_min_i, h_min_j, h_max_i, h_max_j;
        worldToMapEnforceBounds(hx - cutoff_radius_, hy - cutoff_radius_,
                                h_min_i, h_min_j);
        worldToMapEnforceBounds(hx + cutoff_radius_, hy + cutoff_radius_,
                                h_max_i, h_max_j);

        int start_i = std::max(min_i, h_min_i);
        int start_j = std::max(min_j, h_min_j);
        int end_i = std::min(max_i, h_max_i + 1);
        int end_j = std::min(max_j, h_max_j + 1);

        double vx = human.velocity.x;
        double vy = human.velocity.y;
        double vel = sqrt(vx * vx + vy * vy);

        double Af, Bf, Cf;
        double Ar, Br, Cr;
        double sin_t = 0.0, cos_t = 0.0;

        double inv_2ss2 = 1.0 / (2.0 * sigma_side_ * sigma_side_);

        if (human.heading_valid == true) {
            double theta = tf2::getYaw(human.pose.orientation);
            double sigma_front = sigma_front_base_ + velocity_weight_ * vel;
            sigma_front = std::min(sigma_front, cutoff_radius_ / 3.0);

            cos_t = std::cos(theta);
            sin_t = std::sin(theta);
            double sin_2t = 2.0 * sin_t * cos_t;

            double cos2 = cos_t * cos_t;
            double sin2 = sin_t * sin_t;

            double inv_2sf2 = 1.0 / (2.0 * sigma_front * sigma_front);

            Af = cos2 * inv_2sf2 + sin2 * inv_2ss2;
            Bf = sin_2t * (0.5 * inv_2sf2) - sin_2t * (0.5 * inv_2ss2);
            Cf = sin2 * inv_2sf2 + cos2 * inv_2ss2;

            double inv_2sr2 = 1.0 / (2.0 * sigma_rear_ * sigma_rear_);

            Ar = cos2 * inv_2sr2 + sin2 * inv_2ss2;
            Br = sin_2t * (0.5 * inv_2sr2) - sin_2t * (0.5 * inv_2ss2);
            Cr = sin2 * inv_2sr2 + cos2 * inv_2ss2;
        } else {
            Af = Ar = inv_2ss2;
            Bf = Br = 0.0;
            Cf = Cr = inv_2ss2;
        }

        for (int j = start_j; j < end_j; ++j) {
            for (int i = start_i; i < end_i; ++i) {
                double wx, wy;

                mapToWorld(i, j, wx, wy);

                double dx = wx - hx;
                double dy = wy - hy;

                if (inst.body &&
                    dx * dx + dy * dy <= body_radius_ * body_radius_) {
                    setCost(i, j, nav2_costmap_2d::LETHAL_OBSTACLE);
                    continue;
                }

                double dot = dx * cos_t + dy * sin_t;

                double A, B, C;
                if (dot >= 0) {
                    A = Af;
                    B = Bf;
                    C = Cf;
                } else {
                    A = Ar;
                    B = Br;
                    C = Cr;
                }

                double q = std::max(0.0, A * dx * dx + 2.0 * B * dx * dy +
                                             C * dy * dy);
                double g = std::exp(
                    -(gauss_power_ == 1.0 ? q : std::pow(q, gauss_power_)));

                auto cost = static_cast<unsigned char>(g * inst.amplitude);
                if (cost > 0) {
                    setCost(i, j, std::max(getCost(i, j), cost));
                }
            }
        }
    }

    updateWithMax(master_grid, min_i, min_j, max_i, max_j);
}

void SocialLayer::reset() { resetMaps(); }

bool SocialLayer::isClearable() { return true; }

} // namespace social_costmap_layer

PLUGINLIB_EXPORT_CLASS(social_costmap_layer::SocialLayer,
                       nav2_costmap_2d::Layer);
