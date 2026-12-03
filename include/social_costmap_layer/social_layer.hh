#ifndef SOCIAL_LAYER_HH_
#define SOCIAL_LAYER_HH_

#include "human_state_msgs/msg/human_state_array.hpp"
#include "nav2_costmap_2d/costmap_layer.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "rclcpp/rclcpp.hpp"
#include <cstdint>
#include <deque>
#include <mutex>
#include <unordered_map>
#include <vector>

namespace social_costmap_layer {

class SocialLayer : public nav2_costmap_2d::CostmapLayer {
  public:
    SocialLayer();
    ~SocialLayer() override = default;

    void onInitialize() override;
    void updateBounds(double robot_x, double robot_y, double robot_yaw,
                      double *min_x, double *min_y, double *max_x,
                      double *max_y) override;
    void updateCosts(nav2_costmap_2d::Costmap2D &master_grid, int min_i,
                     int min_j, int max_i, int max_j) override;
    void reset() override;
    bool isClearable() override;

  private:
    void human_cb_(
        const human_state_msgs::msg::HumanStateArray::ConstSharedPtr &msg);

    rclcpp::Subscription<human_state_msgs::msg::HumanStateArray>::SharedPtr
        human_sub_;

    void transform_humans_(
        const human_state_msgs::msg::HumanStateArray::ConstSharedPtr &msg);

    human_state_msgs::msg::HumanStateArray::ConstSharedPtr latest_humans_;

    // Detections of the last update, in the costmap's global frame.
    std::vector<human_state_msgs::msg::HumanState> humans_in_global_;

    std::mutex data_mutex_;

    double last_min_x_{0.0};
    double last_min_y_{0.0};
    double last_max_x_{0.0};
    double last_max_y_{0.0};
    bool has_last_bounds_{false};

    double sigma_side_{0.40};
    double sigma_front_base_{0.80};
    double sigma_rear_{0.40};
    double velocity_weight_{0.50};
    double body_radius_{0.30};
    double max_social_cost_{200.0};
    double cutoff_radius_{2.50};
    // 1 = plain Gaussian; larger = wider high-cost core with a steeper edge.
    double gauss_power_{1.0};
    double people_timeout_{1.0};

    // Prediction: moving people are also drawn up to this many seconds ahead.
    double prediction_time_{0.0};

    // History: decaying record of where people were seen (global frame).
    struct HeatCell {
        double value{0.0}; // 0..1
        double stamp{0.0}; // s
    };
    static constexpr double HEAT_RES = 0.2;  // m
    static constexpr double HEAT_SIGMA = 0.4; // m
    static constexpr double HEAT_RISE = 1.0; // s of presence to reach 63 %
    static constexpr double HEAT_MIN = 0.05; // below this a cell is forgotten

    static int64_t heat_key_(int cx, int cy) {
        return (static_cast<int64_t>(cx) << 32) |
               static_cast<uint32_t>(cy);
    }
    void update_history_();

    std::unordered_map<int64_t, HeatCell> heat_;
    std::deque<human_state_msgs::msg::HumanStateArray::ConstSharedPtr>
        history_queue_; // guarded by data_mutex_
    double last_history_stamp_{0.0};
    double history_max_cost_{0.0}; // 0 disables the history
    double history_decay_{45.0};   // s
};

} // namespace social_costmap_layer

#endif // SOCIAL_COSTMAP_LAYER__SOCIAL_LAYER_HH_
