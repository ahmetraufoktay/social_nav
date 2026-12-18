#include <social_nav/perception/camera_depth.hh>

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include <cv_bridge/cv_bridge.hpp>

namespace SocialNav {

sensor_msgs::msg::Image::ConstSharedPtr
find_depth(const std::deque<sensor_msgs::msg::Image::ConstSharedPtr> &frames,
           const rclcpp::Time &stamp, double tol) {
    sensor_msgs::msg::Image::ConstSharedPtr best;
    double best_dt = tol;
    for (const auto &img : frames) {
        const double dt =
            std::abs((rclcpp::Time(img->header.stamp) - stamp).seconds());
        if (dt <= best_dt) {
            best_dt = dt;
            best = img;
        }
    }
    return best;
}

float median_depth(const sensor_msgs::msg::Image::ConstSharedPtr &depth_msg,
                   int u, int v, int window) {
    if (!depth_msg)
        return std::numeric_limits<float>::quiet_NaN();

    cv_bridge::CvImageConstPtr cv_ptr;
    try {
        cv_ptr = cv_bridge::toCvShare(depth_msg);
    } catch (const cv_bridge::Exception &e) {
        return std::numeric_limits<float>::quiet_NaN();
    }

    int half_win = window / 2;
    std::vector<float> valid_depths;
    valid_depths.reserve(window * window);

    int rows = cv_ptr->image.rows;
    int cols = cv_ptr->image.cols;

    for (int dy = -half_win; dy <= half_win; ++dy) {
        for (int dx = -half_win; dx <= half_win; ++dx) {
            int px = u + dx;
            int py = v + dy;

            if (px >= 0 && px < cols && py >= 0 && py < rows) {
                // 32FC1
                float z = cv_ptr->image.at<float>(py, px);

                if (!std::isnan(z) && z > 0.2f && z < 8.0f) {
                    valid_depths.push_back(z);
                }
            }
        }
    }

    if (valid_depths.empty()) {
        return std::numeric_limits<float>::quiet_NaN();
    }

    size_t mid = valid_depths.size() / 2;
    std::nth_element(valid_depths.begin(), valid_depths.begin() + mid,
                     valid_depths.end());

    return valid_depths[mid];
}

} // namespace SocialNav
