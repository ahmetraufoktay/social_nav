#include <social_nav/perception/lidar_visibility.hh>

#include <cmath>

namespace SocialNav {

Visibility classify_visibility(const sensor_msgs::msg::LaserScan &scan,
                               double x, double y) {
    double r_trk = std::hypot(x, y);
    if (r_trk < 1e-3)
        return Visibility::Unknown;

    double theta = std::atan2(y, x);
    double w = std::atan(0.3 / r_trk);

    const int n = static_cast<int>(scan.ranges.size());
    const double angle_min = scan.angle_min;
    const double angle_inc = scan.angle_increment;

    int i_start =
        static_cast<int>(std::round((theta - w - angle_min) / angle_inc));
    int i_end =
        static_cast<int>(std::round((theta + w - angle_min) / angle_inc));

    int occluded_votes = 0;
    int empty_votes = 0;
    int valid_rays = 0;

    for (int i = i_start; i <= i_end; ++i) {
        int idx = ((i % n) + n) % n;
        float r_meas = scan.ranges[idx];

        if (std::isnan(r_meas))
            continue;

        if (!std::isinf(r_meas) && r_meas < scan.range_min)
            continue;

        valid_rays++;

        if (std::isinf(r_meas) || r_meas > r_trk + 0.5)
            empty_votes++;
        else if (r_meas < r_trk - 0.5)
            occluded_votes++;
    }

    if (valid_rays == 0)
        return Visibility::Unknown;

    if (occluded_votes * 2 > valid_rays)
        return Visibility::Occluded;
    else if (empty_votes * 2 > valid_rays)
        return Visibility::Empty;

    return Visibility::Unknown;
}

} // namespace SocialNav
