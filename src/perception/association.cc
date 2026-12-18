#include <social_nav/perception/association.hh>

#include <algorithm>
#include <cmath>

#include <social_nav/perception/hungarian_algorithm.hh>

namespace SocialNav {

Measurement carry_forward(const Measurement &m, const Track &t,
                          const rclcpp::Time &stamp) {
    const double lag = std::max((t.stamp - stamp).seconds(), 0.0);
    Measurement out = m;
    out.x += t.vx * lag;
    out.y += t.vy * lag;
    out.r += lag * lag * t.P11;
    return out;
}

std::vector<int> match(const std::vector<Measurement> &meas,
                       const std::vector<size_t> &meas_idx,
                       const std::vector<Track> &tracks,
                       const std::vector<size_t> &track_idx,
                       const rclcpp::Time &stamp, double gate_chi2) {
    std::vector<int> out(meas_idx.size(), -1);
    if (meas_idx.empty() || track_idx.empty())
        return out;

    // cost(a, b): meas[meas_idx[a]] vs. tracks[track_idx[b]]
    std::vector<std::vector<double>> cost(
        meas_idx.size(), std::vector<double>(track_idx.size(), 0.0));

    // d2 = |z - x|^2 / S,  S = P00 + r
    // cost = d2 + 2 ln S  (Gaussian negative log-likelihood)
    const double GATED = 1e6;
    for (size_t a = 0; a < meas_idx.size(); ++a) {
        for (size_t b = 0; b < track_idx.size(); ++b) {
            const Track &t = tracks[track_idx[b]];
            const Measurement m = carry_forward(meas[meas_idx[a]], t, stamp);

            const double S = t.P00 + m.r;
            const double dx = m.x - t.px;
            const double dy = m.y - t.py;

            const double d2 = (dx * dx + dy * dy) / S;
            cost[a][b] = (d2 > gate_chi2) ? GATED : d2 + 2.0 * std::log(S);
        }
    }

    // subset column -> track index
    const std::vector<int> sol = HungarianAlgorithm::solve(cost, GATED / 2.0);
    for (size_t a = 0; a < sol.size(); ++a)
        if (sol[a] != -1)
            out[a] = static_cast<int>(track_idx[sol[a]]);
    return out;
}

} // namespace SocialNav
