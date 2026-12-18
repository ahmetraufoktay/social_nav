#pragma once

// Data association: gated Mahalanobis cost, Hungarian assignment.

#include <vector>

#include <social_nav/perception/track.hh>

namespace SocialNav {

// Propagate a delayed measurement to the track time:
// z' = z + v * dt_lag,  R' = R + dt_lag^2 * P11.
Measurement carry_forward(const Measurement &m, const Track &t,
                          const rclcpp::Time &stamp);

// Assign meas[meas_idx] to tracks[track_idx]; pairs with d^2 > gate_chi2 are
// excluded. Returns the track index per measurement, -1 if unassigned.
std::vector<int> match(const std::vector<Measurement> &meas,
                       const std::vector<size_t> &meas_idx,
                       const std::vector<Track> &tracks,
                       const std::vector<size_t> &track_idx,
                       const rclcpp::Time &stamp, double gate_chi2);

} // namespace SocialNav
