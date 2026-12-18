#pragma once

// Constant-velocity Kalman filter, state [p, v] per axis.
// Both axes share the covariance (P00, P01, P11).

#include <social_nav/perception/track.hh>

namespace SocialNav {

// Continuous white-noise acceleration: Q = q [dt^3/3, dt^2/2; dt^2/2, dt].
void kf_predict(Track &t, double dt, double q);

// Position update with isotropic measurement variance r.
void kf_update(Track &t, double zx, double zy, double r);

} // namespace SocialNav
