#include <social_nav/perception/kalman.hh>

namespace SocialNav {

void kf_predict(Track &t, double dt, double q) {
    t.px += t.vx * dt;
    t.py += t.vy * dt;

    double dt2 = dt * dt;
    double dt3 = dt2 * dt;

    t.P00 += 2.0 * dt * t.P01 + dt2 * t.P11 + q * dt3 / 3.0;
    t.P01 += dt * t.P11 + q * dt2 / 2.0;
    t.P11 += q * dt;
}

void kf_update(Track &t, double zx, double zy, double r) {
    double S = t.P00 + r;
    double K0 = t.P00 / S;
    double K1 = t.P01 / S;
    double ex = zx - t.px, ey = zy - t.py;
    t.px += K0 * ex;
    t.vx += K1 * ex;
    t.py += K0 * ey;
    t.vy += K1 * ey;
    double p00 = t.P00, p01 = t.P01;
    t.P00 = p00 - K0 * p00;
    t.P01 = p01 - K0 * p01;
    t.P11 -= K1 * p01;
}

} // namespace SocialNav
