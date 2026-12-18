#include <social_nav/perception/tracker.hh>

#include <algorithm>
#include <cmath>
#include <numeric>

#include <rclcpp/logging.hpp>

#include <social_nav/perception/association.hh>
#include <social_nav/perception/kalman.hh>

namespace SocialNav {

Tracker::Tracker(const TrackerParams &params, rclcpp::Logger logger)
    : p_(params), logger_(std::move(logger)) {}

void Tracker::update(const std::vector<Measurement> &meas,
                     const rclcpp::Time &stamp, Sensor sensor,
                     SensorContext &ctx) {
    if (sensor == Sensor::Camera)
        for (auto &t : tracks_)
            t.cam_hit = false;

    predict_(stamp);

    std::vector<int> assign;
    std::vector<bool> can_open;
    associate_(meas, stamp, sensor, assign, can_open);
    apply_(meas, stamp, sensor, assign, can_open);

    prune_(stamp, sensor, ctx);
    update_belief_(stamp, sensor, ctx);
}

void Tracker::predict_(const rclcpp::Time &stamp) {
    for (auto &t : tracks_) {
        if (stamp <= t.stamp)
            continue;
        double dt = std::min((stamp - t.stamp).seconds(), 1.0);
        kf_predict(t, dt, p_.kf_q);
        t.stamp = stamp;
    }
}

// Camera: single assignment round.
// LiDAR: two-stage association (Zhang et al., ByteTrack, ECCV 2022).
// High-score detections are matched against all tracks and may initiate new
// ones; low-score detections are matched against the remaining tracks only.
void Tracker::associate_(const std::vector<Measurement> &meas,
                         const rclcpp::Time &stamp, Sensor sensor,
                         std::vector<int> &assign,
                         std::vector<bool> &can_open) const {
    const size_t M = meas.size();
    assign.assign(M, -1);
    can_open.assign(M, true);

    std::vector<size_t> all_tracks(tracks_.size());
    std::iota(all_tracks.begin(), all_tracks.end(), 0);

    if (sensor == Sensor::Camera) {
        std::vector<size_t> all_meas(M);
        std::iota(all_meas.begin(), all_meas.end(), 0);
        assign =
            match(meas, all_meas, tracks_, all_tracks, stamp, p_.gate_chi2);
        return;
    }

    std::vector<size_t> high, low;
    for (size_t i = 0; i < M; ++i)
        (meas[i].score >= p_.lidar_high_thresh ? high : low).push_back(i);
    for (size_t i : low)
        can_open[i] = false;

    // stage 1: high-score detections, all tracks
    const std::vector<int> r1 =
        match(meas, high, tracks_, all_tracks, stamp, p_.gate_chi2);
    std::vector<bool> taken(tracks_.size(), false);
    for (size_t k = 0; k < high.size(); ++k) {
        assign[high[k]] = r1[k];
        if (r1[k] != -1)
            taken[r1[k]] = true;
    }

    // stage 2: low-score detections, unmatched tracks
    std::vector<size_t> free_tracks;
    for (size_t j = 0; j < tracks_.size(); ++j)
        if (!taken[j])
            free_tracks.push_back(j);
    const std::vector<int> r2 =
        match(meas, low, tracks_, free_tracks, stamp, p_.gate_chi2);
    for (size_t k = 0; k < low.size(); ++k)
        assign[low[k]] = r2[k];
}

void Tracker::apply_(const std::vector<Measurement> &meas,
                     const rclcpp::Time &stamp, Sensor sensor,
                     const std::vector<int> &assign,
                     const std::vector<bool> &can_open) {
    for (size_t i = 0; i < meas.size(); ++i) {
        int idx = assign[i];
        if (idx == -1) {
            if (!can_open[i])
                continue; // low-score detections do not initiate tracks
            tracks_.push_back(start_track_(meas[i], stamp, sensor));
            idx = static_cast<int>(tracks_.size()) - 1;
        } else {
            correct_track_(tracks_[idx], meas[i], stamp, sensor);
        }

        Track &t = tracks_[idx];
        if (std::hypot(t.vx, t.vy) > p_.v_min) {
            t.yaw = std::atan2(t.vy, t.vx);
            t.has_heading = true;
        }
    }
}

Track Tracker::start_track_(const Measurement &m, const rclcpp::Time &stamp,
                            Sensor sensor) {
    Track t;
    t.id = next_id_++;
    t.px = m.x;
    t.py = m.y;
    t.P00 = m.r;
    t.P01 = 0.0;
    t.P11 = 1.0;

    t.cam_hit = (sensor == Sensor::Camera);

    t.stamp = stamp;
    t.last_update = stamp;

    if (sensor == Sensor::Lidar) {
        t.last_lidar = stamp;
        t.s_bar = m.score;
        t.hist.push_back({stamp, m.x, m.y});
    }
    return t;
}

void Tracker::correct_track_(Track &t, const Measurement &meas,
                             const rclcpp::Time &stamp, Sensor sensor) const {
    const Measurement m = carry_forward(meas, t, stamp);
    kf_update(t, m.x, m.y, m.r);
    t.last_update = std::max(t.last_update, stamp);

    if (sensor == Sensor::Lidar) {
        const double l_dt = std::max((stamp - t.last_lidar).seconds(), 0.0);
        // alpha = 1 - exp(-dt / tau)
        const double alpha = 1 - std::exp(-l_dt / p_.lidar_score_tau);
        // s_bar = (1 - alpha) s_bar + alpha s
        t.s_bar = (1 - alpha) * t.s_bar + alpha * m.score;

        t.last_lidar = stamp;
        t.hist.push_back({t.stamp, m.x, m.y});
    } else {
        t.cam_hit = true;
    }

    update_motion_evidence_(t);
}

// Motion evidence (latched): L_mot = 2.5 if the raw LiDAR positions of the
// last 1.5 s give d > 0.6 m, d^2 / (2 r) > 9.21, d / path >= 0.6 and
// 0.3 <= d / dt <= 2.5 m/s, with d the net displacement.
void Tracker::update_motion_evidence_(Track &t) const {
    while (!t.hist.empty() && (t.stamp - t.hist.front().t).seconds() > 1.5)
        t.hist.pop_front();

    if (t.hist.size() < 2)
        return;

    const Sample &h_oldest = t.hist.front();
    const Sample &h_newest = t.hist.back();

    const double displacement =
        std::hypot((h_newest.x - h_oldest.x), (h_newest.y - h_oldest.y));
    const double dt = (h_newest.t - h_oldest.t).seconds();
    const double d2 = (displacement * displacement) / (2.0 * p_.kf_r);

    double path = 0.0;
    for (size_t k = 1; k < t.hist.size(); ++k)
        path += std::hypot(t.hist[k].x - t.hist[k - 1].x,
                           t.hist[k].y - t.hist[k - 1].y);

    const double straightness = (path > 1e-6) ? displacement / path : 0.0;

    if (dt >= 1.0 && displacement > 0.6 && d2 > 9.21 && straightness >= 0.6) {
        const double v = displacement / dt;
        if (v >= 0.3 && v <= 2.5)
            t.L_mot = 2.5;
    }
}

// Track deletion. Unconfirmed: max_age_candidate. Confirmed: max_age_empty
// if the spot is empty, max_age_occluded if occluded, max_age otherwise.
void Tracker::prune_(const rclcpp::Time &stamp, Sensor sensor,
                     SensorContext &ctx) {
    std::vector<Track> kept;
    for (auto &t : tracks_) {
        const double age = (stamp - t.last_update).seconds();

        if (!t.confirmed) {
            if (age <= p_.max_age_candidate)
                kept.push_back(t);
            continue;
        }

        // ray test on LiDAR updates only; camera updates keep the last result
        if (sensor == Sensor::Lidar && ctx.has_scan_at(stamp))
            t.vis = (age > 0.0) ? ctx.ray_test(t) : Visibility::Unknown;

        // duration of the Empty state
        if (t.vis == Visibility::Empty) {
            if (!t.empty_seen) {
                t.empty_seen = true;
                t.empty_since = stamp;
            }
        } else {
            t.empty_seen = false;
        }

        bool keep;
        if (t.vis == Visibility::Empty)
            keep = (stamp - t.empty_since).seconds() <= p_.max_age_empty;
        else if (t.vis == Visibility::Occluded)
            keep = age <= p_.max_age_occluded; // coasting
        else
            keep = age <= p_.max_age;

        if (keep)
            kept.push_back(t);
    }
    tracks_ = std::move(kept);
}

// Existence update. Camera evidence (positive and negative) only inside the
// camera FOV, at most every 0.5 s.
void Tracker::update_belief_(const rclcpp::Time &stamp, Sensor sensor,
                             SensorContext &ctx) {
    for (auto &t : tracks_) {
        double dep = 0.0;
        const bool fov = ctx.in_camera_fov(t, stamp, dep);

        if (sensor == Sensor::Camera && fov &&
            (stamp - t.last_cam_eval).seconds() >= 0.5) {
            const double PD = (dep < 4.0) ? 0.5 : 0.2;
            const double PF = 0.1;
            t.L_cam += t.cam_hit ? std::log(PD / PF)
                                 : std::log((1.0 - PD) / (1.0 - PF));
            t.L_cam = std::clamp(t.L_cam, -4.0, 4.0);
            t.last_cam_eval = stamp;
        }

        const bool lidar_recent = (stamp - t.last_lidar).seconds() <= 1.0;
        const double L_lidar =
            lidar_recent ? std::clamp(2.0 * (t.s_bar - 0.5), -1.0, 1.0) : 0.0;
        const double L = -1.0 + t.L_cam + t.L_mot + L_lidar;
        t.L = std::clamp(L, -4.0, 4.0);

        if (!t.confirmed && t.L > 2.2)
            t.confirmed = true;
        else if (t.confirmed && t.L < 0.0)
            t.confirmed = false;

        // diagnostics
        if (sensor == Sensor::Lidar) {
            RCLCPP_INFO(
                logger_,
                "iz %d L=%.2f cam=%.2f mot=%.1f lidar=%s FOV=%s dep=%.1f %s "
                "vis=%s age=%.2f",
                t.id, t.L, t.L_cam, t.L_mot, lidar_recent ? "Y" : "N",
                fov ? "Y" : "N", dep, t.confirmed ? "CONFIRMED" : "candidate",
                t.vis == Visibility::Occluded ? "OCCLUDED"
                : t.vis == Visibility::Empty  ? "EMPTY"
                                              : "-",
                (stamp - t.last_update).seconds());
        }
    }
}

} // namespace SocialNav
