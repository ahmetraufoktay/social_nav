#include <social_nav/perception/people_tracker.hh>
#include <social_nav/perception/hungarian_algorithm.hh>

// Tracking: Kalman filter, association, human belief (log-odds), track
// lifecycle and output. Part of the PeopleTracker node (see people_tracker_node.cc).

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

bool PeopleTracker::in_camera_fov_(const Track &t, const rclcpp::Time &stamp,
                                   double &depth) {
    depth = 0.0;
    if (!camera_model_initialized_ || depth_buff_.size() == 0)
        return false;

    geometry_msgs::msg::Pose in;
    in.position.x = t.px;
    in.position.y = t.py;
    in.position.z = 1.0;
    in.orientation.w = 1.0;

    std_msgs::msg::Header src;
    src.frame_id = fixed_frame_;
    src.stamp = stamp;

    geometry_msgs::msg::Pose cam;
    // Only the camera frame id is needed here, any buffered frame has it.
    if (!transform_pose_(in, src, depth_buff_.back()->header.frame_id, cam))
        return false;

    const double z = cam.position.z;
    if (z < 0.2 || z > fov_max_range_)
        return false;

    const cv::Point2d px = cam_model_.project3dToPixel(
        cv::Point3d(cam.position.x, cam.position.y, z));
    const double width = cam_model_.fullResolution().width;
    const double margin = 0.05 * width;
    if (px.x < margin || px.x > width - margin)
        return false;

    depth = z;
    return true;
}

void PeopleTracker::associate_tracks_(const std::vector<Measurement> &meas,
                                      const rclcpp::Time &stamp,
                                      bool is_lidar) {

    const size_t M = meas.size();

    if (!is_lidar)
        for (auto &t : tracks_)
            t.cam_hit = false;

    for (auto &t : tracks_) {
        if (stamp <= t.stamp)
            continue;
        double dt = std::min((stamp - t.stamp).seconds(), 1.0);
        kf_predict(t, dt, kf_q_);
        t.stamp = stamp;
    }

    std::vector<int> assign(M, -1);
    std::vector<bool> can_open(M, true);

    std::vector<size_t> all_tracks(tracks_.size());
    std::iota(all_tracks.begin(), all_tracks.end(), 0);

    if (!is_lidar) {
        std::vector<size_t> all_meas(M);
        std::iota(all_meas.begin(), all_meas.end(), 0);
        assign = match_(meas, all_meas, all_tracks, stamp);
    } else {
        std::vector<size_t> high, low;
        for (size_t i = 0; i < M; ++i)
            (meas[i].score >= lidar_high_thresh_ ? high : low).push_back(i);
        for (size_t i : low)
            can_open[i] = false;

        const std::vector<int> r1 = match_(meas, high, all_tracks, stamp);
        std::vector<bool> taken(tracks_.size(), false);
        for (size_t k = 0; k < high.size(); ++k) {
            assign[high[k]] = r1[k];
            if (r1[k] != -1)
                taken[r1[k]] = true;
        }

        std::vector<size_t> free_tracks;
        for (size_t j = 0; j < tracks_.size(); ++j)
            if (!taken[j])
                free_tracks.push_back(j);
        const std::vector<int> r2 = match_(meas, low, free_tracks, stamp);
        for (size_t k = 0; k < low.size(); ++k)
            assign[low[k]] = r2[k];
    }

    for (size_t i = 0; i < M; ++i) {
        const double hx = meas[i].x;
        const double hy = meas[i].y;

        int idx = assign[i];
        if (idx == -1) {
            if (!can_open[i])
                continue;
            Track t;
            t.id = next_id_++;
            t.px = hx;
            t.py = hy;
            t.P00 = meas[i].r;
            t.P01 = 0.0;
            t.P11 = 1.0;

            t.cam_hit = !is_lidar;

            t.stamp = stamp;
            t.last_update = stamp;

            if (is_lidar) {
                t.last_lidar = stamp;
                t.s_bar = meas[i].score;
                t.hist.push_back({stamp, hx, hy});
            }

            tracks_.push_back(t);
            idx = static_cast<int>(tracks_.size()) - 1;
        } else {
            Track &t = tracks_[idx];

            const Measurement m = carry_forward(meas[i], t, stamp);
            kf_update(t, m.x, m.y, m.r);
            t.last_update = std::max(t.last_update, stamp);
            if (is_lidar) {
                const double l_dt =
                    std::max((stamp - t.last_lidar).seconds(), 0.0);
                // α = 1 − exp(−Δt / τ)
                const double alpha = 1 - std::exp(-l_dt / lidar_score_tau_);
                // s̄ ← (1−α)·s̄ + α·s
                t.s_bar = (1 - alpha) * t.s_bar + alpha * m.score;

                t.last_lidar = stamp;
                t.hist.push_back({t.stamp, m.x, m.y});
            } else
                t.cam_hit = true;

            while (!t.hist.empty() &&
                   (t.stamp - t.hist.front().t).seconds() > 1.5)
                t.hist.pop_front();

            if (t.hist.size() >= 2) {
                const Sample &h_oldest = t.hist.front();
                const Sample &h_newest = t.hist.back();

                const double displacement = std::hypot(
                    (h_newest.x - h_oldest.x), (h_newest.y - h_oldest.y));
                const double dt = (h_newest.t - h_oldest.t).seconds();
                const double d2 = (displacement * displacement) / (2.0 * kf_r_);

                double path = 0.0;
                for (size_t k = 1; k < t.hist.size(); ++k)
                    path += std::hypot(t.hist[k].x - t.hist[k - 1].x,
                                       t.hist[k].y - t.hist[k - 1].y);

                const double straightness =
                    (path > 1e-6) ? displacement / path : 0.0;

                if (dt >= 1.0 && displacement > 0.6 && d2 > 9.21 &&
                    straightness >= 0.6) {
                    const double v = displacement / dt;
                    if (v >= 0.3 && v <= 2.5)
                        t.L_mot = 2.5;
                }
            }
        }

        Track &t = tracks_[idx];
        if (std::hypot(t.vx, t.vy) > v_min_) {
            t.yaw = std::atan2(t.vy, t.vx);
            t.has_heading = true;
        }
    }

    std::vector<Track> kept;
    for (auto &t : tracks_) {
        const double age = (stamp - t.last_update).seconds();

        if (!t.confirmed) {
            if (age <= max_age_candidate_)
                kept.push_back(t);
            continue;
        }

        // Ray test only on a LiDAR update, against the scan of this very
        // measurement. On camera updates keep the last LiDAR verdict.
        if (is_lidar && scan_msg_ &&
            rclcpp::Time(scan_msg_->header.stamp) == stamp)
            t.vis = (age > 0.0) ? ray_test_(t) : Visibility::Unknown;

        // Track how long the spot has looked empty; one empty scan is not
        // enough.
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
            keep = (stamp - t.empty_since).seconds() <= max_age_empty_;
        else if (t.vis == Visibility::Occluded)
            keep = age <= max_age_occluded_; // coasting behind someone
        else
            keep = age <= max_age_;

        if (keep)
            kept.push_back(t);
    }
    tracks_ = std::move(kept);

    for (auto &t : tracks_) {
        double dep = 0.0;
        const bool fov = in_camera_fov_(t, stamp, dep);

        if (!is_lidar && fov && (stamp - t.last_cam_eval).seconds() >= 0.5) {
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

        // --- TEŞHİS ---
        if (is_lidar) {
            RCLCPP_INFO(
                get_logger(),
                "iz %d L=%.2f cam=%.2f mot=%.1f lidar=%s FOV=%s dep=%.1f %s "
                "vis=%s yas=%.2f",
                t.id, t.L, t.L_cam, t.L_mot, lidar_recent ? "E" : "H",
                fov ? "E" : "H", dep, t.confirmed ? "ONAYLI" : "aday",
                t.vis == Visibility::Occluded ? "ORTULU"
                : t.vis == Visibility::Empty  ? "BOS"
                                              : "-",
                (stamp - t.last_update).seconds());
        }
    }
}

Measurement PeopleTracker::carry_forward(const Measurement &m, const Track &t,
                                         const rclcpp::Time &stamp) {
    // Bring a late measurement to the track's time using the track's velocity:
    // z' = z + v * lag, R' = R + lag^2 * P11. No-op when lag is 0.
    const double lag = std::max((t.stamp - stamp).seconds(), 0.0);
    Measurement out = m;
    out.x += t.vx * lag;
    out.y += t.vy * lag;
    out.r += lag * lag * t.P11;
    return out;
}

std::vector<int> PeopleTracker::match_(const std::vector<Measurement> &meas,
                                       const std::vector<size_t> &meas_idx,
                                       const std::vector<size_t> &track_idx,
                                       const rclcpp::Time &stamp) {
    std::vector<int> out(meas_idx.size(), -1);
    if (meas_idx.empty() || track_idx.empty())
        return out;

    // Row a = meas[meas_idx[a]], column b = tracks_[track_idx[b]].
    std::vector<std::vector<double>> cost(
        meas_idx.size(), std::vector<double>(track_idx.size(), 0.0));

    // Mahalanobis Distance
    // S = P00 + r
    // d2 = (dx^2 + dy^2) / S
    // Cost = d2 + 2 ln S Gauss negative log probability
    const double GATED = 1e6;
    for (size_t a = 0; a < meas_idx.size(); ++a) {
        for (size_t b = 0; b < track_idx.size(); ++b) {
            const Track &t = tracks_[track_idx[b]];
            const Measurement m = carry_forward(meas[meas_idx[a]], t, stamp);

            const double S = t.P00 + m.r;
            const double dx = m.x - t.px;
            const double dy = m.y - t.py;

            const double d2 = (dx * dx + dy * dy) / S;
            cost[a][b] = (d2 > gate_chi2_) ? GATED : d2 + 2.0 * std::log(S);
        }
    }

    const std::vector<int> sol = HungarianAlgorithm::solve(cost, GATED / 2.0);
    for (size_t a = 0; a < sol.size(); ++a)
        if (sol[a] != -1)
            out[a] = static_cast<int>(track_idx[sol[a]]);
    return out;
}

human_state_msgs::msg::HumanStateArray
PeopleTracker::build_output_(const rclcpp::Time &stamp) {
    human_state_msgs::msg::HumanStateArray out;
    out.header.stamp = stamp;
    out.header.frame_id = fixed_frame_;

    for (const auto &t : tracks_) {
        if (t.confirmed) {
            human_state_msgs::msg::HumanState h;
            h.id = t.id;
            h.pose.position.x = t.px;
            h.pose.position.y = t.py;
            h.pose.orientation.w = 1.0;
            if (t.has_heading) {
                tf2::Quaternion q;
                q.setRPY(0, 0, t.yaw);
                h.pose.orientation = tf2::toMsg(q);
            }
            h.velocity.x = t.vx;
            h.velocity.y = t.vy;
            h.heading_valid = t.has_heading;
            out.humans.push_back(h);
        }
    }
    return out;
}

Visibility PeopleTracker::ray_test_(const Track &t) {
    if (!scan_msg_)
        return Visibility::Unknown;

    geometry_msgs::msg::Pose track_pose;
    track_pose.position.x = t.px;
    track_pose.position.y = t.py;
    track_pose.position.z = 0.0;
    track_pose.orientation.w = 1.0;

    // Track position is in the fixed frame, at the time of this scan.
    std_msgs::msg::Header src;
    src.frame_id = fixed_frame_;
    src.stamp = scan_msg_->header.stamp;

    geometry_msgs::msg::Pose lidar_pose;
    if (!transform_pose_(track_pose, src, scan_msg_->header.frame_id,
                         lidar_pose))
        return Visibility::Unknown;

    double r_trk = std::hypot(lidar_pose.position.x, lidar_pose.position.y);
    if (r_trk < 1e-3)
        return Visibility::Unknown;

    double theta = std::atan2(lidar_pose.position.y, lidar_pose.position.x);
    double w = std::atan(0.3 / r_trk);

    const int n = static_cast<int>(scan_msg_->ranges.size());
    const double angle_min = scan_msg_->angle_min;
    const double angle_inc = scan_msg_->angle_increment;

    int i_start =
        static_cast<int>(std::round((theta - w - angle_min) / angle_inc));
    int i_end =
        static_cast<int>(std::round((theta + w - angle_min) / angle_inc));

    int occluded_votes = 0;
    int empty_votes = 0;
    int valid_rays = 0;

    for (int i = i_start; i <= i_end; ++i) {
        int idx = ((i % n) + n) % n;
        float r_meas = scan_msg_->ranges[idx];

        if (std::isnan(r_meas))
            continue;

        if (!std::isinf(r_meas) && r_meas < scan_msg_->range_min)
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
