#include <social_nav/human_detector.hh>

namespace SocialNav {
HumanDetector::HumanDetector() : Node("human_detector") {
    fixed_frame_ = declare_parameter<std::string>("fixed_frame", "odom");
    v_min_ = declare_parameter<double>("v_min", 0.3);
    kf_q_ = declare_parameter<double>("kf_q", 1.0);
    kf_r_ = declare_parameter<double>("kf_r", 0.0225);
    max_age_ = declare_parameter<double>("max_age", 0.8);
    max_age_candidate_ = declare_parameter<double>("max_age_candidate", 0.5);
    max_age_empty_ = declare_parameter<double>("max_age_empty", 0.4);
    max_age_occluded_ = declare_parameter<double>("max_age_occluded", 3.0);
    fov_max_range_ = declare_parameter<double>("fov_max_range_", 8.0);
    lidar_high_thresh_ = declare_parameter<double>("lidar_high_thresh", 0.85);
    lidar_score_tau_ = declare_parameter<double>("lidar_score_tau", 1.3);

    // Mahalanobis gate: %99 -> 9.21
    gate_chi2_ = declare_parameter<double>("gate_chi2", 9.21);

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    intrinsics_sub_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
        "/oakd/rgb/preview/camera_info", rclcpp::QoS(10),
        [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr int_msg) {
            intrinsics_cb_(int_msg);
        });

    depth_img_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
        "/oakd/rgb/preview/depth", rclcpp::QoS(10),
        [this](sensor_msgs::msg::Image::ConstSharedPtr depth_img) {
            depth_img_cb_(depth_img);
        });

    yolo_sub_ = this->create_subscription<vision_msgs::msg::Detection2DArray>(
        "/yolo_detections", rclcpp::QoS(10),
        [this](vision_msgs::msg::Detection2DArray::ConstSharedPtr yolo_array) {
            yolo_cb_(yolo_array);
        });

    spaam_sub_ = this->create_subscription<vision_msgs::msg::Detection3DArray>(
        "/dr_spaam_detections_scored", rclcpp::QoS(10),
        [this](vision_msgs::msg::Detection3DArray::ConstSharedPtr spaam_array) {
            this->spaam_cb_(spaam_array);
        });

    scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
        "/scan", rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::LaserScan::ConstSharedPtr scan_msg) {
            this->scan_cb_(scan_msg);
        });

    human_poses_pub_ =
        this->create_publisher<human_state_msgs::msg::HumanStateArray>(
            "/human_detector/poses", rclcpp::QoS(10));

    timer_ = this->create_wall_timer(100ms, [this]() { this->timer_cb(); });
};

void HumanDetector::intrinsics_cb_(
    sensor_msgs::msg::CameraInfo::ConstSharedPtr int_msg) {
    if (!camera_model_initialized_) {
        cam_model_.fromCameraInfo(*int_msg);
        camera_model_initialized_ = true;
        RCLCPP_INFO(this->get_logger(), "CAMERA INTRINSICS RECEIVED!");
    }
}

void HumanDetector::depth_img_cb_(
    sensor_msgs::msg::Image::ConstSharedPtr depth_img) {
    this->depth_buff_.push_back(depth_img);
    const rclcpp::Time newest(depth_img->header.stamp);
    while (
        depth_buff_.size() > 1 &&
        (newest - rclcpp::Time(depth_buff_.front()->header.stamp)).seconds() >
            1.0) {
        depth_buff_.pop_front();
    }

    if (!depth_received_) {
        depth_received_ = true;
        RCLCPP_INFO(this->get_logger(), "FIRST DEPTH IMAGE RECEIVED!");
    }
}

void HumanDetector::yolo_cb_(
    vision_msgs::msg::Detection2DArray::ConstSharedPtr yolo_array) {
    this->yolo_array_ = yolo_array;
    if (!yolo_received_) {
        yolo_received_ = true;
        RCLCPP_INFO(this->get_logger(),
                    "FIRST YOLO DETECTION RECEIVED! (Count: %zu)",
                    yolo_array->detections.size());
    }
}

void HumanDetector::spaam_cb_(
    vision_msgs::msg::Detection3DArray::ConstSharedPtr spaam_array) {
    this->spaam_array_ = spaam_array;
    if (!spaam_received_) {
        spaam_received_ = true;
        RCLCPP_INFO(this->get_logger(),
                    "FIRST DR-SPAAM POSE RECEIVED! (Count: %zu)",
                    spaam_array->detections.size());
    }
    timer_cb();
}

void HumanDetector::scan_cb_(
    sensor_msgs::msg::LaserScan::ConstSharedPtr scan_msg) {
    this->scan_msg_ = scan_msg;
}

void HumanDetector::timer_cb() {
    bool updated = false;

    if (camera_model_initialized_ && yolo_array_ && !depth_buff_.empty()) {
        const rclcpp::Time yolo_stamp(yolo_array_->header.stamp);
        // Depth frame taken at the same instant as the RGB frame YOLO ran on.
        const auto depth_img = find_depth_(yolo_stamp);
        if (yolo_stamp != last_yolo_stamp_ && !depth_img) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                 "No depth frame within tolerance of YOLO "
                                 "stamp, skipping detections");
            last_yolo_stamp_ = yolo_stamp;
        } else if (yolo_stamp != last_yolo_stamp_) {
            // YOLO COORDINATE TRANSFORMATION
            // x = (u - cx) * z_meter / fx;
            // y = (v - cy) * z_meter / fy;

            float fx = cam_model_.fx();
            float cx = cam_model_.cx();
            float fy = cam_model_.fy();
            float cy = cam_model_.cy();

            std_msgs::msg::Header cam_hdr = depth_img->header;
            cam_hdr.stamp = yolo_array_->header.stamp;

            std::vector<Measurement> yolo_meas;
            for (const auto &detection : yolo_array_->detections) {
                double u = detection.bbox.center.position.x;
                double v = detection.bbox.center.position.y -
                           0.25 * detection.bbox.size_y;

                float z_meter = process_depth(depth_img, u, v);

                if (std::isnan(z_meter)) {
                    continue;
                }

                geometry_msgs::msg::Pose optical_pose;
                optical_pose.position.x = (u - cx) * z_meter / fx;
                optical_pose.position.y = (v - cy) * z_meter / fy;
                optical_pose.position.z = z_meter;
                optical_pose.orientation.w = 1.0;

                geometry_msgs::msg::Pose fixed_pose;
                if (!transform_pose_(optical_pose, cam_hdr, fixed_frame_,
                                     fixed_pose)) {
                    continue;
                }

                const double sigma = 0.05 + 0.015 * z_meter * z_meter;
                Measurement m;
                m.x = fixed_pose.position.x;
                m.y = fixed_pose.position.y;
                m.r = std::max(sigma * sigma, 0.025);

                if (!detection.results.empty())
                    m.score = detection.results[0].hypothesis.score;

                yolo_meas.push_back(m);
            }
            associate_tracks_(yolo_meas, yolo_stamp, false);
            last_yolo_stamp_ = yolo_stamp;
            updated = true;
        }
    }

    if (spaam_array_) {
        const rclcpp::Time spaam_stamp(spaam_array_->header.stamp);
        if (spaam_stamp != last_spaam_stamp_) {
            std::vector<Measurement> spaam_meas;
            for (const auto &det : spaam_array_->detections) {

                if (det.results.empty())
                    continue;

                const auto &hyp = det.results[0];
                geometry_msgs::msg::Pose fixed_lidar_pose;

                if (transform_pose_(hyp.pose.pose, spaam_array_->header,
                                    fixed_frame_, fixed_lidar_pose)) {
                    Measurement m;
                    m.x = fixed_lidar_pose.position.x;
                    m.y = fixed_lidar_pose.position.y;
                    m.r = kf_r_;
                    m.score = hyp.hypothesis.score;
                    spaam_meas.push_back(m);
                }
            }
            associate_tracks_(spaam_meas, spaam_stamp, true);
            last_spaam_stamp_ = spaam_stamp;
            updated = true;
        }
    }

    if (!updated)
        return;

    auto human_output =
        build_output_(std::max(last_yolo_stamp_, last_spaam_stamp_));

    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                         "Final Fusion Count: %zu", human_output.humans.size());

    human_poses_pub_->publish(human_output);
}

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

bool HumanDetector::in_camera_fov_(const Track &t, const rclcpp::Time &stamp,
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

void HumanDetector::associate_tracks_(const std::vector<Measurement> &meas,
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

Measurement HumanDetector::carry_forward(const Measurement &m, const Track &t,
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

std::vector<int> HumanDetector::match_(const std::vector<Measurement> &meas,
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
HumanDetector::build_output_(const rclcpp::Time &stamp) {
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

bool HumanDetector::transform_pose_(const geometry_msgs::msg::Pose &in,
                                    const std_msgs::msg::Header &hdr,
                                    const std::string &dst,
                                    geometry_msgs::msg::Pose &out) {
    geometry_msgs::msg::PoseStamped pin, pout;
    pin.header = hdr;
    pin.pose = in;
    try {
        pout = tf_buffer_->transform(pin, dst, tf2::durationFromSec(0.1));
        out = pout.pose;
        return true;
    } catch (const tf2::TransformException &e) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                             "TF hatasi: %s", e.what());
        return false;
    }
}

sensor_msgs::msg::Image::ConstSharedPtr
HumanDetector::find_depth_(const rclcpp::Time &stamp) const {
    // Gazebo gives RGB and depth identical stamps; a real OAK-D may not, so
    // accept the closest frame within a tolerance.
    constexpr double kTol = 0.03;
    sensor_msgs::msg::Image::ConstSharedPtr best;
    double best_dt = kTol;
    for (const auto &img : depth_buff_) {
        const double dt =
            std::abs((rclcpp::Time(img->header.stamp) - stamp).seconds());
        if (dt <= best_dt) {
            best_dt = dt;
            best = img;
        }
    }
    return best;
}

float HumanDetector::process_depth(
    const sensor_msgs::msg::Image::ConstSharedPtr &depth_msg, int u, int v,
    int window) {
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
                // ENCODING TYPE_32FC1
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

Visibility HumanDetector::ray_test_(const Track &t) {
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

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<SocialNav::HumanDetector>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
