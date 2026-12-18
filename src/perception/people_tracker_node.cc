#include <social_nav/perception/people_tracker.hh>

// ROS node: subscriptions, turning YOLO and DR-SPAAM output into
// measurements in the fixed frame, TF and depth helpers. Tracking itself is
// in tracker.cc.

namespace SocialNav {
PeopleTracker::PeopleTracker() : Node("people_tracker") {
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

void PeopleTracker::intrinsics_cb_(
    sensor_msgs::msg::CameraInfo::ConstSharedPtr int_msg) {
    if (!camera_model_initialized_) {
        cam_model_.fromCameraInfo(*int_msg);
        camera_model_initialized_ = true;
        RCLCPP_INFO(this->get_logger(), "CAMERA INTRINSICS RECEIVED!");
    }
}

void PeopleTracker::depth_img_cb_(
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

void PeopleTracker::yolo_cb_(
    vision_msgs::msg::Detection2DArray::ConstSharedPtr yolo_array) {
    this->yolo_array_ = yolo_array;
    if (!yolo_received_) {
        yolo_received_ = true;
        RCLCPP_INFO(this->get_logger(),
                    "FIRST YOLO DETECTION RECEIVED! (Count: %zu)",
                    yolo_array->detections.size());
    }
}

void PeopleTracker::spaam_cb_(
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

void PeopleTracker::scan_cb_(
    sensor_msgs::msg::LaserScan::ConstSharedPtr scan_msg) {
    this->scan_msg_ = scan_msg;
}

void PeopleTracker::timer_cb() {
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

bool PeopleTracker::transform_pose_(const geometry_msgs::msg::Pose &in,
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
PeopleTracker::find_depth_(const rclcpp::Time &stamp) const {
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

float PeopleTracker::process_depth(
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

} // namespace SocialNav

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<SocialNav::PeopleTracker>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}