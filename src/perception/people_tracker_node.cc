#include <social_nav/perception/people_tracker_node.hh>

#include <algorithm>
#include <cmath>

#include <tf2/LinearMath/Quaternion.h>
#include <tf2/exceptions.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <social_nav/perception/camera_depth.hh>
#include <social_nav/perception/lidar_visibility.hh>

using namespace std::chrono_literals;

namespace SocialNav {

PeopleTrackerNode::PeopleTrackerNode() : Node("people_tracker") {
    fixed_frame_ = declare_parameter<std::string>("fixed_frame", "odom");
    tracker_params_ = declare_tracker_params_();
    fov_max_range_ = declare_parameter<double>("fov_max_range_", 8.0);

    tracker_ = std::make_unique<Tracker>(tracker_params_, get_logger());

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
            spaam_cb_(spaam_array);
        });

    scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
        "/scan", rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::LaserScan::ConstSharedPtr scan_msg) {
            scan_cb_(scan_msg);
        });

    human_poses_pub_ =
        this->create_publisher<human_state_msgs::msg::HumanStateArray>(
            "/human_detector/poses", rclcpp::QoS(10));

    // LiDAR is processed as each scan arrives (spaam_cb_); the timer picks up
    // camera detections.
    timer_ = this->create_wall_timer(100ms, [this]() { step_(); });
}

TrackerParams PeopleTrackerNode::declare_tracker_params_() {
    TrackerParams p;
    p.v_min = declare_parameter<double>("v_min", p.v_min);
    p.kf_q = declare_parameter<double>("kf_q", p.kf_q);
    p.kf_r = declare_parameter<double>("kf_r", p.kf_r);
    p.max_age = declare_parameter<double>("max_age", p.max_age);
    p.max_age_candidate =
        declare_parameter<double>("max_age_candidate", p.max_age_candidate);
    p.max_age_empty =
        declare_parameter<double>("max_age_empty", p.max_age_empty);
    p.max_age_occluded =
        declare_parameter<double>("max_age_occluded", p.max_age_occluded);
    p.lidar_high_thresh =
        declare_parameter<double>("lidar_high_thresh", p.lidar_high_thresh);
    p.lidar_score_tau =
        declare_parameter<double>("lidar_score_tau", p.lidar_score_tau);
    p.gate_chi2 = declare_parameter<double>("gate_chi2", p.gate_chi2);
    return p;
}

// ---------------------------------------------------------------- callbacks

void PeopleTrackerNode::intrinsics_cb_(
    sensor_msgs::msg::CameraInfo::ConstSharedPtr int_msg) {
    if (!camera_model_initialized_) {
        cam_model_.fromCameraInfo(*int_msg);
        camera_model_initialized_ = true;
        RCLCPP_INFO(this->get_logger(), "CAMERA INTRINSICS RECEIVED!");
    }
}

void PeopleTrackerNode::depth_img_cb_(
    sensor_msgs::msg::Image::ConstSharedPtr depth_img) {
    // Keep ~1 s of frames so YOLO's latency still finds its frame.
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

void PeopleTrackerNode::yolo_cb_(
    vision_msgs::msg::Detection2DArray::ConstSharedPtr yolo_array) {
    this->yolo_array_ = yolo_array;
    if (!yolo_received_) {
        yolo_received_ = true;
        RCLCPP_INFO(this->get_logger(),
                    "FIRST YOLO DETECTION RECEIVED! (Count: %zu)",
                    yolo_array->detections.size());
    }
}

void PeopleTrackerNode::spaam_cb_(
    vision_msgs::msg::Detection3DArray::ConstSharedPtr spaam_array) {
    this->spaam_array_ = spaam_array;
    if (!spaam_received_) {
        spaam_received_ = true;
        RCLCPP_INFO(this->get_logger(),
                    "FIRST DR-SPAAM POSE RECEIVED! (Count: %zu)",
                    spaam_array->detections.size());
    }
    step_();
}

void PeopleTrackerNode::scan_cb_(
    sensor_msgs::msg::LaserScan::ConstSharedPtr scan_msg) {
    this->scan_msg_ = scan_msg;
}

// ----------------------------------------------------------------- pipeline

void PeopleTrackerNode::step_() {
    bool updated = process_camera_();
    if (process_lidar_())
        updated = true;

    if (!updated)
        return;

    auto human_output =
        to_message_(std::max(last_yolo_stamp_, last_spaam_stamp_));

    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                         "Final Fusion Count: %zu", human_output.humans.size());

    human_poses_pub_->publish(human_output);
}

// YOLO boxes -> 3D points with the depth frame of the same instant.
bool PeopleTrackerNode::process_camera_() {
    if (!camera_model_initialized_ || !yolo_array_ || depth_buff_.empty())
        return false;

    const rclcpp::Time yolo_stamp(yolo_array_->header.stamp);
    if (yolo_stamp == last_yolo_stamp_)
        return false;

    const auto depth_img = find_depth(depth_buff_, yolo_stamp);
    if (!depth_img) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                             "No depth frame within tolerance of YOLO "
                             "stamp, skipping detections");
        last_yolo_stamp_ = yolo_stamp;
        return false;
    }

    // x = (u - cx) * z / fx,  y = (v - cy) * z / fy
    float fx = cam_model_.fx();
    float cx = cam_model_.cx();
    float fy = cam_model_.fy();
    float cy = cam_model_.cy();

    std_msgs::msg::Header cam_hdr = depth_img->header;
    cam_hdr.stamp = yolo_array_->header.stamp;

    std::vector<Measurement> yolo_meas;
    for (const auto &detection : yolo_array_->detections) {
        // Upper body: between the legs the depth would be the background.
        double u = detection.bbox.center.position.x;
        double v =
            detection.bbox.center.position.y - 0.25 * detection.bbox.size_y;

        float z_meter = median_depth(depth_img, u, v);
        if (std::isnan(z_meter))
            continue;

        geometry_msgs::msg::Pose optical_pose;
        optical_pose.position.x = (u - cx) * z_meter / fx;
        optical_pose.position.y = (v - cy) * z_meter / fy;
        optical_pose.position.z = z_meter;
        optical_pose.orientation.w = 1.0;

        geometry_msgs::msg::Pose fixed_pose;
        if (!transform_pose_(optical_pose, cam_hdr, fixed_frame_, fixed_pose))
            continue;

        // Depth error grows with distance.
        const double sigma = 0.05 + 0.015 * z_meter * z_meter;
        Measurement m;
        m.x = fixed_pose.position.x;
        m.y = fixed_pose.position.y;
        m.r = std::max(sigma * sigma, 0.025);
        if (!detection.results.empty())
            m.score = detection.results[0].hypothesis.score;

        yolo_meas.push_back(m);
    }

    tracker_->update(yolo_meas, yolo_stamp, Sensor::Camera, *this);
    last_yolo_stamp_ = yolo_stamp;
    return true;
}

// DR-SPAAM detections (with score) -> fixed frame.
bool PeopleTrackerNode::process_lidar_() {
    if (!spaam_array_)
        return false;

    const rclcpp::Time spaam_stamp(spaam_array_->header.stamp);
    if (spaam_stamp == last_spaam_stamp_)
        return false;

    std::vector<Measurement> spaam_meas;
    for (const auto &det : spaam_array_->detections) {
        if (det.results.empty())
            continue;

        const auto &hyp = det.results[0];
        geometry_msgs::msg::Pose fixed_lidar_pose;
        if (transform_pose_(hyp.pose.pose, spaam_array_->header, fixed_frame_,
                            fixed_lidar_pose)) {
            Measurement m;
            m.x = fixed_lidar_pose.position.x;
            m.y = fixed_lidar_pose.position.y;
            m.r = tracker_params_.kf_r;
            m.score = hyp.hypothesis.score;
            spaam_meas.push_back(m);
        }
    }

    tracker_->update(spaam_meas, spaam_stamp, Sensor::Lidar, *this);
    last_spaam_stamp_ = spaam_stamp;
    return true;
}

human_state_msgs::msg::HumanStateArray
PeopleTrackerNode::to_message_(const rclcpp::Time &stamp) const {
    human_state_msgs::msg::HumanStateArray out;
    out.header.stamp = stamp;
    out.header.frame_id = fixed_frame_;

    for (const auto &t : tracker_->tracks()) {
        if (!t.confirmed)
            continue;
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
    return out;
}

// ------------------------------------------------------------ SensorContext

bool PeopleTrackerNode::in_camera_fov(const Track &t, const rclcpp::Time &stamp,
                                      double &depth) {
    depth = 0.0;
    if (!camera_model_initialized_ || depth_buff_.empty())
        return false;

    geometry_msgs::msg::Pose in;
    in.position.x = t.px;
    in.position.y = t.py;
    in.position.z = 1.0; // body height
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

bool PeopleTrackerNode::has_scan_at(const rclcpp::Time &stamp) const {
    return scan_msg_ && rclcpp::Time(scan_msg_->header.stamp) == stamp;
}

Visibility PeopleTrackerNode::ray_test(const Track &t) {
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

    return classify_visibility(*scan_msg_, lidar_pose.position.x,
                               lidar_pose.position.y);
}

// -------------------------------------------------------------------- utils

bool PeopleTrackerNode::transform_pose_(const geometry_msgs::msg::Pose &in,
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

} // namespace SocialNav
