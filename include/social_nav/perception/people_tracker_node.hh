#pragma once

// ROS interface of the people tracker. Converts YOLO and DR-SPAAM detections
// to measurements in fixed_frame and publishes confirmed tracks. Implements
// SensorContext through TF.

#include <deque>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include <geometry_msgs/msg/pose.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/header.hpp>
#include <vision_msgs/msg/detection2_d_array.hpp>
#include <vision_msgs/msg/detection3_d_array.hpp>

#include <image_geometry/pinhole_camera_model.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <human_state_msgs/msg/human_state_array.hpp>

#include <social_nav/perception/tracker.hh>

namespace SocialNav {

class PeopleTrackerNode : public rclcpp::Node, public SensorContext {
  public:
    PeopleTrackerNode();

    // SensorContext
    bool in_camera_fov(const Track &t, const rclcpp::Time &stamp,
                       double &depth) override;
    bool has_scan_at(const rclcpp::Time &stamp) const override;
    Visibility ray_test(const Track &t) override;

  private:
    // Parameters
    std::string fixed_frame_;
    double fov_max_range_;
    TrackerParams tracker_params_;
    TrackerParams declare_tracker_params_();

    std::unique_ptr<Tracker> tracker_;

    // ROS interfaces
    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr
        intrinsics_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_img_sub_;
    rclcpp::Subscription<vision_msgs::msg::Detection2DArray>::SharedPtr
        yolo_sub_;
    rclcpp::Subscription<vision_msgs::msg::Detection3DArray>::SharedPtr
        spaam_sub_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
    rclcpp::Publisher<human_state_msgs::msg::HumanStateArray>::SharedPtr
        human_poses_pub_;
    rclcpp::TimerBase::SharedPtr timer_;

    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    // Sensor buffers
    image_geometry::PinholeCameraModel cam_model_;
    std::deque<sensor_msgs::msg::Image::ConstSharedPtr> depth_buff_;
    vision_msgs::msg::Detection2DArray::ConstSharedPtr yolo_array_;
    vision_msgs::msg::Detection3DArray::ConstSharedPtr spaam_array_;
    sensor_msgs::msg::LaserScan::ConstSharedPtr scan_msg_;

    rclcpp::Time last_yolo_stamp_{0, 0, RCL_ROS_TIME};
    rclcpp::Time last_spaam_stamp_{0, 0, RCL_ROS_TIME};

    bool camera_model_initialized_{false};
    bool yolo_received_{false};
    bool depth_received_{false};
    bool spaam_received_{false};

    // Callbacks
    void intrinsics_cb_(sensor_msgs::msg::CameraInfo::ConstSharedPtr int_msg);
    void depth_img_cb_(sensor_msgs::msg::Image::ConstSharedPtr depth_img);
    void
    yolo_cb_(vision_msgs::msg::Detection2DArray::ConstSharedPtr yolo_array);
    void
    spaam_cb_(vision_msgs::msg::Detection3DArray::ConstSharedPtr spaam_array);
    void scan_cb_(sensor_msgs::msg::LaserScan::ConstSharedPtr scan_msg);

    // Processing
    void step_();
    bool process_camera_();
    bool process_lidar_();

    human_state_msgs::msg::HumanStateArray
    to_message_(const rclcpp::Time &stamp) const;

    bool transform_pose_(const geometry_msgs::msg::Pose &in,
                         const std_msgs::msg::Header &hdr,
                         const std::string &dst, geometry_msgs::msg::Pose &out);
};

} // namespace SocialNav
