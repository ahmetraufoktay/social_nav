#pragma once

// Multi-person tracker for 2D LiDAR and RGB-D detections.
// Kinematics: constant-velocity Kalman filter per track.
// Existence: log-odds L = -1 + L_cam + L_mot + L_lidar; confirmed for L > 2.2,
// unconfirmed for L < 0.

#include <vector>

#include <rclcpp/logger.hpp>
#include <rclcpp/time.hpp>

#include <social_nav/perception/track.hh>

namespace SocialNav {

struct TrackerParams {
    double v_min = 0.3;    // [m/s] min. speed for heading
    double kf_q = 1.0;     // [m^2/s^3] process noise density
    double kf_r = 0.0225;  // [m^2] LiDAR measurement variance
    double gate_chi2 = 9.21;  // chi^2(2), p = 0.99

    double max_age = 0.8;            // [s] confirmed, visibility unknown
    double max_age_candidate = 0.5;  // [s] unconfirmed
    double max_age_empty = 0.4;      // [s] confirmed, empty
    double max_age_occluded = 3.0;   // [s] confirmed, occluded

    double lidar_high_thresh = 0.85;  // min. DR-SPAAM score for initiation
    double lidar_score_tau = 1.3;     // [s] score smoothing constant
};

enum class Sensor { Camera, Lidar };

// Sensor queries used by the tracker.
class SensorContext {
  public:
    virtual ~SensorContext() = default;

    // Camera FOV test; depth [m] along the optical axis.
    virtual bool in_camera_fov(const Track &t, const rclcpp::Time &stamp,
                               double &depth) = 0;

    // Scan with this stamp is available.
    virtual bool has_scan_at(const rclcpp::Time &stamp) const = 0;

    // Visibility of the track in that scan.
    virtual Visibility ray_test(const Track &t) = 0;
};

class Tracker {
  public:
    Tracker(const TrackerParams &params, rclcpp::Logger logger);

    // Process one measurement batch of one sensor.
    void update(const std::vector<Measurement> &meas, const rclcpp::Time &stamp,
                Sensor sensor, SensorContext &ctx);

    const std::vector<Track> &tracks() const { return tracks_; }

  private:
    TrackerParams p_;
    rclcpp::Logger logger_;
    std::vector<Track> tracks_;
    int next_id_{0};

    // Stages of update()
    void predict_(const rclcpp::Time &stamp);
    void associate_(const std::vector<Measurement> &meas,
                    const rclcpp::Time &stamp, Sensor sensor,
                    std::vector<int> &assign, std::vector<bool> &can_open) const;
    void apply_(const std::vector<Measurement> &meas, const rclcpp::Time &stamp,
                Sensor sensor, const std::vector<int> &assign,
                const std::vector<bool> &can_open);
    void prune_(const rclcpp::Time &stamp, Sensor sensor, SensorContext &ctx);
    void update_belief_(const rclcpp::Time &stamp, Sensor sensor,
                        SensorContext &ctx);

    // apply_() helpers
    Track start_track_(const Measurement &m, const rclcpp::Time &stamp,
                       Sensor sensor);
    void correct_track_(Track &t, const Measurement &meas,
                        const rclcpp::Time &stamp, Sensor sensor) const;
    void update_motion_evidence_(Track &t) const;
};

} // namespace SocialNav
