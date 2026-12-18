#!/usr/bin/env python3
# DR-SPAAM person detector node for 2D LiDAR scans.
#
# Uses the dr_spaam library by Dan Jia et al. (RWTH Aachen, Visual Computing
# Institute), https://github.com/VisualComputingInstitute/2D_lidar_person_detection,
# licensed under GPLv3. The scan callback is adapted from the dr_spaam_ros node
# of that repository and its ROS 2 port by TeamSOBITS
# (https://github.com/TeamSOBITS/2d_lidar_person_detection, GPLv3).
# Modified for social_nav, 2026-12: own node instead of dr_spaam_ros, publishes
# detection scores (vision_msgs/Detection3DArray) next to the old PoseArray.
#
# Paper: D. Jia, A. Hermans, B. Leibe, "DR-SPAAM: A Spatial-Attention and
# Auto-regressive Model for Person Detection in 2D Range Data", IROS 2020.

import os

import numpy as np

# Upstream dr_spaam uses np.int, which numpy 1.24 removed. Must run before the import.
if not hasattr(np, 'int'):
    np.int = int

import rclpy
from ament_index_python.packages import get_package_share_directory
from dr_spaam.detector import Detector
from geometry_msgs.msg import Point, Pose, PoseArray
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose
from visualization_msgs.msg import Marker


class DrSpaamNode(Node):
    def __init__(self):
        super().__init__('dr_spaam')

        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('weight_file', 'ckpt_jrdb_ann_ft_dr_spaam_e20.pth')
        self.declare_parameter('model', 'DR-SPAAM')
        self.declare_parameter('use_gpu', True)
        self.declare_parameter('stride', 1)
        self.declare_parameter('panoramic_scan', True)
        # Scored topic keeps low-confidence detections too; the tracker decides.
        self.declare_parameter('publish_thresh', 0.3)
        # Legacy PoseArray and RViz marker: only confident detections.
        self.declare_parameter('conf_thresh', 0.9)

        p = lambda n: self.get_parameter(n).value
        self.publish_thresh = p('publish_thresh')
        self.conf_thresh = p('conf_thresh')

        weight_path = os.path.join(get_package_share_directory('social_nav'),
                                   'weights', 'dr_spaam', p('weight_file'))
        self.detector = Detector(weight_path, model=p('model'), gpu=p('use_gpu'),
                                 stride=p('stride'), panoramic_scan=p('panoramic_scan'))
        self.get_logger().info(f'DR-SPAAM loaded: {weight_path} (gpu={p("use_gpu")})')

        self.pub_scored = self.create_publisher(Detection3DArray, '/dr_spaam_detections_scored', 10)
        self.pub_poses = self.create_publisher(PoseArray, '/dr_spaam_detections', 10)
        self.pub_rviz = self.create_publisher(Marker, '/dr_spaam_rviz', 10)
        self.create_subscription(LaserScan, p('scan_topic'), self.scan_cb, qos_profile_sensor_data)

    def scan_cb(self, msg: LaserScan):
        if not self.detector.is_ready():
            self.detector.set_laser_fov(np.rad2deg(msg.angle_max - msg.angle_min))

        scan = np.array(msg.ranges, dtype=np.float32)
        scan[(scan == 0.0) | ~np.isfinite(scan)] = 29.99

        dets_xy, dets_cls, _ = self.detector(scan)
        dets_cls = dets_cls.reshape(-1)

        keep = dets_cls >= self.publish_thresh
        self.pub_scored.publish(to_detection3d_array(dets_xy[keep], dets_cls[keep], msg.header))

        conf = dets_cls >= self.conf_thresh
        poses = PoseArray(header=msg.header)
        poses.poses = [xy_pose(xy) for xy in dets_xy[conf]]
        self.pub_poses.publish(poses)
        self.pub_rviz.publish(to_marker(dets_xy[conf], msg.header))


def xy_pose(xy):
    pose = Pose()
    pose.position.x = float(xy[0])
    pose.position.y = float(xy[1])
    pose.orientation.w = 1.0
    return pose


def to_detection3d_array(dets_xy, dets_cls, header):
    out = Detection3DArray(header=header)
    for xy, score in zip(dets_xy, dets_cls):
        hyp = ObjectHypothesisWithPose()
        hyp.hypothesis.class_id = 'person'
        hyp.hypothesis.score = float(score)
        hyp.pose.pose = xy_pose(xy)
        det = Detection3D(header=header)
        det.results.append(hyp)
        det.bbox.center = hyp.pose.pose
        out.detections.append(det)
    return out


def to_marker(dets_xy, header, r=0.4):
    """Red circles around confident detections (LINE_LIST)."""
    m = Marker(header=header, ns='dr_spaam', id=0, type=Marker.LINE_LIST, action=Marker.ADD)
    m.pose.orientation.w = 1.0
    m.scale.x = 0.03
    m.color.r, m.color.a = 1.0, 1.0
    ang = np.linspace(0, 2 * np.pi, 20)
    circle = r * np.stack((np.cos(ang), np.sin(ang)), axis=1)
    for xy in dets_xy:
        for a, b in zip(circle[:-1], circle[1:]):
            m.points.append(Point(x=float(xy[0] + a[0]), y=float(xy[1] + a[1])))
            m.points.append(Point(x=float(xy[0] + b[0]), y=float(xy[1] + b[1])))
    return m


def main():
    rclpy.init()
    node = DrSpaamNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
