#!/usr/bin/env python3
"""
Load a boundary CSV (kd_0420_v1_bounds_3d.csv format) and publish:
  - /track_bounds/markers (visualization_msgs/MarkerArray, latched) for rviz
  - /track_bounds/wall_pcd (sensor_msgs/PointCloud2,         latched)
    densely-sampled wall points so map_node can rebuild
    the wallGrid from CSV truth instead of the noisy LiDAR-captured wall.pcd.

CSV columns (header expected):
  right_bound_x, right_bound_y, right_bound_z,
  left_bound_x,  left_bound_y,  left_bound_z,
  center_x, center_y, center_z
"""
import csv
import math
import os
import sys

import numpy as np
import rospy
import sensor_msgs.point_cloud2 as pc2
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header, ColorRGBA
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker, MarkerArray


def load_csv(path):
    rows = []
    with open(path, "r") as f:
        rd = csv.DictReader(f)
        for r in rd:
            rows.append((
                float(r["right_bound_x"]), float(r["right_bound_y"]), float(r["right_bound_z"]),
                float(r["left_bound_x"]),  float(r["left_bound_y"]),  float(r["left_bound_z"]),
                float(r["center_x"]),      float(r["center_y"]),      float(r["center_z"]),
            ))
    return rows


def build_marker_array(rows, frame_id, stamp):
    arr = MarkerArray()

    def line_strip(mid, color, idx_xyz):
        m = Marker()
        m.header.frame_id = frame_id
        m.header.stamp = stamp
        m.ns = "track_bounds"
        m.id = mid
        m.type = Marker.LINE_STRIP
        m.action = Marker.ADD
        m.scale.x = 0.05
        m.color = ColorRGBA(*color)
        m.pose.orientation.w = 1.0
        for r in rows:
            p = Point()
            p.x, p.y, p.z = r[idx_xyz[0]], r[idx_xyz[1]], r[idx_xyz[2]]
            m.points.append(p)
        # close the loop
        if rows:
            p0 = Point()
            p0.x, p0.y, p0.z = rows[0][idx_xyz[0]], rows[0][idx_xyz[1]], rows[0][idx_xyz[2]]
            m.points.append(p0)
        return m

    arr.markers.append(line_strip(0, (1.0, 0.2, 0.2, 0.9), (0, 1, 2)))   # right (red)
    arr.markers.append(line_strip(1, (0.2, 0.6, 1.0, 0.9), (3, 4, 5)))   # left (blue)
    arr.markers.append(line_strip(2, (0.6, 0.6, 0.6, 0.5), (6, 7, 8)))   # center (gray)
    return arr


def build_wall_cloud(rows, frame_id, stamp, height_min=0.0, height_max=0.30, dz=0.05):
    """Sample dense wall points by stacking the CSV (x,y,z) along z up to a small height,
    so map_conversion's wall grid sees a solid wall column at every CSV sample."""
    points = []
    z_levels = np.arange(height_min, height_max + 1e-6, dz)
    for r in rows:
        # right bound column
        for dz_ in z_levels:
            points.append((r[0], r[1], r[2] + dz_, 1.0))
        # left bound column
        for dz_ in z_levels:
            points.append((r[3], r[4], r[5] + dz_, 1.0))
    fields = [
        PointField("x", 0,  PointField.FLOAT32, 1),
        PointField("y", 4,  PointField.FLOAT32, 1),
        PointField("z", 8,  PointField.FLOAT32, 1),
        PointField("intensity", 12, PointField.FLOAT32, 1),
    ]
    header = Header(frame_id=frame_id, stamp=stamp)
    return pc2.create_cloud(header, fields, points)


def main():
    rospy.init_node("bounds_publisher", anonymous=False)
    csv_path = rospy.get_param("~bounds_csv", "")
    frame_id = rospy.get_param("~frame_id", "map")
    publish_wall_cloud = rospy.get_param("~publish_wall_cloud", False)
    wall_h_min = rospy.get_param("~wall_height_min", 0.0)
    wall_h_max = rospy.get_param("~wall_height_max", 0.30)
    wall_dz    = rospy.get_param("~wall_height_step", 0.05)

    if not csv_path or not os.path.isfile(csv_path):
        rospy.logerr("[bounds_publisher] bounds_csv not found: '%s'", csv_path)
        sys.exit(1)

    rows = load_csv(csv_path)
    rospy.loginfo("[bounds_publisher] loaded %d rows from %s", len(rows), csv_path)

    stamp = rospy.Time.now()
    pub_mk = rospy.Publisher("/track_bounds/markers", MarkerArray, queue_size=1, latch=True)
    pub_mk.publish(build_marker_array(rows, frame_id, stamp))

    pub_pc = None
    if publish_wall_cloud:
        cloud = build_wall_cloud(rows, frame_id, stamp, wall_h_min, wall_h_max, wall_dz)
        pub_pc = rospy.Publisher("/track_bounds/wall_pcd", PointCloud2, queue_size=1, latch=True)
        pub_pc.publish(cloud)
        rospy.loginfo("[bounds_publisher] published wall pcd (%d cols × %d levels)",
                      2 * len(rows),
                      max(1, int(round((wall_h_max - wall_h_min) / wall_dz)) + 1))

    rospy.spin()


if __name__ == "__main__":
    try:
        main()
    except rospy.ROSInterruptException:
        pass
