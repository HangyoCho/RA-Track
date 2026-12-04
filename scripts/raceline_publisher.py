#!/usr/bin/env python3
"""
Load a raceline JSON file (F1Tenth global_waypoints.json format) and publish
it on /global_waypoints as f110_msgs/WpntArray, latched.

Used when the bag's recorded /global_waypoints message has an old md5 that
does not match the current f110_msgs/Wpnt.msg (e.g. z_m / mu_rad fields
were added later). This bypasses the md5 mismatch entirely by republishing
through the local message definition.
"""
import json
import os
import sys

import rospy
from f110_msgs.msg import Wpnt, WpntArray


def main():
    rospy.init_node("raceline_publisher", anonymous=False)
    raceline_json = rospy.get_param("~raceline_json", "")
    raceline_key  = rospy.get_param("~raceline_key", "global_traj_wpnts_iqp")
    topic         = rospy.get_param("~topic", "/global_waypoints")
    frame_id      = rospy.get_param("~frame_id", "map")

    if not raceline_json or not os.path.isfile(raceline_json):
        rospy.logerr("[raceline_publisher] raceline_json not found: '%s'", raceline_json)
        sys.exit(1)

    with open(raceline_json, "r") as f:
        doc = json.load(f)
    if raceline_key not in doc or "wpnts" not in doc[raceline_key]:
        rospy.logerr("[raceline_publisher] JSON missing key '%s.wpnts'", raceline_key)
        sys.exit(1)

    rows = doc[raceline_key]["wpnts"]
    msg = WpntArray()
    msg.header.frame_id = frame_id
    msg.header.stamp = rospy.Time.now()
    for i, r in enumerate(rows):
        w = Wpnt()
        w.id           = int(r.get("id", i))
        w.s_m          = float(r.get("s_m", 0.0))
        w.d_m          = float(r.get("d_m", 0.0))
        w.x_m          = float(r.get("x_m", 0.0))
        w.y_m          = float(r.get("y_m", 0.0))
        w.z_m          = float(r.get("z_m", 0.0))      # added field on local msg
        w.d_right      = float(r.get("d_right", 0.0))
        w.d_left       = float(r.get("d_left", 0.0))
        w.psi_rad      = float(r.get("psi_rad", 0.0))
        w.kappa_radpm  = float(r.get("kappa_radpm", 0.0))
        w.vx_mps       = float(r.get("vx_mps", 0.0))
        w.ax_mps2      = float(r.get("ax_mps2", 0.0))
        w.mu_rad       = float(r.get("mu_rad", 0.0))   # added field on local msg
        msg.wpnts.append(w)

    pub = rospy.Publisher(topic, WpntArray, queue_size=1, latch=True)
    pub.publish(msg)
    rospy.loginfo("[raceline_publisher] published %d wpnts to %s (latched, frame=%s)",
                  len(msg.wpnts), topic, frame_id)
    rospy.spin()


if __name__ == "__main__":
    try:
        main()
    except rospy.ROSInterruptException:
        pass
