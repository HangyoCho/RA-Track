#!/usr/bin/env python3
# Live top-down plot of the tracked opponent trajectory over the track WALLS.
#
# Draws:
#   • the track wall point cloud (gray, static)      — /wall_pcd, the real track
#     outline, so you see where the opponent is on the circuit.
#   • the rolling tracked-opponent (x,y) trajectory   — /tracking/obstacles
#     (line broken on track jumps so a re-acquired track doesn't draw a
#     teleport segment across the map).
#   • the current tracked point and the ego marker.
#
# Subscribes:
#   /tracking/obstacles        (f110_msgs/ObstacleArray)  — tracked opponent
#   /wall_pcd                  (sensor_msgs/PointCloud2)  — track walls
#   /solid_ros/base_odom        (nav_msgs/Odometry)        — ego (optional)
#
# Run standalone:  rosrun ra_track tracking_traj_plot.py
# Or auto-starts from detection_bag.launch (plot_traj:=true).

import math
import time
import random
import threading
from collections import deque

import rospy
import matplotlib
matplotlib.use("TkAgg")
import matplotlib.pyplot as plt
import matplotlib.animation as animation

from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from sensor_msgs import point_cloud2
try:
    from f110_msgs.msg import ObstacleArray
    HAVE_F110 = True
except Exception:
    HAVE_F110 = False


class TrajPlot:
    def __init__(self):
        self.window = float(rospy.get_param("~window_sec", 20.0))
        self.jump = float(rospy.get_param("~jump_break_m", 1.0))
        self.wall_max = int(rospy.get_param("~wall_max_pts", 12000))
        obs_topic = rospy.get_param("~obstacles_topic", "/tracking/obstacles")
        ego_topic = rospy.get_param("~ego_topic", "/solid_ros/base_odom")
        wall_topic = rospy.get_param("~wall_topic", "/wall_pcd")

        self.lock = threading.Lock()
        self.t = deque()
        self.tx = deque()
        self.ty = deque()
        self.cur = None        # (x, y)
        self.ego = None        # (x, y)
        self.wall_x = []
        self.wall_y = []
        self._wall_drawn = False
        self._cur_id = None

        rospy.Subscriber(ego_topic, Odometry, self.cb_ego, queue_size=20)
        if HAVE_F110:
            rospy.Subscriber(obs_topic, ObstacleArray, self.cb_obs, queue_size=20)
        else:
            rospy.logerr("[traj] f110_msgs not found — trajectory disabled")
        rospy.Subscriber(wall_topic, PointCloud2, self.cb_wall, queue_size=2)
        # walls are latched — grab once at startup so they always draw.
        try:
            self.cb_wall(rospy.wait_for_message(wall_topic, PointCloud2, timeout=8.0))
            rospy.loginfo("[traj] walls seeded: %d pts", len(self.wall_x))
        except Exception as e:
            rospy.logwarn("[traj] no wall cloud at startup (%s)", e)

        rospy.loginfo("[traj] plotting %s over %s", obs_topic, wall_topic)

    def _now(self):
        now = time.time()
        if not hasattr(self, "_t0") or self._t0 is None:
            self._t0 = now
        return now - self._t0

    def cb_wall(self, msg):
        pts = [(p[0], p[1]) for p in
               point_cloud2.read_points(msg, field_names=("x", "y"), skip_nans=True)]
        if len(pts) > self.wall_max:
            pts = random.sample(pts, self.wall_max)
        if pts:
            with self.lock:
                self.wall_x = [p[0] for p in pts]
                self.wall_y = [p[1] for p in pts]

    def cb_ego(self, msg):
        with self.lock:
            self.ego = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    def cb_obs(self, msg):
        if not msg.obstacles:
            return
        o = msg.obstacles[0]
        tr = self._now()
        with self.lock:
            if o.id != self._cur_id:
                self._cur_id = o.id
                self.t.clear(); self.tx.clear(); self.ty.clear()
            self.t.append(tr)
            self.tx.append(o.x_m)
            self.ty.append(o.y_m)
            self.cur = (o.x_m, o.y_m)
            while self.t and (self.t[-1] - self.t[0]) > self.window:
                self.t.popleft(); self.tx.popleft(); self.ty.popleft()

    def animate(self, _frame, ax, artists):
        with self.lock:
            wx, wy = list(self.wall_x), list(self.wall_y)
            tx, ty = list(self.tx), list(self.ty)
            cur, ego = self.cur, self.ego
        # draw the static wall cloud once, fix the view to the whole track.
        if wx and not self._wall_drawn:
            ax.scatter(wx, wy, s=1.0, c="0.65", alpha=0.5, linewidths=0,
                       label="track walls")
            ax.set_xlim(min(wx) - 1.5, max(wx) + 1.5)
            ax.set_ylim(min(wy) - 1.5, max(wy) + 1.5)
            ax.set_aspect("equal", adjustable="box")
            ax.legend(loc="upper right", fontsize=8)
            self._wall_drawn = True
        # break the trajectory line where the track jumps (re-acquisition).
        bx, by = [], []
        for i in range(len(tx)):
            if i > 0 and math.hypot(tx[i] - tx[i-1], ty[i] - ty[i-1]) > self.jump:
                bx.append(float("nan")); by.append(float("nan"))
            bx.append(tx[i]); by.append(ty[i])
        artists["traj"].set_data(bx, by)
        if cur:
            artists["cur"].set_data([cur[0]], [cur[1]])
        if ego:
            artists["ego"].set_data([ego[0]], [ego[1]])
        return tuple(artists.values())


def main():
    rospy.init_node("tracking_traj_plot", anonymous=True)
    node = TrajPlot()

    fig, ax = plt.subplots(figsize=(7, 7))
    try:
        fig.canvas.manager.set_window_title("RA-Track tracking")
    except Exception:
        pass
    ax.grid(True, alpha=0.3)
    ax.set_xlabel("x [m]"); ax.set_ylabel("y [m]")
    artists = {
        "traj": ax.plot([], [], "-", color="tab:red", lw=2.0, alpha=0.9,
                        label="tracked opponent")[0],
        "cur":  ax.plot([], [], "o", color="tab:red", ms=9, label="current")[0],
        "ego":  ax.plot([], [], "^", color="tab:blue", ms=9, label="ego")[0],
    }
    ax.legend(loc="upper right", fontsize=8)

    _ani = animation.FuncAnimation(
        fig, node.animate, fargs=(ax, artists), interval=80, blit=False)

    timer = fig.canvas.new_timer(interval=200)
    timer.add_callback(lambda: rospy.is_shutdown() and plt.close(fig))
    timer.start()

    plt.tight_layout()
    plt.show()


if __name__ == "__main__":
    try:
        main()
    except rospy.ROSInterruptException:
        pass
