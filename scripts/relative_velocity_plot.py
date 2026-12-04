#!/usr/bin/env python3
# Live plot of ego vs opponent speed and their relative velocity.
#
#   ego speed       = |base_odom.twist.linear|           (my car)
#   opp speed       = hypot(obstacle.vs, obstacle.vd)    (tracked opponent)
#   relative speed  = opp_speed - ego_speed              (>0 opp pulling away,
#                                                          <0 I'm closing in;
#                                                          ~0 steady trailing)
#
# Subscribes:
#   /tracking/obstacles      (f110_msgs/ObstacleArray)   — opponent
#   /solid_ros/base_odom      (nav_msgs/Odometry)         — ego
# Topics overridable via ~obstacles_topic / ~ego_topic params.
#
# Run standalone:  rosrun ra_track relative_velocity_plot.py
# Or it auto-starts from detection_bag.launch (plot_rel_vel:=true, default).

import math
import time
import threading
from collections import deque

import rospy
import matplotlib
matplotlib.use("TkAgg")  # interactive backend; falls back below if unavailable
import matplotlib.pyplot as plt
import matplotlib.animation as animation

from nav_msgs.msg import Odometry
try:
    from f110_msgs.msg import ObstacleArray
    HAVE_F110 = True
except Exception:
    HAVE_F110 = False


class RelVelPlot:
    def __init__(self):
        self.window = float(rospy.get_param("~window_sec", 30.0))
        obs_topic = rospy.get_param("~obstacles_topic", "/tracking/obstacles")
        ego_topic = rospy.get_param("~ego_topic", "/solid_ros/base_odom")

        self.lock = threading.Lock()
        self.t0 = None
        # (t, ego, opp, rel)
        self.t = deque()
        self.ego = deque()
        self.opp = deque()
        self.rel = deque()
        self._ego_v = 0.0

        rospy.Subscriber(ego_topic, Odometry, self.cb_ego, queue_size=20)
        if HAVE_F110:
            rospy.Subscriber(obs_topic, ObstacleArray, self.cb_obs, queue_size=20)
        else:
            rospy.logerr("[rel-vel] f110_msgs not found — opponent speed disabled")

        rospy.loginfo("[rel-vel] plotting %s (opp) vs %s (ego)", obs_topic, ego_topic)

    def _now(self, _stamp):
        # WALL clock, not the message stamp. The bag plays with -l (loop), so
        # the sim clock jumps backwards every loop; a stamp-based axis would go
        # negative and break the rolling window. Wall time is monotonic, so the
        # plot just keeps scrolling seamlessly across loops (continue, not
        # reset). The opponent/ego data is plotted as it arrives.
        now = time.time()
        if self.t0 is None:
            self.t0 = now
        return now - self.t0

    def cb_ego(self, msg):
        v = math.hypot(msg.twist.twist.linear.x, msg.twist.twist.linear.y)
        with self.lock:
            self._ego_v = v

    def cb_obs(self, msg):
        if not msg.obstacles:
            return
        # closest opponent to ego frame origin isn't known here; use the first
        # (single-target mode publishes one). Speed = Frenet vs/vd magnitude.
        o = msg.obstacles[0]
        opp = math.hypot(o.vs, o.vd)
        tr = self._now(msg.header.stamp)
        with self.lock:
            ego = self._ego_v
            self.t.append(tr)
            self.ego.append(ego)
            self.opp.append(opp)
            self.rel.append(opp - ego)
            while self.t and (self.t[-1] - self.t[0]) > self.window:
                self.t.popleft(); self.ego.popleft()
                self.opp.popleft(); self.rel.popleft()

    def animate(self, _frame, ax, lines):
        with self.lock:
            t = list(self.t); ego = list(self.ego)
            opp = list(self.opp); rel = list(self.rel)
        lines["ego"].set_data(t, ego)
        lines["opp"].set_data(t, opp)
        lines["rel"].set_data(t, rel)
        if t:
            ax.set_xlim(max(0, t[-1] - self.window), max(self.window, t[-1]))
            allv = ego + opp + rel
            lo, hi = min(allv + [0.0]), max(allv + [1.0])
            ax.set_ylim(lo - 0.5, hi + 0.5)
            ax.set_title("ego=%.2f  opp=%.2f  rel=%+.2f m/s" %
                         (ego[-1], opp[-1], rel[-1]))
        return tuple(lines.values())


def main():
    rospy.init_node("relative_velocity_plot", anonymous=True)
    node = RelVelPlot()

    fig, ax = plt.subplots(figsize=(9, 4))
    ax.grid(True, alpha=0.3)
    ax.axhline(0.0, color="k", lw=0.6)
    ax.set_xlabel("t [s]")
    ax.set_ylabel("speed [m/s]")
    lines = {
        "ego": ax.plot([], [], label="ego |v|", color="tab:blue")[0],
        "opp": ax.plot([], [], label="opponent |v|", color="tab:red")[0],
        "rel": ax.plot([], [], label="relative (opp-ego)", color="tab:green", lw=2)[0],
    }
    ax.legend(loc="upper left")

    # keep a ref so the animation isn't garbage-collected
    _ani = animation.FuncAnimation(
        fig, node.animate, fargs=(ax, lines), interval=100, blit=False)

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
