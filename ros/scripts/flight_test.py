#!/usr/bin/env python3
"""Exercise the RViz wire protocol against the running, isolated ROS graph."""
import math
import statistics
import sys
import time
from collections import Counter

import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from quadrotor_msgs.msg import PositionCommand, SO3Command
from sensor_msgs.msg import Image, PointCloud2
from std_msgs.msg import Float32
from visualization_msgs.msg import Marker, MarkerArray
import struct


def xyz(p):
    return (p.x, p.y, p.z)


def norm(p):
    return math.sqrt(sum(x*x for x in p))


def distance(a, b):
    return norm([x-y for x, y in zip(a, b)])


class Flight:
    def __init__(self):
        self.patrols = {}
        self.returns = {}
        self.moving = []
        self.pose = None
        self.speed = self.peak = 0.
        self.cmd = None
        self.hud = ""
        self.minimum = self.leg_min = math.inf
        self.times = []
        self.count = Counter()
        self.failed = None
        self.pub = rospy.Publisher("/move_base_simple/goal", PoseStamped, queue_size=1)
        self.subs = [
            rospy.Subscriber(topic, cls, self.receive, key, queue_size=50, tcp_nodelay=True)
            for key, topic, cls in [
                ("odom", "/odom_world", Odometry), ("cmd", "/planning/pos_cmd", PositionCommand),
                ("so3", "/so3_cmd", SO3Command), ("clear", "/hl_sim/min_clearance", Float32),
                ("cost", "/hl_planner/compute_us", Float32), ("hud", "/hl_planner/hud_text", Marker),
                ("lidar", "/hl_sim/lidar_cloud", PointCloud2), ("depth", "/hl_sim/depth_image", Image)]]

    def receive(self, m, key):
        self.count[key] += 1
        if key=="patrols":
            shape = Marker.CYLINDER if self.cylinders else Marker.SPHERE
            if len(m.markers) != 2*self.num_dynamic:
                self.failed = "Incorrect patrol count"
                return
            for body, arrow in zip(m.markers[::2], m.markers[1::2]):
                if (body.type != shape or arrow.type != Marker.ARROW or len(arrow.points) != 2
                        or abs(distance(*map(xyz, arrow.points))-self.dyn_speed) > 1e-5
                        or distance(xyz(body.scale), (.8, .8, 8. if self.cylinders else .8)) > 1e-5
                        or (self.cylinders and abs(body.pose.position.z-4.) > 1e-5)):
                    self.failed = "Incorrect patrol geometry or velocity"
                    return
            p=xyz(m.markers[0].pose.position)
            self.moving.append(p)
            self.patrols[m.markers[0].header.stamp.to_nsec()]=p
        elif key in ("lidar","depth") and self.pose and self.patrols and self.cmd and not self.cmd.trajectory_id:
            self.returns[(key,m.header.stamp.to_nsec())]=m
        if key == "odom":
            self.pose = xyz(m.pose.pose.position)
            self.speed = norm(xyz(m.twist.twist.linear))
            self.peak = max(self.peak, self.speed)
            if not math.isfinite(self.speed + sum(self.pose)):
                self.failed = "nonfinite odometry"
        elif key == "cmd":
            self.cmd = m
            if not all(math.isfinite(x) for x in xyz(m.position)+xyz(m.velocity)+xyz(m.acceleration)+(m.yaw, m.yaw_dot)):
                self.failed = "nonfinite command"
        elif key == "clear":
            self.leg_min = min(self.leg_min, m.data)
            self.minimum = min(self.minimum, m.data)
            if not m.data > 0:
                self.failed = "collision or invalid clearance"
        elif key == "cost":
            self.times.append(m.data)
        elif key == "hud":
            self.hud = m.text
        elif key == "depth" and (m.width, m.height, m.encoding, m.step) != (160, 90, "32FC1", 640):
            self.failed = "incorrect depth contract"
        elif key == "lidar" and (m.header.frame_id != "world" or m.width*m.height > 5220):
            self.failed = "incorrect lidar frame or ray count"

    def wait(self, condition, timeout, label):
        start = time.monotonic()
        while not rospy.is_shutdown():
            if self.failed:
                raise RuntimeError(self.failed + " " + str(self.pose))
            if condition():
                return time.monotonic() - start
            if time.monotonic()-start > timeout:
                raise RuntimeError("Timeout " + label + " " + str(self.pose) + " " + self.hud)
            time.sleep(.01)
        raise RuntimeError("ROS shut down")

    def click(self, goal):
        old_id = self.cmd.trajectory_id
        m = PoseStamped()
        m.header.frame_id = "world"
        m.header.stamp = rospy.Time.now()
        m.pose.position.x, m.pose.position.y = goal
        m.pose.orientation.w = 1.
        self.leg_min = math.inf
        start = time.monotonic()
        self.pub.publish(m)
        latency = self.wait(lambda: self.cmd.trajectory_id > old_id, 2, "goal acceptance")
        print("CLICK", goal, "response_ms=%.1f" % (1000*latency), flush=True)
        return start

    def fly(self, goal, hover=.6):
        t = self.click(goal)
        target = (*goal, 2.)
        self.wait(lambda: self.cmd.trajectory_flag == PositionCommand.TRAJECTORY_STATUS_COMPLETED
                  and distance(self.pose, target) <= .5 and self.speed < .21, 35, "arrival")
        arrival = time.monotonic()-t
        peak_error = 0.
        until = time.monotonic()+hover
        while time.monotonic() < until:
            peak_error = max(peak_error, distance(self.pose, target))
            if peak_error > .5 or self.speed > .45 or self.failed:
                raise RuntimeError("unstable hold or collision " + str(self.pose))
            time.sleep(.01)
        print("REACHED", goal, "time=%.2fs margin=%.3fm hold=%.1fs max_error=%.3fm end_speed=%.3fm/s"
              % (arrival, self.leg_min, hover, peak_error, self.speed), flush=True)

    def check_dynamic(self):
        # During hover, compare actual first returns with the moving
        # surface at the matching simulation stamp in both instruments.
        hits = Counter()
        for (kind, stamp), m in list(self.returns.items()):
            p = self.patrols.get(stamp)
            if p is None:
                continue
            if self.cylinders:
                p=p[:2]
            if kind=="lidar":
                for i in range(0,len(m.data),m.point_step):
                    if abs(distance(struct.unpack_from("<fff",m.data,i),p)-.4)<.0001:
                        hits[kind]+=1
            else:
                u=round(80-80*p[1]/p[0])
                if 0<=u<160:
                    for row in ([15, 45, 65] if self.cylinders else [45]):
                        d=struct.unpack_from("<f",m.data,row*m.step+u*4)[0]
                        if abs(distance((d,d*(80-u)/80.,2.),p)-.4)<.02 and d<p[0]:
                            hits[kind]+=1
                            hits[row]+=1
        print("Patrol surface hits",dict(hits))
        assert hits["lidar"]>=5 and hits["depth"]>=3
        if self.cylinders:
            assert min(hits[row] for row in (15, 45, 65)) >= 3
        assert distance(self.moving[0],self.moving[-1])>.2

    def run(self, policy, world, mode="static"):
        if mode=="dynamic":
            self.cylinders=policy.startswith("dynamic_")
            self.num_dynamic=rospy.get_param("/hl_sim_world/num_dynamic")
            self.dyn_speed=rospy.get_param("/hl_sim_world/dyn_speed")
            self.subs.append(rospy.Subscriber("/hl_sim/dynamic_obstacles", MarkerArray,
                                              self.receive,"patrols",queue_size=5))
        keys = ["cmd", "clear", "odom", "depth", "lidar", "so3"]
        self.wait(lambda: self.pub.get_num_connections() and min(self.count[k] for k in keys) > 10
                  and policy in self.hud and "HOVER" in self.hud, 25, "startup")
        if distance(self.pose, (0, 0, 2)) > .1 or self.speed > .1:
            raise RuntimeError("unstable spawn")
        before = self.count.copy()
        t = time.monotonic()
        if mode=="dynamic":
            self.wait(lambda: len(self.moving)>20, 4, "moving markers")
            self.check_dynamic()
            if self.cylinders:
                # Start at the same patrol phase regardless of ROS startup latency.
                self.wait(lambda: self.moving[-1][1] >= -1.6 + 1.2*self.dyn_speed,
                          3, "cross-traffic phase")
                self.click((14, 7))
                self.wait(lambda: self.speed > 1. and distance(self.pose, (0, 0, 2)) > .5,
                          8, "takeoff before retarget")
                print("RETARGET at", tuple(round(x, 2) for x in self.pose), flush=True)
            self.fly((6, 2) if self.cylinders else (8, 0), 1.)
        elif policy.endswith("perf") and world == "forest":
            self.fly((14, 7), 2.)
            self.fly((7, -9), 1.)
            if policy == "lidar_perf":
                self.click((0, 0))
                self.wait(lambda: self.speed > 2. and distance(self.pose, (7, -9, 2)) > 2., 6, "takeoff")
                print("RETARGET at", tuple(round(x, 2) for x in self.pose),
                      "speed=%.2fm/s" % self.speed, flush=True)
                self.fly((-6, -12), 2.)
        else:
            self.fly((6, 2) if world == "forest" else (8, 0), 1.)
        dt = time.monotonic()-t
        rates = {k: round((self.count[k]-before[k])/dt, 1) for k in keys}
        if min(rates[k] for k in ("cmd", "clear", "lidar", "depth")) < 45 or not self.times:
            raise RuntimeError("missing data or low publish rate " + str(rates))
        times = sorted(self.times)
        print("PASS", policy, world,
              "min_margin=%.3fm peak=%.2fm/s compute_us mean=%.1f p95=%.1f max=%.1f"
              % (self.minimum, self.peak, statistics.mean(times), times[int(.95*len(times))], times[-1]),
              "Hz", rates, flush=True)


if __name__ == "__main__":
    rospy.init_node("hl_flight_test", anonymous=True)
    Flight().run(*sys.argv[1:4])
