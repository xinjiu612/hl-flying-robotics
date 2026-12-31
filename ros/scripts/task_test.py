#!/usr/bin/env python3
"""End-to-end checks through the ROS wire protocol on a private master."""
import json
import math
import statistics
import sys
import time
from collections import defaultdict

import rospy
from geometry_msgs.msg import PoseStamped
from hl_common.msg import TrackEstimate
from nav_msgs.msg import Odometry
from quadrotor_msgs.msg import PositionCommand
from std_msgs.msg import Float32, String, Empty
from visualization_msgs.msg import Marker, MarkerArray


def xyz(p):
    return (p.x, p.y, p.z)


def dist(p, q):
    return math.sqrt(sum((x-y)**2 for x, y in zip(p, q)))


class Probe:
    def __init__(self, package):
        self.prefix = "/" + package + "/"
        self.latest = {}
        self.count = defaultdict(int)
        self.times = []
        self.clearance = math.inf
        self.subs = []
        self.watch("compute_us", Float32)
        self.watch("hud_text", Marker)
        self.watch("/odom_visualization/robot", Marker)

    def watch(self, key, cls):
        def receive(m):
            self.latest[key] = m
            self.count[key] += 1
            if key == "compute_us":
                self.times.append(m.data)
            if key == "/hl_sim/min_clearance":
                self.clearance = min(self.clearance, m.data)
        self.subs.append(rospy.Subscriber(key if key.startswith("/") else self.prefix+key,
                                          cls, receive, queue_size=50, tcp_nodelay=True))

    def wait(self, test, timeout):
        start = time.monotonic()
        while not test():
            if rospy.is_shutdown() or time.monotonic()-start > timeout:
                raise RuntimeError("Timeout or shutdown " + str(dict(self.count)))
            time.sleep(.01)

    def tracking(self, family, duration):
        for key in ["target_marker", "target_path", "sightline", "fov_frustum", "flight_path"]:
            self.watch(key, Marker)
        self.watch("estimate", TrackEstimate)
        self.watch("/planning/pos_cmd", PositionCommand)
        self.watch("/hl_sim/min_clearance", Float32)
        self.watch("/odom_world", Odometry)
        goal = rospy.Publisher("/move_base_simple/goal", PoseStamped, queue_size=1)
        self.wait(lambda: len(self.times) >= 10 and "sightline" in self.latest and
                  "/odom_world" in self.latest and "estimate" in self.latest, 25)
        start = time.monotonic()
        cmd = self.count["/planning/pos_cmd"]
        pos = xyz(self.latest["/odom_world"].pose.pose.position)
        first = xyz(self.latest["target_marker"].pose.position)
        if family == "interactive":
            self.wait(lambda: goal.get_num_connections() > 0, 3)
            m = PoseStamped()
            m.header.frame_id = "world"
            m.header.stamp = rospy.Time.now()
            m.pose.orientation.w = 1
            m.pose.position.x, m.pose.position.y = 7, 5
            goal.publish(m)
        ranges, visible, updated = [], [], []
        last = -1
        blocked = recovered = hits = 0
        pending = False
        altitude = []
        while time.monotonic()-start < duration:
            if self.latest["estimate"].tick != last:
                e = self.latest["estimate"]
                last = e.tick
                if e.valid:
                    assert e.age_s >= .03999
                updated.append(e.updated)
                line = self.latest["sightline"]
                ranges.append(dist(*map(xyz, line.points)))
                visible.append(line.color.g > .9)
                if line.color.g < .2:
                    blocked += 1
                    pending = True
                elif pending and visible[-1] and e.updated:
                    recovered += 1
                    pending = False
                hits += len(e.lidar_hits)
                altitude.append(line.points[1].z)
            time.sleep(.004)
        dt = time.monotonic()-start
        rate = (self.count["/planning/pos_cmd"]-cmd)/dt
        final = xyz(self.latest["target_marker"].pose.position)
        flight = dist(pos, xyz(self.latest["/odom_world"].pose.pose.position))
        vis = statistics.mean(visible)
        mean = statistics.mean(ranges)
        print(f"{family} t={dt:.2f}s visible={vis:.2%} updated={statistics.mean(updated):.2%} "
              f"blocked_frames={blocked} recoveries={recovered} hits={hits} dz={max(altitude)-min(altitude):.2f}m "
              f"mean_range={mean:.3f}m min_margin={self.clearance:.3f}m "
              f"mean_compute={statistics.mean(self.times):.2f}us cmd={rate:.1f}Hz "
              f"aircraft_displacement={flight:.2f}m target_displacement={dist(first,final):.2f}m")
        assert rospy.get_param(self.prefix+"target_mode") == family
        if family == "agile_evader":
            assert hits > 0 and max(altitude)-min(altitude) > .25
            if rospy.get_param(self.prefix+"map_type") == "walls":
                assert blocked > 0 and recovered > 0 and not pending
        assert rate >= 45 and 0 < self.clearance < math.inf and flight > 1
        assert "CLEAR" in self.latest["hud_text"].text
        assert len(self.latest["fov_frustum"].points) == 16
        assert self.count["/odom_visualization/robot"] and self.count["target_path"] and self.count["flight_path"]
        if family == "interactive":
            assert dist(final, (7,5,2)) < .1 and dist(first,final) > 5 and vis >= .95
        else:
            assert vis >= .95 and 2.5 <= mean <= 3.7 and statistics.mean(updated) >= .90

    def racing(self, track, laps):
        self.watch("gates", MarkerArray)
        self.watch("status", String)
        self.watch("odom", Odometry)
        self.watch("traj_ribbon", Marker)
        self.wait(lambda: "gates" in self.latest and "odom" in self.latest, 10)
        markers = self.latest["gates"].markers
        assert all(m.header.frame_id == "world" for m in markers)
        gates = [m for m in markers if m.ns == "frames"]
        labels = [m for m in markers if m.ns == "gate_index"]
        preview, = [m for m in markers if m.ns == "centerline"]
        policy = rospy.get_param(self.prefix+"policy")
        stress = rospy.get_param(self.prefix+"stress")
        random_track = rospy.get_param(self.prefix+"track_type") == "random"
        if random_track:
            row = json.loads(rospy.get_param(self.prefix+"generated"))
            assert row["family"] == track and row["seed"] == rospy.get_param(self.prefix+"track_seed") % 2**32
            count = len(row["gates"])
            assert 7 <= count <= 14
        else:
            count = 11
        assert len(gates) == 4*count and all(m.type == Marker.CUBE for m in gates)
        assert [m.text for m in labels] == [str(i+1) for i in range(count)]
        assert all(m.type == Marker.TEXT_VIEW_FACING for m in labels)
        assert preview.type == Marker.LINE_STRIP and len(preview.points) == count+1
        assert xyz(preview.points[0]) == xyz(preview.points[-1])
        assert sum(m.color.g == 1 and m.color.r < .3 and m.color.b < .2 for m in gates) == 4
        for i in range(count):
            bars = gates[4*i:4*i+4]
            pos = tuple(statistics.mean(a) for a in zip(*(xyz(m.pose.position) for m in bars)))
            assert dist(pos, xyz(preview.points[i])) < 1e-5
            assert dist(pos[:2], xyz(labels[i].pose.position)[:2]) < 1e-5
            assert labels[i].pose.position.z > pos[2]+1.35
            if random_track:
                x,y,z,yaw = row["gates"][i]
                assert dist(pos, (y,x,-z)) < 1e-4
                q = bars[0].pose.orientation
                assert abs(math.cos(2*math.atan2(q.z,q.w) + yaw - math.pi/2) - 1) < 1e-5
        center = xyz(preview.points[0])
        change = dist(center, (-25,14,1.47))
        assert change < .001 if track=="official" else change > .001
        assert center[2] > 0
        if track == "rotated":
            reset = rospy.Publisher("/hl_racing/reset", Empty, queue_size=1)
            self.wait(lambda: reset.get_num_connections() > 0 and "traj_ribbon" in self.latest, 3)
            before_reset = self.count["status"]
            reset.publish(Empty())
            self.wait(lambda: self.count["status"] > before_reset, 2)
        self.wait(lambda: "status" in self.latest and self.latest["status"].data != "running", 45)
        status = self.latest["status"].data
        print(f"{policy} {track} stress={stress} {status} mean_compute={statistics.mean(self.times):.2f}us "
              f"gate1_ENU={tuple(round(x,3) for x in center)}")
        assert status.startswith(f"finish gates={count*laps} ")
        self.wait(lambda: "finish" in self.latest["hud_text"].text, .2)
        seconds = float(status.split("time=")[1].split()[0])
        # Status and the much larger ribbon arrive on independent connections.
        self.wait(lambda: "traj_ribbon" in self.latest and
                  len(self.latest["traj_ribbon"].points) == round(seconds*100)+1, 2)
        ribbon = self.latest["traj_ribbon"]
        assert len(ribbon.points) == len(ribbon.colors) == round(seconds*100)+1
        assert min(p.z for p in ribbon.points) > -.2
        assert max(p.z for p in ribbon.points) > max(p.z for p in preview.points)-.4
        assert any(c.g > .9 or c.r > .9 for c in ribbon.colors)
        assert all(math.isfinite(v) for p in ribbon.points for v in xyz(p))
        assert self.count["/odom_visualization/robot"] > 50
        q = self.latest["odom"].pose.pose.orientation
        assert abs(sum(v*v for v in (*xyz(q),q.w))-1)<1e-4
        assert self.count["odom"] > 100 and float(status.split("min_margin=")[1]) > 0
        if not random_track and policy != "racing_compact":
            assert any(c.r > .99 and c.g < .1 for c in ribbon.colors)
        if track == "official" and laps == 3:
            if policy == "racing_perf" and not stress:
                assert 21 < seconds < 24
            else:
                assert 20 < seconds < 45


if __name__ == "__main__":
    package, mode, duration = sys.argv[1:4]
    rospy.init_node("hl_task_test", anonymous=True)
    probe = Probe(package)
    if package == "hl_tracking":
        probe.tracking(mode, float(duration))
    else:
        probe.racing(mode, int(duration))
    print("PASS", package, mode)
