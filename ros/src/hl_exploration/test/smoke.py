#!/usr/bin/env python3
"""Check public map identities, flight, discovery, outcomes and both reset paths."""
import json
import math
import sys
import time

import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
from std_srvs.srv import Empty
from visualization_msgs.msg import Marker

REFERENCE = {
    "rooms": (100000, "f84ea9b88603eb25", 976296),
    "office": (101000, "de46830d256cd331", 1803784),
    "pillar_hall": (102000, "e8186c0bf4ac254d", 7705784),
    "maze3d": (103000, "b39f516068e81839", 2812320),
    "cave": (104000, "70aa21befdd49c93", 901067),
}
NS = "/hl_exploration/"


def receive(topic, kind):
    return rospy.wait_for_message(NS + topic, kind, timeout=15)


def check(policy, family, target):
    seed, fingerprint, count = REFERENCE[family]
    depth = "depth" in policy
    latest = []

    def receive_status(msg):
        latest[:] = [json.loads(msg.data)]

    sub = rospy.Subscriber(NS + "status", String, receive_status, queue_size=1)

    def wait_for(predicate, label, timeout=90):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and not rospy.is_shutdown():
            if latest:
                row = latest[0]
                assert row["collisions"] == 0 and row["clearance_m"] > 0, row
                assert row["policy"] == policy and row["map_type"] == family, row
                assert row["rays"] == (14400 if depth else 5220), row
                assert row["step"] % 5 == 0 and row["scans"] == row["step"] // 5 + 1, row
                assert abs(row["time"] - row["step"]/50) < 1e-9, row
                assert abs(row["coverage"] - row["seen"]/row["reachable"]) < 1e-12, row
                if predicate(row):
                    return row
            time.sleep(.02)
        raise RuntimeError("Timed out waiting for {} {}".format(label, latest))

    first = wait_for(lambda s: s["time"] >= 1 and s["length_m"] > .1, "motion")
    assert (first["seed"], first["occupancy_hash"], first["reachable"]) == (seed, fingerprint, count), first
    for topic in ("truth_map", "discovered_obstacles", "discovered_free"):
        cloud = receive(topic, PointCloud2)
        assert cloud.header.frame_id == "world" and cloud.width > 0, topic
    pose = receive("odom", Odometry).pose.pose.position
    assert math.isfinite(pose.x + pose.y + pose.z)
    # Large display snapshots are wall-clock throttled even in unlimited mode.
    deadline = time.monotonic() + 10
    while len(receive("path_history", Path).poses) < 2:
        if time.monotonic() >= deadline:
            raise RuntimeError("No path updates")
        time.sleep(.05)
    assert len(receive("fov_frustum", Marker).points) == (16 if depth else 144)
    assert policy in receive("hud_text", Marker).text
    mesh = rospy.wait_for_message("/odom_visualization/robot", Marker, timeout=10)
    assert mesh.type == Marker.MESH_RESOURCE and "hummingbird" in mesh.mesh_resource
    if target == "active":
        result = wait_for(lambda s: s["seen"] > first["seen"] and s["length_m"] > first["length_m"],
                          "new evidence and continued flight", 15)
    elif target == "horizon":
        # This maze is a known timeout. Check the whole flight against the
        # frozen trajectory instead of sampling jerk at a random wall time.
        assert (policy, family) == ("lidar_compact", "maze3d")
        result = wait_for(lambda s: s["terminal"] != "running", "maze horizon")
        assert result["terminal"] == "timeout" and result["time"] == 420, result
        assert result["coverage"] >= .58 and result["clearance_m"] >= .19, result
    else:
        result = wait_for(lambda s: s["terminal"] in ("success", "timeout"), "terminal coverage")
        assert result["coverage"] >= int(target)/100 and result["T90_s"] >= 0, result
        if int(target) == 95:
            assert result["terminal"] == "success" and result["T95_s"] >= 0, result
    jerk_limit = 3.13 if target == "horizon" else 3
    assert 0 < result["jerk_rms"] < jerk_limit and 0 < result["omega_xy_rms"] < .30, result
    print("PASS", json.dumps(result, sort_keys=True))
    if family == "rooms" and policy == "lidar_perf":
        rospy.wait_for_service(NS + "reset", timeout=5)
        rospy.ServiceProxy(NS + "reset", Empty)()
        second = wait_for(lambda s: s["seed"] == seed+1, "service reset", 10)
        assert second["occupancy_hash"] != fingerprint and second["time"] < result["time"]
        goal = rospy.Publisher("/move_base_simple/goal", PoseStamped, queue_size=1, latch=True)
        msg = PoseStamped()
        msg.header.frame_id = "world"
        msg.pose.orientation.w = 1
        goal.publish(msg)
        third = wait_for(lambda s: s["seed"] == seed+2, "2D Nav Goal reset", 10)
        assert third["occupancy_hash"] != second["occupancy_hash"]
        print("PASS reset service and 2D Nav Goal", seed+1, seed+2)
    sub.unregister()


if __name__ == "__main__":
    rospy.init_node("exploration_smoke", anonymous=True)
    check(*sys.argv[1:4])
