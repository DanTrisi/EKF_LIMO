#!/usr/bin/env python3
"""Collect the three trajectories as nav_msgs/Path, all in frame "map", for RViz:

- /odom_path      raw /odom poses
- /gmapping_path  pose of base_link in map, read from tf (GMapping), once per scan
- /ekf_path       /ekf_pose published by kalman_node

Param ~publish_odom_tf (default false): also publish the tf odom -> base_link from /odom.
Needed with the bag (it has no such tf) because GMapping uses it; on the LIMO it is
already published by the robot.
If the time goes back (bag in loop) the paths are cleared.
"""
import rospy
import tf2_ros
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import LaserScan

odom_path = Path()
gmapping_path = Path()
ekf_path = Path()
last_stamp = 0.0   # [s] time of the last /odom message


def check_loop(stamp):
    """Clear the paths when the time goes back (bag restarted)."""
    global last_stamp
    stamp = stamp.to_sec()
    if stamp < last_stamp - 1.0:
        odom_path.poses = []
        gmapping_path.poses = []
        ekf_path.poses = []
    last_stamp = stamp


def odom_cb(msg):
    check_loop(msg.header.stamp)

    if publish_odom_tf:
        t = TransformStamped()
        t.header = msg.header                  # parent: odom
        t.child_frame_id = msg.child_frame_id  # child: base_link
        t.transform.translation.x = msg.pose.pose.position.x
        t.transform.translation.y = msg.pose.pose.position.y
        t.transform.translation.z = msg.pose.pose.position.z
        t.transform.rotation = msg.pose.pose.orientation
        tf_broadcaster.sendTransform(t)

    p = PoseStamped()
    p.header.stamp = msg.header.stamp
    p.header.frame_id = "map"
    p.pose = msg.pose.pose
    odom_path.poses.append(p)
    if len(odom_path.poses) % 10 == 0:         # 50 Hz -> publish at 5 Hz
        odom_path.header.stamp = msg.header.stamp
        odom_path_pub.publish(odom_path)


def scan_cb(msg):
    try:
        t = tf_buffer.lookup_transform("map", "base_link", rospy.Time(0))
    except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
            tf2_ros.ExtrapolationException):
        return                                 # GMapping not ready yet
    p = PoseStamped()
    p.header = t.header
    p.pose.position.x = t.transform.translation.x
    p.pose.position.y = t.transform.translation.y
    p.pose.orientation = t.transform.rotation
    gmapping_path.poses.append(p)
    gmapping_path.header.stamp = p.header.stamp
    gmapping_path_pub.publish(gmapping_path)


def ekf_cb(msg):
    ekf_path.poses.append(msg)
    ekf_path.header.stamp = msg.header.stamp
    ekf_path_pub.publish(ekf_path)


if __name__ == "__main__":
    rospy.init_node("trajectories")
    publish_odom_tf = rospy.get_param("~publish_odom_tf", False)

    odom_path.header.frame_id = "map"
    gmapping_path.header.frame_id = "map"
    ekf_path.header.frame_id = "map"

    tf_buffer = tf2_ros.Buffer()
    tf_listener = tf2_ros.TransformListener(tf_buffer)
    tf_broadcaster = tf2_ros.TransformBroadcaster()

    odom_path_pub = rospy.Publisher("odom_path", Path, queue_size=1)
    gmapping_path_pub = rospy.Publisher("gmapping_path", Path, queue_size=1)
    ekf_path_pub = rospy.Publisher("ekf_path", Path, queue_size=1)

    rospy.Subscriber("odom", Odometry, odom_cb, queue_size=50)
    rospy.Subscriber("scan", LaserScan, scan_cb, queue_size=10)
    rospy.Subscriber("ekf_pose", PoseStamped, ekf_cb, queue_size=10)

    rospy.spin()
