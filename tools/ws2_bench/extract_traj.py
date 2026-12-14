"""Dump GT + EKF-estimate position series from an episode bag to JSON, for the Fig. 6
GT-vs-EKF trajectory plot. Runs inside a ROS container (needs message types to
deserialize), like pose_divergence.py. Prints {gt:[[t,x,y,z]...], est:[[...]...]}."""
import json
import sys
from pathlib import Path

import rosbag2_py
from rclpy.serialization import deserialize_message
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry

GT = '/ws2/ground_truth/pose'
EST = '/robot_1/odometry_conversion/odometry'


def stamp(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


def read(bagdir):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=str(bagdir), storage_id='mcap'),
           rosbag2_py.ConverterOptions('', ''))
    r.set_filter(rosbag2_py.StorageFilter(topics=[GT, EST]))
    gt, est = [], []
    while r.has_next():
        topic, data, _ = r.read_next()
        if topic == GT:
            m = deserialize_message(data, PoseStamped); p = m.pose.position
            gt.append([stamp(m.header), p.x, p.y, p.z])
        elif topic == EST:
            m = deserialize_message(data, Odometry); p = m.pose.pose.position
            est.append([stamp(m.header), p.x, p.y, p.z])
    gt.sort(); est.sort()
    return {'gt': gt, 'est': est}


if __name__ == '__main__':
    print(json.dumps(read(Path(sys.argv[1]))))
