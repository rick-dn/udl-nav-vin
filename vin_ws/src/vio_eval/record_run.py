#!/usr/bin/env python3
"""
record_run.py - Records one run of an estimator for scoring afterwards

Start it after the estimator and before the flight, stop it with Ctrl-C after
landing. By default it records OpenVINS; --estimate-topic records any other
estimate instead (your fusion node, robot_localization, ArduPilot's own pose
on /mavros/local_position/odom), as long as it's a
geometry_msgs/PoseWithCovarianceStamped or nav_msgs/Odometry. Saves to
runs/eval/<name>/:

  estimate.tum       the estimate's pose
  ground_truth.tum   Gazebo pose (/sim/ground_truth/odom, or /vio/ground_truth/odom
                     on the older sim)
  estimate_cov.csv   its position and orientation variances
  events.csv         MAVROS armed / mode changes, for finding takeoff and landing

The .tum files are "t x y z qx qy qz qw". Times are sim time, read from the
message headers. Mode events are tagged with the latest ground truth time.

Usage: python3 record_run.py [--name square_01]
                             [--estimate-topic /mavros/local_position/odom]
"""

import argparse
import sys
import time
from pathlib import Path

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy,
                       qos_profile_sensor_data)

from geometry_msgs.msg import PoseWithCovarianceStamped
from mavros_msgs.msg import State
from nav_msgs.msg import Odometry

RUNS_DIR = Path(__file__).resolve().parents[3] / 'runs' / 'eval'
STATUS_PERIOD_S = 5.0


def stamp_to_sec(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def tum_line(t, pose):
    p, q = pose.position, pose.orientation
    return f'{t:.6f} {p.x:.6f} {p.y:.6f} {p.z:.6f} {q.x:.8f} {q.y:.8f} {q.z:.8f} {q.w:.8f}\n'


class RunRecorder(Node):
    def __init__(self, out_dir, estimate_topic):
        super().__init__('record_run')
        self.est_file = open(out_dir / 'estimate.tum', 'w')
        self.gt_file = open(out_dir / 'ground_truth.tum', 'w')
        self.cov_file = open(out_dir / 'estimate_cov.csv', 'w')
        self.events_file = open(out_dir / 'events.csv', 'w')
        self.cov_file.write('t,var_x,var_y,var_z,var_rx,var_ry,var_rz\n')
        self.events_file.write('t,armed,mode\n')

        self.num_est = 0
        self.num_gt = 0
        self.sim_now = 0.0
        self.last_state = None

        self.subscribe_estimate(estimate_topic)
        # D455 copy and older sim name the ground truth differently; only one is live
        self.create_subscription(Odometry, '/sim/ground_truth/odom', self.on_ground_truth, 50)
        self.create_subscription(Odometry, '/vio/ground_truth/odom', self.on_ground_truth, 50)

        # Matches the MAVROS publisher, same as mavros_adapter.py
        state_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )
        self.create_subscription(State, '/mavros/state', self.on_state, state_qos)

        self.create_timer(STATUS_PERIOD_S, self.on_status)
        self.get_logger().info(f'recording to {out_dir}')

    def subscribe_estimate(self, topic):
        """Subscribe to the estimate, whichever of the two message types it is."""
        # MAVROS publishes with sensor-data QoS (best effort); a reliable
        # subscriber would never connect
        qos = qos_profile_sensor_data if topic.startswith('/mavros/') else 50
        types = {}
        deadline = time.monotonic() + 10.0
        while not types.get(topic) and time.monotonic() < deadline:
            types = dict(self.get_topic_names_and_types())
            if not types.get(topic):
                time.sleep(0.5)
        type_name = (types.get(topic) or ['geometry_msgs/msg/PoseWithCovarianceStamped'])[0]
        msg_type = Odometry if type_name == 'nav_msgs/msg/Odometry' else PoseWithCovarianceStamped
        self.create_subscription(msg_type, topic, self.on_estimate, qos)
        self.get_logger().info(f'estimate: {topic} ({msg_type.__name__})')

    def on_estimate(self, msg):
        t = stamp_to_sec(msg.header.stamp)
        self.est_file.write(tum_line(t, msg.pose.pose))
        c = msg.pose.covariance
        self.cov_file.write(f'{t:.6f},' + ','.join(f'{c[7 * i]:.10e}' for i in range(6)) + '\n')
        self.num_est += 1

    def on_ground_truth(self, msg):
        self.sim_now = stamp_to_sec(msg.header.stamp)
        self.gt_file.write(tum_line(self.sim_now, msg.pose.pose))
        self.num_gt += 1

    def on_state(self, msg):
        state = (msg.armed, msg.mode)
        if state != self.last_state:
            self.events_file.write(f'{self.sim_now:.6f},{int(msg.armed)},{msg.mode}\n')
            self.last_state = state
            self.get_logger().info(f'armed={msg.armed} mode={msg.mode}')

    def on_status(self):
        self.get_logger().info(f'estimate={self.num_est} ground_truth={self.num_gt} sim_t={self.sim_now:.1f}')
        self.flush()

    def flush(self):
        for f in (self.est_file, self.gt_file, self.cov_file, self.events_file):
            f.flush()

    def close(self):
        for f in (self.est_file, self.gt_file, self.cov_file, self.events_file):
            f.close()


def main():
    parser = argparse.ArgumentParser(description='Record one VIO run')
    parser.add_argument('--name', default=time.strftime('run_%Y%m%d_%H%M%S'), help='folder name under runs/eval')
    parser.add_argument('--estimate-topic', default='/ov_msckf/poseimu',
                        help='estimate to record (PoseWithCovarianceStamped or Odometry), '
                             'default /ov_msckf/poseimu')
    args = parser.parse_args()

    out_dir = RUNS_DIR / args.name
    if out_dir.exists():
        sys.exit(f'{out_dir} already exists, pick another --name')
    out_dir.mkdir(parents=True)

    rclpy.init()
    node = RunRecorder(out_dir, args.estimate_topic)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        # Ctrl-C in a terminal raises KeyboardInterrupt; a SIGINT from another
        # process (replay_run.sh) can shut rclpy down first instead
        pass
    finally:
        print(f'saved {node.num_est} estimate and {node.num_gt} ground truth samples to {out_dir}')
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
