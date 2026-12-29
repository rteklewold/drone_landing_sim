import rclpy
from rclpy.node import Node

import pandas as pd
import datetime
import os
import sys
import argparse

from std_msgs.msg import String

from pymavlink import mavutil

PROJECT = os.path.expanduser("~/Desktop/ws/drone_landing_sim")
sys.path.append(os.path.join(PROJECT, "scripts"))

from ground_truth import get_poses, get_error
from results_log import append_run




class LandingLogger(Node):

    def __init__(self, run_id, offset, approach_alt):
        super().__init__('landing_logger')
        self.subscription = self.create_subscription(
            String,
            '/landing/state',
            self.state_callback,
            10)
        self.timer = self.create_timer(0.1, self.check_disarm)
        self.final_seen = False
        self.was_armed=False
        self.run_done = False
        self.csv_path = "results/runs.csv"

        self.run_id = run_id
        self.offset = offset
        self.approach_alt = approach_alt


        self.conn = mavutil.mavlink_connection("udpin:127.0.0.1:14552")
        self.conn.wait_heartbeat()
        self.get_logger().info(f"Connected to system {self.conn.target_system}, component {self.conn.target_component}")

    def state_callback(self, msg):
        self.get_logger().info(f"Received {msg.data}")
        if msg.data == "FINAL":
            self.final_seen = True


    def check_disarm(self):
        msg = self.conn.recv_match(type='HEARTBEAT', blocking=False)
        if msg is None:
            return
        armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
        if armed :
            self.was_armed = True
        if not armed and self.was_armed and self.final_seen and not self.run_done:
            poses = get_poses("iris_landing", "landing_pad")
            error = get_error(poses)
            append_run(self.csv_path, row_dict={"run_id": self.run_id,"approach_alt": self.approach_alt, "offset": self.offset, "error":error, "status": "completed"})
            self.run_done = True
            self.get_logger().info(f"error {error}")


def main(run_id, offset, approach_alt):
    rclpy.init()

    landing_logger = LandingLogger(run_id, offset, approach_alt)
    try:
        while rclpy.ok() and not landing_logger.run_done:
            rclpy.spin_once(landing_logger, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        landing_logger.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description="Drone starter")
    parser.add_argument("--run_id", required=True, type=str)
    parser.add_argument("--offset", required=True, type=float)
    parser.add_argument("--approach_alt", required=True, type=float)
    args = parser.parse_args()

    main(args.run_id, args.offset, args.approach_alt)