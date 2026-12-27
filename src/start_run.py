import rclpy
from rclpy.node import Node
from pymavlink import mavutil

from std_msgs.msg import Bool

import time
import argparse
import numpy as np

class DroneStarter(Node):
    def __init__(self):
        super().__init__('drone_starter')
        self.publisher = self.create_publisher(Bool, '/landing/enable', 10)
        self.conn = mavutil.mavlink_connection("udpin:127.0.0.1:14553")
        self.conn.wait_heartbeat()
        print(f"Connected to system {self.conn.target_system}, component {self.conn.target_component}")
        
    def set_guided(self):
        print(self.conn.mode_mapping()["GUIDED"])
        self.conn.set_mode("GUIDED")
        start_time = time.time()
        while  time.time() - start_time < 10:
            msg = self.conn.recv_match(type="HEARTBEAT", blocking=True, timeout=1)
            if msg is not None and msg.custom_mode == self.conn.mode_mapping()["GUIDED"]:
                return
            else :
                time.sleep(2)
                self.conn.set_mode("GUIDED")

        raise TimeoutError("Could not switch to GUIDED")

    def arm(self):
        print(self.conn.mode_mapping()["GUIDED"])
        self.conn.arducopter_arm()
        start_time = time.time()
        while  time.time() - start_time < 90:
            msg = self.conn.recv_match(type="HEARTBEAT", blocking=True, timeout=1)
            if msg is not None and bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED):
                return
            else :
                time.sleep(2)
                self.conn.arducopter_arm()

        raise TimeoutError("Could not ARM drone")

    def takeoff(self,hgt):
        self.conn.mav.command_long_send(    # set mode land 
                    self.conn.target_system,
                    self.conn.target_component,
                    22,
                    0,
                    0,
                    0,
                    0,
                    0,
                    0,
                    0,
                    hgt
                )
        start_time = time.time()
        while  time.time() - start_time < 90:
            msg = self.conn.recv_match(type='GLOBAL_POSITION_INT', blocking=False)
            if msg is not None and msg.relative_alt / 1000.0 >= 0.95*hgt:
                print("Reached takeoff altitude")
                return
            else:
                time.sleep(0.1)

        raise TimeoutError("Takeoff didn't succeed")

    def goto(self,offset, angle, alt):  # angle in degrees
        target_x = offset*np.cos(angle*3.14/180)
        target_y = offset*np.sin(angle*3.14/180)
        self.conn.mav.set_position_target_local_ned_send(0,
                                                            self.conn.target_system,
                                                            self.conn.target_component,
                                                            mavutil.mavlink.MAV_FRAME_LOCAL_NED,
                                                            3576,
                                                            target_x,
                                                            target_y,
                                                            -alt,
                                                            0,
                                                            0,
                                                            0,
                                                            0,
                                                            0,
                                                            0,
                                                            0,
                                                            0)
        last_sent = time.time()
        start_time = time.time()
        while  time.time() - start_time < 60:
            msg = self.conn.recv_match(type='LOCAL_POSITION_NED', blocking=False)
            if msg is not None:
                diff = np.asarray([target_x-msg.x, target_y-msg.y])
                error = np.linalg.norm(diff)
                speed = np.linalg.norm(np.asarray([msg.vx,msg.vy]))
                if error < 0.5 and speed < 0.3:
                    print("Reached goto point")
                    return

            if time.time() - last_sent > 1:
                self.conn.mav.set_position_target_local_ned_send(0,
                                                                    self.conn.target_system,
                                                                    self.conn.target_component,
                                                                    mavutil.mavlink.MAV_FRAME_LOCAL_NED,
                                                                    3576,
                                                                    target_x,
                                                                    target_y,
                                                                    -alt,
                                                                    0,
                                                                    0,
                                                                    0,
                                                                    0,
                                                                    0,
                                                                    0,
                                                                    0,
                                                                    0)
                last_sent = time.time()

            time.sleep(0.1)
                    
        
        raise TimeoutError("Goto command failed")

    def enable_landing(self):
        msg = Bool()
        msg.data = True
        self.publisher.publish(msg)



def main(takeoff_height, offset, angle):
    rclpy.init()
    try:
        drone_starter = DroneStarter()
        drone_starter.set_guided()
        drone_starter.arm()
        drone_starter.takeoff(takeoff_height)
        drone_starter.goto(offset, angle, takeoff_height)
        time.sleep(3)
        drone_starter.enable_landing()
    finally: 
        drone_starter.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    parser = argparse.ArgumentParser(description="Drone starter")
    parser.add_argument("--takeoff_height", required=True, type=float)
    parser.add_argument("--offset", required=True, type=float)
    parser.add_argument("--orientation", required=True, type=float)
    args = parser.parse_args()

    takeoff_height = args.takeoff_height
    offset = args.offset
    orientation = args.orientation

    main(takeoff_height, offset, orientation)

