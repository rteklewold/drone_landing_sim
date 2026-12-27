import rclpy
from rclpy.node import Node

import numpy as np

from geometry_msgs.msg import PointStamped
from std_msgs.msg import String
from std_msgs.msg import Bool

from pymavlink import mavutil

from enum import Enum


class LandingState(Enum):
    LOST = 1
    CENTERING = 2
    DESCENDING = 3
    FINAL = 4


class LandingController(Node):

    def __init__(self):
        super().__init__('landing_controller')
        self.offset_subscription = self.create_subscription(
            PointStamped,
            '/landing/marker_offset',
            self.offset_callback,
            10)

        self.enable_landing = self.create_subscription(
                Bool,
                '/landing/enable',
                self.enable_landing_callback,
                10)

        self.publisher = self.create_publisher(String, 'landing/state', 10)
        self.kp = 0.3
        self.vmax = 2.0
        self.roll_drone = 0
        self.pitch_drone = 0

        self.landing_enabled = False

        self.last_offset = None
        self.last_time = None
        self.landing_state = None
        self.last_landing_state = None
        self.final_height = 2
        self.alt_drone = None
        self.was_high = False
        self.lost_since = None
        self.max_search_alt = 8

        self.timer = self.create_timer(0.1, self.control_loop)

        self.conn = mavutil.mavlink_connection("udpin:127.0.0.1:14551")
        self.conn.wait_heartbeat()
        self.get_logger().info(f"Connected to system {self.conn.target_system}, component {self.conn.target_component}")



    def enable_landing_callback(self, msg):
        self.landing_enabled = msg.data
        if self.landing_enabled:
            self.get_logger().info("Landing enabled")
        else :
            self.get_logger().info("Landing disabled")

    def publish_state(self, state):
        msg = String()
        msg.data = state
        self.publisher.publish(msg)

    def offset_callback(self, msg):

        self.last_offset = np.asarray([msg.point.x, msg.point.y, msg.point.z])
        self.last_time = self.get_clock().now()
       
    def control_loop(self):
        if not self.landing_enabled: # landing not yet enabled
            return
        if self.landing_state == LandingState.FINAL:
            return
        while True:
            m = self.conn.recv_match(blocking=False)
            if m is None:
                break
            t = m.get_type()
            if t== "GLOBAL_POSITION_INT":
                self.alt_drone = m.relative_alt / 1000.0
            elif t == "ATTITUDE":
                self.roll_drone = m.roll
                self.pitch_drone = m.pitch


        if self.alt_drone is not None and self.alt_drone > self.final_height:
            self.was_high = True

        if self.alt_drone is not None and self.alt_drone < self.final_height and self.was_high:
            self.last_landing_state = self.landing_state
            self.landing_state = LandingState.FINAL
            self.lost_since = None
            self.conn.mav.command_long_send(    # set mode land 
                            self.conn.target_system,
                            self.conn.target_component,
                            176,
                            0,
                            1,
                            9,
                            0,
                            0,
                            0,
                            0,
                            0
                        )
            if self.landing_state != self.last_landing_state:
                self.publish_state("FINAL")
                self.get_logger().info("FINAL")
            return

        if self.last_offset is None or self.last_time is None or self.get_clock().now() - self.last_time > rclpy.duration.Duration(seconds=0.5):
            self.last_landing_state = self.landing_state
            self.landing_state = LandingState.LOST
            if self.landing_state != self.last_landing_state:
                self.lost_since = self.get_clock().now()
                self.publish_state("LOST")
                self.get_logger().info("LOST")

        else:
            offset_x = self.last_offset[0]
            offset_y = self.last_offset[1]
            offset_z = self.last_offset[2]

            tol = 0.1*offset_z + 0.1

            self.get_logger().info(f"roll {np.degrees(self.roll_drone):.1f} pitch {np.degrees(self.pitch_drone):.1f}", throttle_duration_sec=1.0)
            # tilt compensation
            offset_y = offset_y - self.alt_drone*np.tan(self.pitch_drone) 
            offset_x = offset_x - self.alt_drone*np.tan(self.roll_drone)

            e_horiz = np.sqrt(offset_x*offset_x + offset_y*offset_y)

            vx = -offset_y*self.kp
            vy = offset_x*self.kp

            if e_horiz < tol:
                vz = 1
                self.last_landing_state = self.landing_state
                self.landing_state = LandingState.DESCENDING
                self.lost_since = None
                if self.landing_state != self.last_landing_state:
                    self.publish_state("DESCENDING")
                    self.get_logger().info("DESCENDING")
            else:
                vz = 0
                self.last_landing_state = self.landing_state
                self.landing_state = LandingState.CENTERING
                self.lost_since = None
                if self.landing_state != self.last_landing_state:
                    self.publish_state("CENTERING")
                    self.get_logger().info("CENTERING")


 
       

        match self.landing_state :
            case LandingState.LOST:
                lost_duration = self.get_clock().now() - self.lost_since
                if lost_duration > rclpy.duration.Duration(seconds=2) and self.alt_drone < self.max_search_alt:
                    self.get_logger().info("CLIMBING")
                    vz = -0.5
                else :
                    vz = 0.0
                vx = 0.0
                vy = 0.0
            case LandingState.CENTERING:
                vz = 0
            case LandingState.DESCENDING:
                vz = 1

        speed = np.hypot(vx,vy)
        if speed > self.vmax:
            vx *= self.vmax/speed
            vy *= self.vmax/speed
        
        self.conn.mav.set_position_target_local_ned_send(0,
                                                    self.conn.target_system,
                                                    self.conn.target_component,
                                                    mavutil.mavlink.MAV_FRAME_BODY_NED,
                                                    3527,
                                                    0,
                                                    0,
                                                    0,
                                                    vx,
                                                    vy,
                                                    vz,
                                                    0,
                                                    0,
                                                    0,
                                                    0,
                                                    0)


        


def main(args=None):
    rclpy.init(args=args)

    landing_controller = LandingController()
    try:
        rclpy.spin(landing_controller)
    except KeyboardInterrupt:
        pass
    finally:
        landing_controller.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()