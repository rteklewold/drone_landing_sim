import rclpy
from rclpy.node import Node

import numpy as np

from geometry_msgs.msg import PointStamped

from pymavlink import mavutil


class LandingController(Node):

    def __init__(self):
        super().__init__('landing_controller')
        self.subscription = self.create_subscription(
            PointStamped,
            '/landing/marker_offset',
            self.offset_callback,
            10)
        self.kp = 0.1
        self.vmax = 2.0

        self.conn = mavutil.mavlink_connection("udpin:127.0.0.1:14551")
        self.conn.wait_heartbeat()
        print(f"Connected to system {self.conn.target_system}, component {self.conn.target_component}")

    def offset_callback(self, msg):
        offset_x = msg.point.x
        offset_y = msg.point.y
        offset_z = msg.point.z

        tol = 0.1*offset_z + 0.1
        e_horiz = np.sqrt(offset_x*offset_x + offset_y*offset_y)

        if e_horiz < tol:
            vz = 1
        else:
            vz = 0

        vx = -offset_y*self.kp
        vy = offset_x*self.kp

        vx = float(np.clip(vx, -self.vmax, self.vmax))
        vy = float(np.clip(vy, -self.vmax, self.vmax))
        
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