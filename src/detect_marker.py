import rclpy
from rclpy.node import Node

import numpy as np

import cv2
from cv_bridge import CvBridge, CvBridgeError

from sensor_msgs.msg import Image
from geometry_msgs.msg import PointStamped

class MarkerDetector(Node):

    def __init__(self):
        super().__init__('marker_detector')
        self.subscription = self.create_subscription(
            Image,
            '/world/landing_world/model/iris_landing/link/camera_link/sensor/camera/image',
            self.image_callback,
            10)
        self.publisher = self.create_publisher(PointStamped, 'landing/marker_offset', 10)
        self.bridge = CvBridge()
        self.dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        params = cv2.aruco.DetectorParameters()
        self.detector = cv2.aruco.ArucoDetector(self.dictionary, params)
        self.focal_length_px = 585 # f = W/2*tan(hfov/2) - > W = 640, hfov = 1
        self.marker_size_m = 1.5

    def image_callback(self, msg):
        try:
            cv_img = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except CvBridgeError as exc:
            self.get_logger().info(f"Bridge conversion failed: {exc}")
            return
        corners, ids, rejected = self.detector.detectMarkers(cv_img)

        # cv2.aruco.drawDetectedMarkers(cv_img, rejected, borderColor=(100, 0, 255))
        cv2.aruco.drawDetectedMarkers(cv_img, corners, ids)
        cv2.imshow("marker", cv_img)
        cv2.waitKey(1)

        if ids is None:
            print("No marker id was found")
            return


        ids = ids.flatten()

        matches = np.where(ids==0)[0]

        if matches.size == 0:
            return # a marker was detected but not marker with ID 0

        idx = matches[0]

        marker_centre = np.mean(corners[idx], axis=1)
        offset = np.asarray([marker_centre[0][0] - msg.width/2, marker_centre[0][1]-msg.height/2])

        pts = corners[idx][0]

        marker_size_px = np.linalg.norm(pts-np.roll(pts, -1, axis=0), axis=1).mean()

        #print("marker size in px", marker_size_px)

        hgt_m = self.focal_length_px*self.marker_size_m/marker_size_px
        #print("hgt", hgt_m)
        offset_m = offset*hgt_m/self.focal_length_px
        #print("offset_m", offset_m)
        offset_msg = PointStamped();

        offset_msg.header = msg.header
        offset_msg.point.x = offset_m[0]
        offset_msg.point.y = offset_m[1]
        offset_msg.point.z = hgt_m
        self.publisher.publish(offset_msg)
            
      


def main(args=None):
    rclpy.init(args=args)

    marker_detector = MarkerDetector()
    try:
        rclpy.spin(marker_detector)
    except KeyboardInterrupt:
        pass
    finally:
        marker_detector.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        cv2.destroyAllWindows()


if __name__ == '__main__':
    main()