import rclpy
from rclpy.node import Node

import numpy as np

import cv2
from cv_bridge import CvBridge, CvBridgeError

from std_msgs.msg import String
from sensor_msgs.msg import Image

class MarkerDetector(Node):

    def __init__(self):
        super().__init__('marker_detector')
        self.subscription = self.create_subscription(
            Image,
            '/world/landing_world/model/iris_landing/link/camera_link/sensor/camera/image',
            self.image_callback,
            10)
        self.bridge = CvBridge()
        self.dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        self.detector = cv2.aruco.ArucoDetector(self.dictionary, cv2.aruco.DetectorParameters())
        self.focal_length_px = 585 # f = W/2*tan(hfov/2) - > W = 640, hfov = 1
        self.marker_size_m = 1.5

    def image_callback(self, msg):
        try:
            cv_img = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except CvBridgeError as exc:
            self.get_logger().info(f"Bridge conversion failed: {exc}")
            return
        corners, ids, rejected = self.detector.detectMarkers(cv_img)

        if ids is None:
            print("No marker id was found")
            return


        ids = ids.flatten()

        idx = np.where(ids==0)[0][0]

        marker_centre = np.mean(corners[idx], axis=1)
        offset = np.asarray([marker_centre[0][0] - msg.width/2, marker_centre[0][1]-msg.height/2])

        side_lengths = np.asarray([])
        for i in range(1, 4):
            side_lengths = np.append(side_lengths,np.linalg.norm(corners[idx][0][i] - corners[idx][0][i-1]))

        side_lengths = np.append(side_lengths, np.linalg.norm(corners[idx][0][0] - corners[idx][0][3]))

        marker_size_px = np.mean(side_lengths)
        print("marker size in px", marker_size_px)

        hgt_m = self.focal_length_px*self.marker_size_m/marker_size_px
        print("hgt", hgt_m)
        offset_m = np.asarray([offset[0]*hgt_m/self.focal_length_px, offset[1]*hgt_m/self.focal_length_px])
        print("offset_m", offset_m)
        cv2.aruco.drawDetectedMarkers(cv_img, corners, ids)
        cv2.imshow("marker", cv_img)
        cv2.waitKey(1)
            
      


def main(args=None):
    rclpy.init(args=args)

    marker_detector = MarkerDetector()

    rclpy.spin(marker_detector)

    # Destroy the node explicitly
    # (optional - otherwise it will be done automatically
    # when the garbage collector destroys the node object)
    marker_detector.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()