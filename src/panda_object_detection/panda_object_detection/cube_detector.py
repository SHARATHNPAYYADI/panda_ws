"""
Find the red and blue cubes on the table with the overhead camera.

Colour thresholding with OpenCV. The camera looks straight down from a known pose and
the cubes rest on the table, so a single RGB image is enough to get their positions.
"""
import math

import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

# Must match worlds/table_cubes.world
CAMERA_X, CAMERA_Y, CAMERA_Z = 0.55, 0.0, 1.8
TABLE_HEIGHT = 0.75
CUBE_SIZE = 0.04

# HSV ranges. Red stops at hue 6 so that the orange robot is not picked up.
COLORS = {
    'red': [((0, 150, 50), (6, 255, 255)), ((170, 150, 50), (179, 255, 255))],
    'blue': [((110, 150, 50), (130, 255, 255))],
}


def find_cube(hsv, color, focal_length):
    """Return the bounding box (u, v, width, height) of the cube, or None."""
    mask = sum(cv2.inRange(hsv, np.array(low), np.array(high)) for low, high in COLORS[color])
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    # Only accept blobs about as large as a cube seen from the camera
    side = focal_length * CUBE_SIZE / (CAMERA_Z - TABLE_HEIGHT - CUBE_SIZE)
    cubes = [c for c in contours if 0.5 * side**2 < cv2.contourArea(c) < 2.0 * side**2]
    if not cubes:
        return None
    return cv2.boundingRect(max(cubes, key=cv2.contourArea))


def axis_offset(low, high, focal_length):
    """
    Distance of the cube centre from the camera axis, in metres along one image axis.

    low and high are the edges of the blob in pixels from the image centre. Away from the
    centre the camera also sees one side of the cube, so the edge nearest the centre
    belongs to the bottom of that side and the other edge to the top face.
    """
    top = CAMERA_Z - TABLE_HEIGHT - CUBE_SIZE
    bottom = CAMERA_Z - TABLE_HEIGHT
    low_depth = bottom if low > 0 else top
    high_depth = bottom if high < 0 else top
    return (low * low_depth + high * high_depth) / (2 * focal_length)


def cube_position(box, camera_matrix):
    """Convert a bounding box to the (x, y, z) of the cube centre in the world frame."""
    focal_length, cx, cy = camera_matrix[0], camera_matrix[2], camera_matrix[5]
    u, v, width, height = box
    # The top of the image points to +x and the left of the image to +y
    x = CAMERA_X - axis_offset(v - cy, v + height - cy, focal_length)
    y = CAMERA_Y - axis_offset(u - cx, u + width - cx, focal_length)
    return x, y, TABLE_HEIGHT + CUBE_SIZE / 2


class CubeDetector(Node):

    def __init__(self):
        super().__init__('cube_detector')
        self.bridge = CvBridge()
        self.camera_matrix = None
        self.positions = {
            color: self.create_publisher(PointStamped, f'cube_position/{color}', 10)
            for color in COLORS}
        self.annotated = self.create_publisher(Image, 'cube_detections', 10)
        self.create_subscription(
            CameraInfo, '/overhead/camera/camera_info', self.on_info, qos_profile_sensor_data)
        self.create_subscription(
            Image, '/overhead/camera/image_raw', self.on_image, qos_profile_sensor_data)

    def on_info(self, msg):
        if not math.isclose(msg.k[0], 0.0):
            self.camera_matrix = msg.k

    def on_image(self, msg):
        if self.camera_matrix is None:
            return
        image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8').copy()
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        for color, publisher in self.positions.items():
            box = find_cube(hsv, color, self.camera_matrix[0])
            if box is None:
                continue
            point = PointStamped()
            point.header.stamp = msg.header.stamp
            point.header.frame_id = 'world'
            point.point.x, point.point.y, point.point.z = cube_position(box, self.camera_matrix)
            publisher.publish(point)

            u, v, width, height = box
            cv2.rectangle(image, (u, v), (u + width, v + height), (0, 255, 0), 1)
            cv2.putText(image, f'{color} {point.point.x:.3f} {point.point.y:.3f}',
                        (u - 40, v - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 1)
        self.annotated.publish(self.bridge.cv2_to_imgmsg(image, encoding='bgr8'))


def main(args=None):
    rclpy.init(args=args)
    node = CubeDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
