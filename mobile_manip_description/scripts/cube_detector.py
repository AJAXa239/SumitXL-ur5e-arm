#!/usr/bin/env python3
"""Detect a coloured cube in the wrist RGB-D camera and publish its position in base_link.

Subscribes: /camera/image, /camera/depth_image, /camera/camera_info
Publishes:  /cube_pose (PoseStamped, target_frame), /cube_detector/debug (Image, bgr8)
Params:     color (red|green|blue|yellow), min_area (px), target_frame
"""
import numpy as np
import cv2
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PoseStamped
from tf2_ros import Buffer, TransformListener

HSV_RANGES = {
    'red': [((0, 120, 70), (10, 255, 255)), ((170, 120, 70), (180, 255, 255))],
    'green': [((40, 80, 50), (85, 255, 255))],
    'blue': [((95, 120, 50), (130, 255, 255))],
    'yellow': [((20, 120, 70), (35, 255, 255))],
}


def quat_to_mat(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class CubeDetector(Node):
    def __init__(self):
        super().__init__('cube_detector')
        self.declare_parameter('color', 'red')
        self.declare_parameter('min_area', 30)
        self.declare_parameter('target_frame', 'base_link')
        color = self.get_parameter('color').value
        self.ranges = HSV_RANGES[color]
        self.min_area = self.get_parameter('min_area').value
        self.target = self.get_parameter('target_frame').value

        self.depth = None
        self.K = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_subscription(CameraInfo, '/camera/camera_info', self.on_info, 10)
        self.create_subscription(Image, '/camera/depth_image', self.on_depth, 10)
        self.create_subscription(Image, '/camera/image', self.on_rgb, 10)
        self.pose_pub = self.create_publisher(PoseStamped, '/cube_pose', 10)
        self.debug_pub = self.create_publisher(Image, '/cube_detector/debug', 10)
        self.get_logger().info(f'cube_detector ready: color={color}, target_frame={self.target}')

    def on_info(self, msg):
        self.K = msg.k

    def on_depth(self, msg):
        if msg.encoding != '32FC1':
            self.get_logger().warn(f'unexpected depth encoding {msg.encoding}', throttle_duration_sec=5.0)
            return
        self.depth = np.frombuffer(msg.data, np.float32).reshape(msg.height, msg.width)

    def on_rgb(self, msg):
        if self.depth is None or self.K is None:
            return
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
        bgr = img.copy() if msg.encoding == 'bgr8' else cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)

        mask = np.zeros(hsv.shape[:2], np.uint8)
        for lo, hi in self.ranges:
            mask |= cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        if contours:
            c = max(contours, key=cv2.contourArea)
            if cv2.contourArea(c) >= self.min_area:
                self.process(c, mask, bgr, msg)
        self.publish_debug(bgr, msg)

    def process(self, contour, mask, bgr, msg):
        m = cv2.moments(contour)
        if m['m00'] == 0:
            return
        u, v = m['m10'] / m['m00'], m['m01'] / m['m00']
        blob = np.zeros_like(mask)
        cv2.drawContours(blob, [contour], -1, 255, -1)
        if self.depth.shape != blob.shape:
            return
        d = self.depth[blob > 0]
        d = d[np.isfinite(d) & (d > 0.05)]
        cv2.drawContours(bgr, [contour], -1, (0, 255, 0), 2)
        cv2.circle(bgr, (int(u), int(v)), 4, (255, 0, 0), -1)
        if d.size == 0:
            return
        depth = float(np.median(d))

        fx, fy, cx, cy = self.K[0], self.K[4], self.K[2], self.K[5]
        # camera_link: x forward, y left, z up (image right = -y, image down = -z)
        p_cam = np.array([depth, -(u - cx) / fx * depth, -(v - cy) / fy * depth])

        try:
            tf = self.tf_buffer.lookup_transform(self.target, msg.header.frame_id, Time())
        except Exception as e:
            self.get_logger().warn(f'TF lookup failed: {e}', throttle_duration_sec=2.0)
            return
        t = tf.transform.translation
        p = quat_to_mat(tf.transform.rotation) @ p_cam + np.array([t.x, t.y, t.z])

        out = PoseStamped()
        out.header.frame_id = self.target
        out.header.stamp = msg.header.stamp
        out.pose.position.x, out.pose.position.y, out.pose.position.z = map(float, p)
        out.pose.orientation.w = 1.0
        self.pose_pub.publish(out)
        self.get_logger().info(
            f'cube in {self.target}: x={p[0]:.3f} y={p[1]:.3f} z={p[2]:.3f}', throttle_duration_sec=1.0)

    def publish_debug(self, bgr, msg):
        out = Image()
        out.header = msg.header
        out.height, out.width = bgr.shape[:2]
        out.encoding = 'bgr8'
        out.step = out.width * 3
        out.data = bgr.tobytes()
        self.debug_pub.publish(out)


def main():
    rclpy.init()
    node = CubeDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
