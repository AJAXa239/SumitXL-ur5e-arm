import math, time, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data as QOS
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist, TwistStamped
from rosgraph_msgs.msg import Clock

class T(Node):
    def __init__(self):
        super().__init__('nav_trace')
        time.sleep(3.0)
        self.last = {}
        self.sim = 0.0
        self.create_subscription(Clock, '/clock', self.clock, QOS)
        for name, types in self.get_topic_names_and_types():
            for t in types:
                if t == 'nav_msgs/msg/Odometry':
                    self.create_subscription(Odometry, name, lambda m, n=name: self.odom(n, m), QOS)
                elif t == 'geometry_msgs/msg/Twist' and 'cmd_vel' in name:
                    self.create_subscription(Twist, name, lambda m, n=name: self.twist(n, m), QOS)
                elif t == 'geometry_msgs/msg/TwistStamped' and 'cmd_vel' in name:
                    self.create_subscription(TwistStamped, name, lambda m, n=name: self.twist(n, m.twist), QOS)
    def clock(self, m):
        self.sim = m.clock.sec + m.clock.nanosec * 1e-9
    def due(self, n):
        now = time.time()
        if now - self.last.get(n, 0.0) < 0.5:
            return None
        self.last[n] = now
        return now
    def odom(self, n, m):
        now = self.due(n)
        if now is None:
            return
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        print(f'{now:.2f},{n},sim={self.sim:.2f},vx={m.twist.twist.linear.x:.3f},wz={m.twist.twist.angular.z:.3f},x={m.pose.pose.position.x:.3f},y={m.pose.pose.position.y:.3f},yaw={yaw:.3f}', flush=True)
    def twist(self, n, t):
        now = self.due(n)
        if now is None:
            return
        print(f'{now:.2f},{n},sim={self.sim:.2f},vx={t.linear.x:.3f},wz={t.angular.z:.3f}', flush=True)

rclpy.init()
rclpy.spin(T())
