import math
from rclpy.node import Node
import rclpy
from std_msgs.msg import Int32MultiArray
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
import tf2_ros

class EncoderToOdom(Node):
    def __init__(self):
        super().__init__('encoder_to_odom')

        # parameters
        self.declare_parameter('wheel_radius', 0.08)     # meters
        self.declare_parameter('track_width', 0.358)     # distance between left and right wheels (meters)
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')

        self.wheel_radius = self.get_parameter('wheel_radius').get_parameter_value().double_value
        self.track_width = self.get_parameter('track_width').get_parameter_value().double_value
        self.odom_frame = self.get_parameter('odom_frame').get_parameter_value().string_value
        self.base_frame = self.get_parameter('base_frame').get_parameter_value().string_value

        # pose state
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0

        # publishers and tf broadcaster
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)

        # subscribe to encoder data produced by CommanderReader
        self.subscription = self.create_subscription(
            Int32MultiArray,
            '/encoder_data',
            self.encoder_callback,
            10
        )

        self.get_logger().info('encoder_to_odom node started')


    def encoder_callback(self, msg: Int32MultiArray):
        # expected layout from commander_reader:
        # [rads_FL*1000, rads_per_sec_FL*1000,
        #  rads_FR*1000, rads_per_sec_FR*1000,
        #  rads_RL*1000, rads_per_sec_RL*1000,
        #  rads_RR*1000, rads_per_sec_RR*1000,
        #  dt_microseconds]
        if len(msg.data) < 9:
            self.get_logger().warn('encoder_data message too short')
            return

        try:
            # extract wheel angular velocities (millirad/s -> rad/s)
            omega_FL = float(msg.data[1]) / 1000.0
            omega_FR = float(msg.data[3]) / 1000.0
            omega_RL = float(msg.data[5]) / 1000.0
            omega_RR = float(msg.data[7]) / 1000.0

            dt_us = int(msg.data[8])
            dt = dt_us / 1e6
        except Exception as e:
            self.get_logger().error(f'Error parsing encoder_data: {e}')
            return
        

        if dt <= 0.0:
            self.get_logger().warning(f'Non-positive dt from encoder_data: {dt}')
            return

        # convert wheel angular velocities to linear velocities (m/s)
        v_FL = omega_FL * self.wheel_radius
        v_FR = omega_FR * self.wheel_radius
        v_RL = omega_RL * self.wheel_radius
        v_RR = omega_RR * self.wheel_radius

        # average left and right
        v_left = (v_FL + v_RL) / 2.0
        v_right = (v_FR + v_RR) / 2.0

        # forward velocity and angular velocity (skid-steer / differential approximation)
        v = (v_left + v_right) / 2.0
        omega = (v_right - v_left) / max(self.track_width, 1e-6)

        # integrate pose (simple Euler)
        dx = v * math.cos(self.yaw) * dt
        dy = v * math.sin(self.yaw) * dt
        dyaw = omega * dt

        self.x += dx
        self.y += dy
        self.yaw += dyaw

        # prepare odometry message
        odom = Odometry()
        odom.header.stamp = self.get_clock().now().to_msg()
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame

        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0
        qz = math.sin(self.yaw / 2.0)
        qw = math.cos(self.yaw / 2.0)
        odom.pose.pose.orientation.x = 0.0
        odom.pose.pose.orientation.y = 0.0
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw

        odom.twist.twist.linear.x = v
        odom.twist.twist.linear.y = 0.0
        odom.twist.twist.angular.z = omega

        # publish odom
        self.odom_pub.publish(odom)

        # publish transform
        t = TransformStamped()
        t.header.stamp = odom.header.stamp
        t.header.frame_id = self.odom_frame
        t.child_frame_id = self.base_frame
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.translation.z = 0.0
        t.transform.rotation.x = 0.0
        t.transform.rotation.y = 0.0
        t.transform.rotation.z = qz
        t.transform.rotation.w = qw

        self.tf_broadcaster.sendTransform(t)


def main(args=None):
    rclpy.init(args=args)
    node = EncoderToOdom()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

