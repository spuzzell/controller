import struct
import math
from rclpy.node import Node
from std_msgs.msg import Int32MultiArray
from sensor_msgs.msg import JointState

class CommanderReader(Node):
    def __init__(self):
        super().__init__('commander_reader')

        self._declare_parameters()
        self._load_parameters()



        self.vector_subscriber = self.create_subscription(
            Int32MultiArray,
            '/serial_rx',
            self._encoder_callback,
            10
        )

        self.publisher = self.create_publisher(
            Int32MultiArray,
            '/encoder_data',
            10
        )

        self.joint_state_publisher = self.create_publisher(
            JointState,
            '/joint_states',
            10
        )


    def _declare_parameters(self):
        self.declare_parameter('count_rotation', 2096)
        self.prevFL = 0
        self.prevFR = 0
        self.prevRL = 0
        self.prevRR = 0
        self.prev = 0

    def _load_parameters(self):
        self.count_rotation = self.get_parameter('count_rotation').get_parameter_value().integer_value
        self.rads_per_count = (2 * math.pi) / self.count_rotation

    
    def _encoder_callback(self, msg: Int32MultiArray):
    
        encFL_val = int(msg.data[0])/4
        encFR_val = int(msg.data[1])/4
        encRL_val = int(msg.data[2])/4
        encRR_val = int(msg.data[3])/4
        now       = msg.data[4]


        if self.prev == 0:
            self.prev = now
            self.prevFL = encFL_val
            self.prevFR = encFR_val
            self.prevRL = encRL_val
            self.prevRR = encRR_val
            return
        
        dt_ticks = (now - self.prev) & 0xFFFFFFFF
        dt_s = dt_ticks / 1000.0  # Convert milliseconds to seconds
        if dt_s <= 0:
            self.get_logger().warning(f"Non-positive time difference: {dt_s}s")
            return
        
        dFL = encFL_val - self.prevFL
        dFR = encFR_val - self.prevFR
        dRL = encRL_val - self.prevRL
        dRR = encRR_val - self.prevRR

        cpsFL = dFL / dt_s
        cpsFR = dFR / dt_s
        cpsRL = dRL / dt_s
        cpsRR = dRR / dt_s  

        rads_FL = encFL_val * self.rads_per_count
        rads_FR = encFR_val * self.rads_per_count
        rads_RL = encRL_val * self.rads_per_count
        rads_RR = encRR_val * self.rads_per_count

        rads_per_sec_FL = cpsFL * self.rads_per_count
        rads_per_sec_FR = cpsFR * self.rads_per_count
        rads_per_sec_RL = cpsRL * self.rads_per_count
        rads_per_sec_RR = cpsRR * self.rads_per_count   


        self.prevFL = encFL_val
        self.prevFR = encFR_val
        self.prevRL = encRL_val
        self.prevRR = encRR_val
        self.prev = now

        encoder_msg = Int32MultiArray()
        encoder_msg.data = [
            int(rads_FL*1000),   # Convert to milliradians
            int(rads_per_sec_FL*1000),      # Convert to milliradians/sec
            int(rads_FR*1000),  # Convert to milliradians
            int(rads_per_sec_FR*1000),      # Convert to milliradians/sec
            int(rads_RL*1000),   # Convert to milliradians
            int(rads_per_sec_RL*1000),      # Convert to milliradians/sec
            int(rads_RR*1000),  # Convert to milliradians
            int(rads_per_sec_RR*1000),      # Convert to milliradians/sec
            int(dt_s*1e6)  # microseconds
        ]

        self.publisher.publish(encoder_msg)

        joint_state = JointState()
        joint_state.header.stamp = self.get_clock().now().to_msg()
        joint_state.name = ["Fleft_wheel_joint",'Rleft_wheel_joint', 'Rright_wheel_joint', "Fright_wheel_joint"]
        joint_state.position = [rads_FL, rads_RL, rads_RR, rads_FR]
        joint_state.velocity = [rads_per_sec_FL, rads_per_sec_RL, rads_per_sec_RR, rads_per_sec_FR]
        joint_state.effort = []  # No effort data available

        self.joint_state_publisher.publish(joint_state)


def main(args=None):
    import rclpy
    rclpy.init(args=args)
    node = CommanderReader()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()