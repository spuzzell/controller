import struct
from rclpy.node import Node
from std_msgs.msg import Int16MultiArray, UInt8MultiArray


HEADER = 0xAA
CMD_MOTOR_TICK = 0x01

class CommanderWriter(Node):
    def __init__(self):
        super().__init__('commander_writer')

        self.latest_wheel_vel = [0, 0, 0, 0]
        self.last_vel_time = self.get_clock().now()
    

        self.vector_subscriber = self.create_subscription(
            Int16MultiArray,
            '/wheel_velocities',
            self._vel_writer_callback,
            10
        )

        self.publisher = self.create_publisher(
            UInt8MultiArray,
            '/serial_tx',
            10
        )

        self.serial_timer = self.create_timer(0.2, self._command_writer_callback)


    def _vel_writer_callback(self, msg: Int16MultiArray):
        # Expect at least 4 elements: FL, FR, RL, RR
        if not msg.data or len(msg.data) < 4:
            return
        # store most recent four wheel velocities (int16)
        self.latest_wheel_vel = [int(msg.data[0]), int(msg.data[1]), int(msg.data[2]), int(msg.data[3])]
        self.last_vel_time = self.get_clock().now()
    
    def _command_writer_callback(self):
        # If no recent command, send zeros
        if not hasattr(self, 'latest_wheel_vel') or (self.get_clock().now() - self.last_vel_time).nanoseconds > 2_000_000_000:
            return
        else:
            FL, FR, RL, RR = self.latest_wheel_vel

        payload = self._make_payload(FL, FR, RL, RR)
        if payload is None:
            # payload creation failed (out of range); do not publish invalid frame
            self.get_logger().error("Payload creation failed; skipping publish")
            return
        
        frame = self._frame_builder(CMD_MOTOR_TICK, payload)

        msg = UInt8MultiArray()
        msg.data = list(frame)  # converts bytes -> list of uint8 (0..255)
        self.publisher.publish(msg)

    def _make_payload(self, FL, FR, RL, RR):
        vals = [int(FL), int(FR), int(RL), int(RR)]
        if any(v < -32768 or v > 32767 for v in vals):
            self.get_logger().error(f"Wheel speed out of int16 value range: {vals}")
            return None
        payload = struct.pack('<hhhh', *vals)
        if len(payload) > 255:
            self.get_logger().error("Payload too large")
            return None
        return payload
        

    def _frame_builder(self, command, payload):
        body = bytes([HEADER, command & 0xFF, len(payload) & 0xFF]) + payload
        return body + bytes([self._crc8(body)])


    def _crc8(self, data):
        crc = 0x00
        for b in data:
            crc ^= b
            for _ in range(8):
                if crc & 0x80:
                    crc = ((crc << 1) ^ 0x07) & 0xFF
                else:
                    crc = (crc << 1) & 0xFF
        return crc
    


def main(args=None):
    import rclpy
    rclpy.init(args=args)
    node = CommanderWriter()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()