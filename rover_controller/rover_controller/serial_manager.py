#!/usr/bin/env python3
import struct
import time
import serial

from rclpy.node import Node

from std_msgs.msg import UInt8MultiArray, Int32MultiArray

HEADER = 0xAA
CMD_MOTOR_TICK = 0x01

class SerialManager(Node):
    def __init__(self):
        super().__init__('serial_manager')

        self._declare_parameters()
        self._load_parameters()
        self._serial_init()
        if self.ser:
            self.ser.reset_input_buffer()


        self.vector_subscriber = self.create_subscription(
            UInt8MultiArray,
            '/serial_tx',
            self._wheel_vel_callback,
            10
        )

        self.publisher = self.create_publisher(
            Int32MultiArray,
            '/serial_rx',
            10
        )

        self._rx_timer = self.create_timer(0.02, self._manage_serial)

        
    def _declare_parameters(self):
        #self.declare_parameter('serial_device', '/dev/ttyUSB0')
        self.declare_parameter('serial_device', '/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0')
        self.declare_parameter('baud_rate', 115200)
        
    def _load_parameters(self):
        self.serial_device = self.get_parameter('serial_device').get_parameter_value().string_value
        self.baud_rate = self.get_parameter('baud_rate').get_parameter_value().integer_value

    def _serial_init(self):
        try:
            self.ser = serial.Serial(port=self.serial_device,baudrate=self.baud_rate, timeout=0.1, write_timeout=0.1)
            self.rx_buf = bytearray()
            time.sleep(5)  # Give time for connection to establish
            self.get_logger().info(f"Connected to {self.serial_device} at {self.baud_rate} baud")
        except serial.SerialException as e:
            self.get_logger().error(f"Failed to connect to {self.serial_device}: {e}")
            self.ser = None

    def _wheel_vel_callback(self, msg: UInt8MultiArray):
        data_bytes = bytes(msg.data)
        if self.ser:
            self.ser.write(data_bytes)
            self.get_logger().info(f"Sent wheel velocities: {msg.data}")

    def _manage_serial(self):
        if self.ser:
            self._read_serial()



    def _read_serial(self):
        if False:
            if not self.ser:
               return

            try:
                # Keep reading while there's bytes waiting (non-blocking because timeout is set)
                while self.ser.in_waiting:
                    line = self.ser.readline()
                    if not line:
                        break
                    self.get_logger().info(f"Received: {line.strip()}")
            except Exception as e:
                self.get_logger().warning(f"Error reading serial: {e}")

            return
        
        else:
            data = self.ser.read(self.ser.in_waiting)
            if not data:
                return
            self.rx_buf.extend(data)

            frames = self.parse_frame_from_buffer(self.rx_buf)

            if not frames:
                return

            for cmd, payload in frames:
                if len (payload) >= 20:
                    try:
                        encFL_val, encFR_val, encRL_val, encRR_val, now = struct.unpack('<iiiiI', payload[:20])
                        msg = Int32MultiArray()
                        msg.data = [encFL_val, encFR_val, encRL_val, encRR_val, now]
                        self.publisher.publish(msg)
                        #self.get_logger().info(f"Received encoder ticks: FL={encFL_val}, FR={encFR_val}, RL={encRL_val}, RR={encRR_val}, time={now}")
                    except struct.error as e:
                        self.get_logger().warning(f"Skipping malformed payload: {e}")
                        continue
                

    def parse_frame_from_buffer(self,buf):
        frames = []
        header_b = bytes([HEADER])
        while True:
            idx = buf.find(header_b)
            if idx == -1:
                buf.clear()
                break
            if idx>0:
                del buf[:idx]
            if len(buf) < 4:
                break
            cmd = buf[1]
            length = buf[2]
            total_length = 4 + length
            if len(buf) < total_length:
                break
            frame = bytes(buf[:total_length])

            if self._crc8(frame[:-1]) == frame[-1]:
                payload = frame[3:-1]
                frames.append((cmd, payload))
                del buf[:total_length]
            else:
                del buf[0]
        return frames
    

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
    

    def _close_serial(self):
        """Safely close the serial port if open."""
        ser = getattr(self, 'ser', None)
        if ser:
            try:
                if getattr(ser, 'is_open', False):
                    try:
                        ser.reset_input_buffer()
                        ser.reset_output_buffer()
                    except Exception:
                        pass
                    ser.close()
                    self.get_logger().info("Serial port closed")
            except Exception as e:
                self.get_logger().warning(f"Error closing serial port: {e}")
            finally:
                self.ser = None


    def destroy_node(self):
        # ensure serial is closed before node is destroyed
        self._close_serial()
        return super().destroy_node()


def main(args=None):
    import rclpy
    rclpy.init(args=args)
    node = SerialManager()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()