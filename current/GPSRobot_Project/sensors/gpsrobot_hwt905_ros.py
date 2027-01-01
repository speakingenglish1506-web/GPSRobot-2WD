import math
import struct
import serial
import rclpy

from rclpy.node import Node
from sensor_msgs.msg import Imu


class HWT905Node(Node):
    def __init__(self):
        super().__init__("gpsrobot_hwt905_real")

        self.port = "/dev/gpsrobot_imu"
        self.baud = 230400

        self.serialPort = serial.Serial(
            self.port, self.baud, timeout=0.15
        )

        self.publisher = self.create_publisher(
            Imu, "/gpsrobot/sensors/imu/data", 10
        )

        command = bytes.fromhex("50 03 00 37 00 09")
        self.request = command + self.crc16(command).to_bytes(2, "little")


        self.readAlgorithmMode()

        self.frameCount = 0
        self.timer = self.create_timer(0.2, self.readImu)

        self.get_logger().info(
            f"HWT905 connected: {self.port}, {self.baud} baud"
        )

    def crc16(self, data):
        crc = 0xFFFF
        for byte in data:
            crc ^= byte
            for _ in range(8):
                if crc & 1:
                    crc = (crc >> 1) ^ 0xA001
                else:
                    crc >>= 1
        return crc


    def readAlgorithmMode(self):
        command = bytes.fromhex("50 03 00 24 00 01")
        request = command + self.crc16(command).to_bytes(2, "little")

        self.serialPort.reset_input_buffer()
        self.serialPort.write(request)
        data = self.serialPort.read(7)

        if (
            len(data) != 7
            or data[:3] != bytes.fromhex("50 03 02")
            or self.crc16(data[:-2]) != int.from_bytes(data[-2:], "little")
        ):
            self.get_logger().warning("IMU algorithm mode: UNKNOWN")
            return

        mode = int.from_bytes(data[3:5], "big")

        if mode == 0:
            self.get_logger().info("IMU MODE: 9 AXIS")
        elif mode == 1:
            self.get_logger().warning("IMU MODE: 6 AXIS")
        else:
            self.get_logger().warning(f"IMU MODE: UNKNOWN ({mode})")

    def readImu(self):
        try:
            self.serialPort.reset_input_buffer()
            self.serialPort.write(self.request)
            data = self.serialPort.read(23)

            if len(data) != 23:
                return

            if data[:3] != bytes.fromhex("50 03 12"):
                return

            if self.crc16(data[:-2]) != int.from_bytes(
                data[-2:], "little"
            ):
                return

            values = struct.unpack(">9h", data[3:21])
            rawRoll, rawPitch, rawYaw = values[6:9]

            roll = math.radians(rawRoll * 180.0 / 32768.0)
            pitch = math.radians(rawPitch * 180.0 / 32768.0)
            rawYawDeg = rawYaw * 180.0 / 32768.0

            headingOffsetDeg = 309.78
            headingDeg = (headingOffsetDeg - rawYawDeg) % 360.0
            yawRosDeg = (90.0 - headingDeg + 180.0) % 360.0 - 180.0

            yaw = math.radians(rawYawDeg)

            cr = math.cos(roll / 2)
            sr = math.sin(roll / 2)
            cp = math.cos(pitch / 2)
            sp = math.sin(pitch / 2)
            cy = math.cos(yaw / 2)
            sy = math.sin(yaw / 2)

            msg = Imu()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = "imu_link"

            msg.orientation.w = cr * cp * cy + sr * sp * sy
            msg.orientation.x = sr * cp * cy - cr * sp * sy
            msg.orientation.y = cr * sp * cy + sr * cp * sy
            msg.orientation.z = cr * cp * sy - sr * sp * cy

            # Unknown orientation covariance.
            # Angular velocity and acceleration are not measured.
            msg.angular_velocity.x = math.radians(values[0] * 2000.0 / 32768.0)
            msg.angular_velocity.y = math.radians(values[1] * 2000.0 / 32768.0)
            msg.angular_velocity.z = math.radians(values[2] * 2000.0 / 32768.0)
            msg.linear_acceleration_covariance[0] = -1.0

            self.publisher.publish(msg)

            self.frameCount += 1

            if self.frameCount % 5 == 0:
                self.get_logger().info(
                    f"Roll={math.degrees(roll):.2f}, "
                    f"Pitch={math.degrees(pitch):.2f}, "
                    f"RawYaw={rawYawDeg:.2f}, "
                    f"Heading={headingDeg:.2f}, "
                    f"YawRos={yawRosDeg:.2f}"
                )

        except (serial.SerialException, OSError) as error:
            self.get_logger().error(str(error))
            self.timer.cancel()

    def destroy_node(self):
        if self.serialPort.is_open:
            self.serialPort.close()
        return super().destroy_node()


def main():
    rclpy.init()
    node = None

    try:
        node = HWT905Node()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
