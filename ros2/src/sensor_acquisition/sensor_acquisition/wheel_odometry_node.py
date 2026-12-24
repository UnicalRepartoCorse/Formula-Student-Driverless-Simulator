import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from std_msgs.msg import Header, Float64MultiArray


class WheelOdometryNode(Node):

    def __init__(self):
        super().__init__('wheel_odometry')

        self.declare_parameter('track_width',   1.200)   # m
        self.declare_parameter('wheel_radius',  0.2425)  # m
        self.declare_parameter('gear_ratio',    1.0)

        self.declare_parameter('odom_frame_id',  'odom')
        self.declare_parameter('base_frame_id',  'base_link')

        self.declare_parameter('use_rpm', False)
        self.declare_parameter('wheel_speeds_topic', '/wheel_speeds')
        self.declare_parameter('wheel_rpm_topic',    '/wheel_rpm')
        self.declare_parameter('odom_topic',         '/wheel/odometry')

        self.declare_parameter('data_timeout', 0.5)
        self.declare_parameter('linear_velocity_covariance',  0.01) # DA VERIFICARE
        self.declare_parameter('angular_velocity_covariance', 0.05) # DA VERIFICARE

        self._track_width  = self.get_parameter('track_width').value
        self._wheel_radius = self.get_parameter('wheel_radius').value
        self._gear_ratio   = self.get_parameter('gear_ratio').value
        self._odom_frame   = self.get_parameter('odom_frame_id').value
        self._base_frame   = self.get_parameter('base_frame_id').value
        self._use_rpm      = self.get_parameter('use_rpm').value
        self._lin_cov      = self.get_parameter('linear_velocity_covariance').value
        self._ang_cov      = self.get_parameter('angular_velocity_covariance').value
        self._timeout_sec  = self.get_parameter('data_timeout').value

        odom_topic         = self.get_parameter('odom_topic').value
        speeds_topic       = self.get_parameter('wheel_speeds_topic').value
        rpm_topic          = self.get_parameter('wheel_rpm_topic').value

        if self._gear_ratio <= 0.0:
            self.get_logger().error(
                f'gear_ratio non valido ({self._gear_ratio}): uso 1.0'
            )
            self._gear_ratio = 1.0

        self._rpm_to_ms = (2.0 * math.pi * self._wheel_radius) / (60.0 * self._gear_ratio)

        self._last_data_time = self.get_clock().now()
        self._data_stale = True

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self._odom_pub = self.create_publisher(Odometry, odom_topic, qos)

        # https://docs.ros2.org/foxy/api/nav_msgs/msg/Odometry.html
        self._odom_msg = Odometry()
        self._odom_msg.header = Header()
        self._odom_msg.header.frame_id = self._odom_frame
        self._odom_msg.child_frame_id  = self._base_frame

        self._odom_msg.pose.pose.orientation.w = 1.0
        self._odom_msg.pose.pose.orientation.x = 0.0
        self._odom_msg.pose.pose.orientation.y = 0.0
        self._odom_msg.pose.pose.orientation.z = 0.0

        # covarianza 1e6 = "non fidarti" 
        self._odom_msg.pose.covariance = [0.0] * 36
        self._odom_msg.pose.covariance[0]  = 1e6   # x
        self._odom_msg.pose.covariance[7]  = 1e6   # y
        self._odom_msg.pose.covariance[14] = 1e6   # z
        self._odom_msg.pose.covariance[21] = 1e6   # roll
        self._odom_msg.pose.covariance[28] = 1e6   # pitch
        self._odom_msg.pose.covariance[35] = 1e6   # yaw

        self._odom_msg.twist.covariance = [0.0] * 36
        self._odom_msg.twist.covariance[0]  = self._lin_cov   # vx
        self._odom_msg.twist.covariance[7]  = 0.25            # vy (vincolo non-olonomo morbido: ammette slip angle ~0.5 m/s in curva)
        self._odom_msg.twist.covariance[14] = 1e6
        self._odom_msg.twist.covariance[21] = 1e6
        self._odom_msg.twist.covariance[28] = 1e6
        self._odom_msg.twist.covariance[35] = self._ang_cov   # yaw rate

        # RPM CAN (live): JointState, con timestamp hardware nell'header.
        # Replay MoTeC: Float64MultiArray, senza timestamp hardware.
        if self._use_rpm:
            self._wheel_sub = self.create_subscription(
                JointState, rpm_topic, self._rpm_callback, qos
            )
            self.get_logger().info(f'Modalità: RPM hardware CAN | topic: {rpm_topic}')
        else:
            self._wheel_sub = self.create_subscription(
                Float64MultiArray, speeds_topic, self._speeds_callback, qos
            )
            self.get_logger().info(f'Modalità: velocità m/s (replay MoTeC) | topic: {speeds_topic}')

        self._watchdog_timer = self.create_timer(self._timeout_sec, self._watchdog_check)
        self.get_logger().info('Wheel odometry avviata.')

    def _rpm_callback(self, msg: JointState):
        if len(msg.velocity) < 2:
            return

        self._last_data_time = self.get_clock().now()
        if self._data_stale:
            self.get_logger().info("Dati ruote online. Veicolo in movimento.")
            self._data_stale = False

        v_sx = msg.velocity[0] * self._rpm_to_ms
        v_dx = msg.velocity[1] * self._rpm_to_ms

        # Propaga il timestamp hardware SocketCAN fino all'Odometry.
        self._calculate_and_publish(v_sx, v_dx, stamp=msg.header.stamp)

    def _speeds_callback(self, msg: Float64MultiArray):
        if len(msg.data) < 4:
            return

        self._last_data_time = self.get_clock().now()
        if self._data_stale:
            self.get_logger().info("Dati ruote online. Veicolo in movimento.")
            self._data_stale = False

        v_sx = msg.data[2]
        v_dx = msg.data[3]
        self._calculate_and_publish(v_sx, v_dx)

    def _calculate_and_publish(self, v_sx, v_dx, stamp=None):
        v_linear = (v_sx + v_dx) / 2.0
        omega    = (v_dx - v_sx) / self._track_width

        self._odom_msg.header.stamp = stamp if stamp is not None else self.get_clock().now().to_msg()
        self._odom_msg.twist.twist.linear.x  = v_linear
        self._odom_msg.twist.twist.angular.z = omega

        self._odom_pub.publish(self._odom_msg)

    def _watchdog_check(self):
        if self._data_stale:
            return

        elapsed_sec = (self.get_clock().now() - self._last_data_time).nanoseconds / 1e9

        if elapsed_sec > self._timeout_sec:
            self.get_logger().warn(f"TIMEOUT! Nessun dato ruote da >{self._timeout_sec}s. Azzero velocità.")
            self._data_stale = True
            self._calculate_and_publish(0.0, 0.0)


def main(args=None):
    rclpy.init(args=args)
    node = WheelOdometryNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
