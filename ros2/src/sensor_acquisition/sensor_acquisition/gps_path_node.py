import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import NavSatFix
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped

EARTH_RADIUS = 6_371_000.0


class GpsPathNode(Node):

    def __init__(self):
        super().__init__('gps_path')

        self.declare_parameter('frame_id', 'odom')
        self.declare_parameter('gps_topic', '/gps/fix')
        self.declare_parameter('path_topic', '/gps/path')

        self._frame_id = self.get_parameter('frame_id').value
        gps_topic = self.get_parameter('gps_topic').value
        path_topic = self.get_parameter('path_topic').value

        pub_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._path_pub = self.create_publisher(Path, path_topic, pub_qos)

        sub_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self._gps_sub = self.create_subscription(
            NavSatFix,
            gps_topic,
            self._gps_callback,
            sub_qos
        )

        self._lat0 = None
        self._lon0 = None
        self._cos_lat0 = None
        self._fix_count = 0

        self._path = Path()
        self._path.header.frame_id = self._frame_id

        self.get_logger().info(f'GPS Path node avviato: {gps_topic} → {path_topic}')

    def _gps_callback(self, msg: NavSatFix):
        lat = msg.latitude
        lon = msg.longitude

        if lat == 0.0 and lon == 0.0:
            return

        self._fix_count += 1

        if self._lat0 is None:
            self._lat0 = lat
            self._lon0 = lon
            self._cos_lat0 = math.cos(math.radians(lat))
            self.get_logger().info(f'Origine GPS impostata: lat={lat:.7f}, lon={lon:.7f}')

        # Proiezione piana ENU
        x = (lon - self._lon0) * self._cos_lat0 * (math.pi / 180.0) * EARTH_RADIUS
        y = (lat - self._lat0) * (math.pi / 180.0) * EARTH_RADIUS

        if self._fix_count % 100 == 0:
            self.get_logger().info(f'Fix GPS #{self._fix_count}: x={x:.1f}m, y={y:.1f}m')

        # https://docs.ros2.org/foxy/api/geometry_msgs/msg/PoseStamped.html
        pose = PoseStamped()
        pose.header.stamp = msg.header.stamp
        pose.header.frame_id = self._frame_id
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.position.z = 0.0
        pose.pose.orientation.w = 1.0

        self._path.poses.append(pose)
        self._path.header.stamp = msg.header.stamp
        self._path_pub.publish(self._path)


def main(args=None):
    rclpy.init(args=args)
    node = GpsPathNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
