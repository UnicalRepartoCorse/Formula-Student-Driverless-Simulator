import threading
import can
import cantools
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState


class WheelCanNode(Node):

    def __init__(self):
        super().__init__('wheel_can_node')

        self.declare_parameter('can_interface',    'can0')
        self.declare_parameter('dbc_file',         '')
        self.declare_parameter('can_id_wheel_rpm', 0x40)
        self.declare_parameter('wheel_rpm_topic',  '/wheel_rpm')

        self._iface    = self.get_parameter('can_interface').value
        self._dbc_path = self.get_parameter('dbc_file').value
        self._can_id   = self.get_parameter('can_id_wheel_rpm').value
        self._topic    = self.get_parameter('wheel_rpm_topic').value

        if not self._dbc_path:
            self.get_logger().fatal('Parametro dbc_file non specificato!')
            raise ValueError('dbc_file parameter is required.')

        try:
            self._db = cantools.database.load_file(self._dbc_path, strict=False)
            self.get_logger().info(f'DBC caricato: {self._dbc_path}')
        except Exception as e:
            self.get_logger().fatal(f'Errore caricamento DBC: {e}')
            raise

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self._rpm_pub = self.create_publisher(JointState, self._topic, qos)

        self._running = True
        self._can_thread = threading.Thread(target=self._can_reader_loop, daemon=True)
        self._can_thread.start()

        self.get_logger().info(f'wheel_can_node avviato su {self._iface}')

    def _can_reader_loop(self):
        try:
            bus = can.Bus(interface='socketcan', channel=self._iface)
        except Exception as e:
            self.get_logger().error(f'Errore apertura bus CAN {self._iface}: {e}')
            return

        while self._running:
            try:
                msg = bus.recv(timeout=1.0)
                if msg is None:
                    continue

                if msg.arbitration_id != self._can_id:
                    continue

                self._decode_and_publish(msg)

            except can.CanError as e:
                self.get_logger().warn(f'Errore CAN: {e}')
            except Exception as e:
                self.get_logger().warn(f'Errore nel loop CAN: {e}')

        bus.shutdown()

    def _decode_and_publish(self, msg: can.Message):
        try:
            d = self._db.decode_message(msg.arbitration_id, msg.data)
        except Exception as e:
            self.get_logger().warn(f'Errore decodifica DBC ID 0x{msg.arbitration_id:03X}: {e}')
            return

        rpm_sx = d.get('RPM_SX')
        rpm_dx = d.get('RPM_DX')

        if rpm_sx is None or rpm_dx is None:
            return

        out_msg = JointState()

        stamp_sec     = int(msg.timestamp)
        stamp_nanosec = int((msg.timestamp - stamp_sec) * 1e9)
        out_msg.header.stamp.sec     = stamp_sec
        out_msg.header.stamp.nanosec = stamp_nanosec
        out_msg.header.frame_id = 'base_link'

        out_msg.name     = ['wheel_left', 'wheel_right']
        out_msg.velocity = [float(rpm_sx), float(rpm_dx)]   # RPM

        self._rpm_pub.publish(out_msg)

    def destroy_node(self):
        self._running = False
        self._can_thread.join(timeout=2.0)
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = WheelCanNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
