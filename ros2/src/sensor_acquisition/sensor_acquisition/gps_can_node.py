import threading
import can
import cantools
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import NavSatFix, NavSatStatus

# Acquisizione GPS via CAN


class GpsCanNode(Node):

    def __init__(self):
        super().__init__('gps_can_node')

        self.declare_parameter('can_interface',    'can0')
        self.declare_parameter('dbc_file',         '')
        self.declare_parameter('frame_id',         'gps_link')
        self.declare_parameter('gps_fix_topic',    '/gps/fix')
        self.declare_parameter('can_id_lat_lon',   0x200)
        self.declare_parameter('signal_latitude',  'Latitude')
        self.declare_parameter('signal_longitude', 'Longitude')

        self._iface       = self.get_parameter('can_interface').value
        self._dbc_path    = self.get_parameter('dbc_file').value
        self._frame_id    = self.get_parameter('frame_id').value
        self._fix_topic   = self.get_parameter('gps_fix_topic').value
        self._id_position = self.get_parameter('can_id_lat_lon').value
        self._sig_lat     = self.get_parameter('signal_latitude').value
        self._sig_lon     = self.get_parameter('signal_longitude').value

        if not self._dbc_path:
            self.get_logger().fatal('Parametro dbc_file non specificato! Il nodo terminerà.')
            raise ValueError('dbc_file parameter is required.')

        try:
            self._db = cantools.database.load_file(self._dbc_path, strict=False)
            self.get_logger().info(f'DBC caricato: {self._dbc_path}')
        except Exception as e:
            self.get_logger().fatal(f'Impossibile caricare il DBC "{self._dbc_path}": {e}')
            raise

        try:
            msg_def = self._db.get_message_by_frame_id(self._id_position)
            self.get_logger().info(
                f'ID CAN 0x{self._id_position:03X} → messaggio DBC "{msg_def.name}"'
            )
        except KeyError:
            self.get_logger().fatal(
                f'ID CAN 0x{self._id_position:03X} non presente nel DBC. '
                f'Verificare il parametro can_id_lat_lon.'
            )
            raise RuntimeError(f'CAN ID 0x{self._id_position:03X} not found in DBC.')

        self._latitude  = 0.0
        self._longitude = 0.0
        self._lock = threading.Lock()

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self._fix_pub = self.create_publisher(NavSatFix, self._fix_topic, qos)

        self._running = True
        self._can_thread = threading.Thread(target=self._can_reader_loop, daemon=True)
        self._can_thread.start()

        self.get_logger().info(
            f'gps_can_node avviato — interfaccia: {self._iface} | topic: {self._fix_topic}'
        )

    def _can_reader_loop(self):
        try:
            bus = can.Bus(interface='socketcan', channel=self._iface)
        except Exception as e:
            self.get_logger().error(f'Errore apertura bus CAN "{self._iface}": {e}')
            return

        while self._running:
            try:
                msg = bus.recv(timeout=1.0)
                if msg is None:
                    continue

                if msg.arbitration_id != self._id_position:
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
            self.get_logger().warn(f'Errore decodifica DBC ID=0x{msg.arbitration_id:03X}: {e}')
            return

        lat = d.get(self._sig_lat)
        lon = d.get(self._sig_lon)
        if lat is None or lon is None:
            self.get_logger().warn(
                f'Segnali "{self._sig_lat}" o "{self._sig_lon}" non trovati '
                f'nel messaggio DBC LAT_LON. Verificare il DBC.'
            )
            return

        with self._lock:
            self._latitude  = float(lat)
            self._longitude = float(lon)
            self._publish_fix(msg.timestamp)

    def _publish_fix(self, can_timestamp: float):
        """Pubblica il NavSatFix col timestamp hardware SocketCAN del frame,
        coerente con quello di IMU e odometria."""
        fix_msg = NavSatFix()

        stamp_sec     = int(can_timestamp)
        stamp_nanosec = int((can_timestamp - stamp_sec) * 1e9)
        fix_msg.header.stamp.sec     = stamp_sec
        fix_msg.header.stamp.nanosec = stamp_nanosec
        fix_msg.header.frame_id = self._frame_id

        fix_msg.status = NavSatStatus()
        fix_msg.status.service = NavSatStatus.SERVICE_GPS

        # Null Island
        null_island = (abs(self._latitude) < 0.01 and abs(self._longitude) < 0.01)
        if null_island:
            fix_msg.status.status = NavSatStatus.STATUS_NO_FIX
            self.get_logger().warn(
                'Coordinate (0,0) ricevute — forzato STATUS_NO_FIX (possibile perdita segnale GPS).',
                throttle_duration_sec=5.0
            )
        else:
            fix_msg.status.status = NavSatStatus.STATUS_FIX

        fix_msg.latitude  = self._latitude
        fix_msg.longitude = self._longitude
        fix_msg.altitude  = 0.0

        # ~3 m di errore orizzontale del ricevitore
        pos_var = 2.5
        fix_msg.position_covariance = [
            pos_var, 0.0,     0.0,
            0.0,     pos_var, 0.0,
            0.0,     0.0,     pos_var * 9.0,
        ]
        fix_msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN

        self._fix_pub.publish(fix_msg)

    def destroy_node(self):
        self._running = False
        self._can_thread.join(timeout=2.0)
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = GpsCanNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
