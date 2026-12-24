import math
import threading
import can
import cantools
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu
from std_msgs.msg import Header

G_TO_MS2 = 9.80665
DEG_TO_RAD = math.pi / 180.0

# L'IMU manda 3 frame CAN per ogni campione, a 100 Hz (un ciclo ogni 10 ms).
# Se un frame arriva più di 5 ms dopo il primo, è considerato perso.
FRAME_WINDOW_SEC = 0.005


class ImuCanNode(Node):

    def __init__(self):
        super().__init__('imu_can_node')

        self.declare_parameter('can_interface',           'can0')
        self.declare_parameter('dbc_file',                '')
        self.declare_parameter('can_id_accel_x_rollrate', 0x80)
        self.declare_parameter('can_id_accel_xy_yawrate', 0x70)
        self.declare_parameter('can_id_accel_z',          0x576)
        self.declare_parameter('frame_id',                'imu_link')
        self.declare_parameter('accel_covariance',        0.0025) # DA VERIFICARE
        self.declare_parameter('gyro_covariance',         0.00025) # DA VERIFICARE

        self._iface    = self.get_parameter('can_interface').value
        self._dbc_path = self.get_parameter('dbc_file').value
        self._id_80    = self.get_parameter('can_id_accel_x_rollrate').value
        self._id_70    = self.get_parameter('can_id_accel_xy_yawrate').value
        self._id_576   = self.get_parameter('can_id_accel_z').value
        self._frame_id = self.get_parameter('frame_id').value
        self._accel_cov = self.get_parameter('accel_covariance').value
        self._gyro_cov  = self.get_parameter('gyro_covariance').value

        if not self._dbc_path:
            self.get_logger().fatal('Parametro dbc_file non specificato! Il nodo terminerà.')
            raise ValueError('dbc_file parameter is required.')

        try:
            self._db = cantools.database.load_file(self._dbc_path, strict=False)
            self.get_logger().info(f'DBC caricato correttamente: {self._dbc_path}')
        except Exception as e:
            self.get_logger().fatal(f'Impossibile caricare il DBC "{self._dbc_path}": {e}')
            raise

        self._lock = threading.Lock()

        self._ax = 0.0
        self._ay = 0.0
        self._az = G_TO_MS2
        self._roll_rate = 0.0
        self._yaw_rate  = 0.0

        self._received_80  = False
        self._received_70  = False
        self._received_576 = False

        self._batch_timestamp: float = 0.0

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self._imu_pub = self.create_publisher(Imu, '/imu/data', qos)

        self._running = True
        self._can_thread = threading.Thread(target=self._can_reader_loop, daemon=True)
        self._can_thread.start()

        self.get_logger().info(f'imu_can_node avviato su {self._iface}')

    def _can_reader_loop(self):
        try:
            bus = can.Bus(interface='socketcan', channel=self._iface)
        except Exception as e:
            self.get_logger().error(f'Impossibile aprire il bus CAN "{self._iface}": {e}')
            return

        target_ids = {self._id_80, self._id_70, self._id_576}

        while self._running:
            try:
                msg = bus.recv(timeout=1.0)
                if msg is None:
                    continue

                if msg.arbitration_id not in target_ids:
                    continue

                self._decode_with_dbc(msg)
                self._publish_imu()

            except can.CanError as e:
                self.get_logger().warn(f'Errore CAN: {e}')
            except Exception as e:
                self.get_logger().warn(f'Errore nel loop CAN: {e}')

        bus.shutdown()

    def _decode_with_dbc(self, msg: can.Message):
        """Raccoglie i 3 frame CAN di un campione. Se un frame arriva troppo
        tardi (>5 ms), il campione incompleto viene scartato e si riparte."""
        try:
            d = self._db.decode_message(msg.arbitration_id, msg.data)
        except Exception as e:
            self.get_logger().warn(f'Errore decodifica DBC ID=0x{msg.arbitration_id:03X}: {e}')
            return

        with self._lock:
            batch_is_empty = not (self._received_80 or self._received_70 or self._received_576)

            if batch_is_empty:
                self._batch_timestamp = msg.timestamp
            elif abs(msg.timestamp - self._batch_timestamp) > FRAME_WINDOW_SEC:
                self.get_logger().warn(
                    f'Frame CAN fuori finestra ({abs(msg.timestamp - self._batch_timestamp)*1000:.1f} ms). '
                    f'Batch incompleto scartato, resync al nuovo ciclo.'
                )
                self._received_80  = False
                self._received_70  = False
                self._received_576 = False
                self._batch_timestamp = msg.timestamp

            if msg.arbitration_id == self._id_80:
                self._ax        = d.get('Acc_Xaxis', 0.0) * G_TO_MS2
                self._roll_rate = d.get('Roll_rate', 0.0) * DEG_TO_RAD
                self._received_80 = True

            elif msg.arbitration_id == self._id_70:
                self._ay       = d.get('Acc_Yaxis', 0.0) * G_TO_MS2
                self._yaw_rate = d.get('Yaw_Rate',  0.0) * DEG_TO_RAD
                self._received_70 = True

            elif msg.arbitration_id == self._id_576:
                self._az = d.get('Acc_Zaxis', 0.0) * G_TO_MS2
                self._received_576 = True

    def _publish_imu(self):
        """Pubblica un Imu solo a batch completo (misura atomica sui 5 assi).
           https://docs.ros2.org/foxy/api/sensor_msgs/msg/Imu.html"""
        with self._lock:
            if not (self._received_80 and self._received_70 and self._received_576):
                return

            ax, ay, az = self._ax, self._ay, self._az
            roll_rate, yaw_rate = self._roll_rate, self._yaw_rate
            batch_ts = self._batch_timestamp

            self._received_80  = False
            self._received_70  = False
            self._received_576 = False

        imu_msg = Imu()
        imu_msg.header = Header()
        imu_msg.header.frame_id = self._frame_id

        stamp_sec     = int(batch_ts)
        stamp_nanosec = int((batch_ts - stamp_sec) * 1e9)
        imu_msg.header.stamp.sec     = stamp_sec
        imu_msg.header.stamp.nanosec = stamp_nanosec

        imu_msg.orientation.w = 1.0
        imu_msg.orientation_covariance[0] = -1.0

        imu_msg.angular_velocity.x = roll_rate
        imu_msg.angular_velocity.y = 0.0   
        imu_msg.angular_velocity.z = yaw_rate

        imu_msg.angular_velocity_covariance[0] = self._gyro_cov
        imu_msg.angular_velocity_covariance[4] = 1e6   # pitch rate non misurato
        imu_msg.angular_velocity_covariance[8] = self._gyro_cov

        imu_msg.linear_acceleration.x = ax
        imu_msg.linear_acceleration.y = ay
        imu_msg.linear_acceleration.z = az

        imu_msg.linear_acceleration_covariance[0] = self._accel_cov
        imu_msg.linear_acceleration_covariance[4] = self._accel_cov
        imu_msg.linear_acceleration_covariance[8] = self._accel_cov

        self._imu_pub.publish(imu_msg)

    def destroy_node(self):
        self._running = False
        self._can_thread.join(timeout=2.0)
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ImuCanNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
