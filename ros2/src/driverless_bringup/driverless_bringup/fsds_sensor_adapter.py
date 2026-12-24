"""
Adattatore FSDS -> topic dei sensori della vettura (solo simulazione).

In simulazione i nodi CAN (imu_can, gps_can, wheel_can) non girano: questo nodo pubblica gli stessi
topic, frame e covarianze, cosi' wheel_odometry, gli EKF e navsat_transform restano quelli della vettura.

  /imu/data  (sensor_msgs/Imu, frame imu_link)      yaw rate
  /wheel_rpm (sensor_msgs/JointState, RPM motore)    velocita' ruote, stesso valore sulle due ruote
  /gps/fix   (sensor_msgs/NavSatFix, frame gps_link) dal GPS di FSDS

Perche' velocita' e yaw rate vengono dalla posa vera (sensor_source = ground_truth, default)
--------------------------------------------------------------------------------------------
Misurato su un giro registrato (calibrazione_fsds.py): FSDS su Windows gira a ~10 fps, ma ogni frame
fa avanzare la fisica sempre di 1/30 s, mentre i timestamp avanzano del tempo reale del frame
(~100 ms). Le velocita' di FSDS (GSS, twist) sono nel tempo della fisica: rispetto ai timestamp
risultano ~3 volte troppo alte, con un fattore che cambia con gli fps (2.9 in quel giro, 3.6 in un
altro). Lo yaw rate dell'IMU e' a sua volta in un'altra scala (~1.04-1.13). Nessun fattore fisso li
corregge. La posa vera e il GPS di FSDS sono invece coerenti con i timestamp (errore GPS 0.00 m).

Velocita' e yaw rate vengono quindi ricavati dalla posa vera, sullo spostamento tra il frame attuale e
quello di gt_window frame prima (default 3), con il timestamp all'inizio della finestra, piu' rumore
gaussiano: sensori coerenti per costruzione con GPS e orologio. Mediare su 3 frame toglie i salti
dovuti alla durata irregolare dei frame (60-150 ms). Con un EKF simulato sul giro registrato: errore
laterale 0.08 m rms (max 0.19), yaw 1.8 gradi rms (con un frame e timestamp al centro: 0.25 m e 4
gradi). I ~2 gradi di yaw che restano sono lo slittamento in curva: l'odometria ruote, come sulla
vettura, non misura la velocita' laterale. Il GPS resta quello di
FSDS. sensor_source:=fsds usa invece GSS e IMU di FSDS (con gss_scale e imu_yaw_scale).

Il bridge ripubblica ogni campione ~20 volte: qui si pubblica una sola volta per timestamp.
I messaggi tengono l'ora di FSDS (stessa base di /clock del bridge); restamp:=true mette l'ora di
ricezione, da usare solo con use_sim_time spento.
"""
import math
import random
from collections import deque

import rclpy
import rclpy.clock
from builtin_interfaces.msg import Time
from geometry_msgs.msg import TwistWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, JointState, NavSatFix, NavSatStatus


def to_sec(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def to_stamp(t):
    sec = int(math.floor(t))
    return Time(sec=sec, nanosec=int(round((t - sec) * 1e9)) % 1_000_000_000)


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def motion_between(prev, cur):
    """prev, cur = (t, x, y, yaw). Restituisce (t_inizio, v_longitudinale, yaw_rate) o None.

    Il timestamp e' l'inizio dell'intervallo: l'EKF tiene la misura costante da quell'istante alla
    misura successiva, quindi integra esattamente lo spostamento avvenuto. La misura arriva un frame
    dopo: gli EKF la fondono nel passato (smooth_lagged_data)."""
    dt = cur[0] - prev[0]
    if dt <= 1e-4:
        return None
    dyaw = wrap(cur[3] - prev[3])
    heading = prev[3] + 0.5 * dyaw
    dx, dy = cur[1] - prev[1], cur[2] - prev[2]
    v = (dx * math.cos(heading) + dy * math.sin(heading)) / dt
    return prev[0], v, dyaw / dt


class FsdsSensorAdapter(Node):

    def __init__(self):
        super().__init__('fsds_sensor_adapter')

        # Stessi valori di sensor_params.yaml e dei nodi CAN
        self.declare_parameter('wheel_radius', 0.2425)       # m
        self.declare_parameter('gear_ratio', 4.9)            # motore -> ruota
        self.declare_parameter('imu_frame_id', 'imu_link')
        self.declare_parameter('gps_frame_id', 'gps_link')
        self.declare_parameter('accel_covariance', 0.0025)   # (m/s^2)^2
        self.declare_parameter('gyro_covariance', 0.00025)   # (rad/s)^2
        self.declare_parameter('gps_position_variance', 2.5) # m^2, come gps_can_node
        self.declare_parameter('sensor_source', 'ground_truth')  # ground_truth | fsds
        self.declare_parameter('speed_noise', 0.05)          # m/s, deviazione standard (ground_truth)
        self.declare_parameter('yaw_rate_noise', 0.005)      # rad/s, deviazione standard (ground_truth)
        self.declare_parameter('gt_window', 3)               # frame su cui calcolare velocita' e yaw rate
        self.declare_parameter('gss_scale', 1.0)             # solo sensor_source = fsds
        self.declare_parameter('imu_yaw_scale', 1.0)         # solo sensor_source = fsds
        self.declare_parameter('gps_delay', 0.0)             # s, anticipa il timestamp del GPS
        self.declare_parameter('restamp', False)             # ora di ricezione al posto di quella di FSDS
        self.declare_parameter('publish_clock', False)       # /clock lo pubblica gia' il bridge FSDS

        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self._ms_to_rpm = 60.0 * p('gear_ratio') / (2.0 * math.pi * p('wheel_radius'))
        self._imu_frame = p('imu_frame_id')
        self._gps_frame = p('gps_frame_id')
        self._acc_cov = p('accel_covariance')
        self._gyro_cov = p('gyro_covariance')
        self._gps_var = p('gps_position_variance')
        self._source = str(p('sensor_source')).strip().lower()
        if self._source not in ('ground_truth', 'fsds'):
            raise ValueError(f"sensor_source deve essere 'ground_truth' o 'fsds', non '{self._source}'")
        self._v_noise = float(p('speed_noise'))
        self._w_noise = float(p('yaw_rate_noise'))
        self._window = max(1, int(p('gt_window')))
        self._gss_scale = float(p('gss_scale'))
        self._imu_yaw_scale = float(p('imu_yaw_scale'))
        self._gps_delay = float(p('gps_delay'))
        self._restamp = bool(p('restamp'))

        self._clock_pub = self.create_publisher(Clock, '/clock', 10) if p('publish_clock') else None
        self._last_clock = -1.0
        if self._clock_pub is not None:
            self.create_timer(2.0, self._check_clock, clock=rclpy.clock.Clock())  # orologio di sistema

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self._imu_pub = self.create_publisher(Imu, '/imu/data', qos)
        self._gps_pub = self.create_publisher(NavSatFix, '/gps/fix', qos)
        self._rpm_pub = self.create_publisher(JointState, '/wheel_rpm', qos)

        self._last_imu_t = self._last_gss_t = self._last_gps_t = -1.0
        self._last_accel = None
        self._poses = deque(maxlen=self._window + 1)

        self.create_subscription(Imu, '/fsds/imu', self._fsds_imu_cb, 50)
        self.create_subscription(NavSatFix, '/fsds/gps', self._gps_cb, 10)
        if self._source == 'ground_truth':
            self.create_subscription(Odometry, '/fsds/testing_only/odom', self._gt_cb, 10)
        else:
            self.create_subscription(TwistWithCovarianceStamped, '/fsds/gss', self._gss_cb, 50)

        self.get_logger().info(
            f'Adattatore FSDS attivo, sensori da {self._source}: /imu/data, /wheel_rpm, /gps/fix '
            + (f'(finestra {self._window} frame, rumore v {self._v_noise} m/s, yaw rate {self._w_noise} rad/s)'
               if self._source == 'ground_truth'
               else f'(GSS x {self._gss_scale}, yaw rate x {self._imu_yaw_scale})'))

    # --- uscite ----------------------------------------------------------------------------
    def _stamp(self, t):
        return self.get_clock().now().to_msg() if self._restamp else to_stamp(t)

    def _publish_imu(self, t, wz):
        out = Imu()
        out.header.stamp = self._stamp(t)
        out.header.frame_id = self._imu_frame
        # Come imu_can_node: niente orientamento, pitch rate non misurato
        out.orientation.w = 1.0
        out.orientation_covariance[0] = -1.0
        out.angular_velocity.z = wz
        out.angular_velocity_covariance[0] = self._gyro_cov
        out.angular_velocity_covariance[4] = 1e6
        out.angular_velocity_covariance[8] = self._gyro_cov
        if self._last_accel is not None:
            out.linear_acceleration = self._last_accel
        else:
            out.linear_acceleration.z = 9.81
        for i in (0, 4, 8):
            out.linear_acceleration_covariance[i] = self._acc_cov
        self._imu_pub.publish(out)

    def _publish_rpm(self, t, v):
        rpm = v * self._ms_to_rpm
        out = JointState()
        out.header.stamp = self._stamp(t)
        out.header.frame_id = 'base_link'
        out.name = ['wheel_left', 'wheel_right']
        out.velocity = [rpm, rpm]
        self._rpm_pub.publish(out)

    # --- ingressi ---------------------------------------------------------------------------
    def _fsds_imu_cb(self, msg: Imu):
        t = to_sec(msg.header.stamp)
        if t <= self._last_imu_t:  # campione ripetuto dal bridge
            return
        self._last_imu_t = t
        self._last_accel = msg.linear_acceleration
        if self._clock_pub is not None and t > self._last_clock:
            self._last_clock = t
            self._clock_pub.publish(Clock(clock=msg.header.stamp))
        if self._source == 'fsds':
            self._publish_imu(t, msg.angular_velocity.z * self._imu_yaw_scale)

    def _gss_cb(self, msg: TwistWithCovarianceStamped):
        t = to_sec(msg.header.stamp)
        if t <= self._last_gss_t:
            return
        self._last_gss_t = t
        v = math.hypot(msg.twist.twist.linear.x, msg.twist.twist.linear.y) * self._gss_scale
        self._publish_rpm(t, v)

    def _gt_cb(self, msg: Odometry):
        t = to_sec(msg.header.stamp)
        p = msg.pose.pose
        if self._poses and t <= self._poses[-1][0]:  # messaggio ripetuto o vecchio
            return
        self._poses.append((t, p.position.x, p.position.y, yaw_of(p.orientation)))
        if len(self._poses) < 2:
            return
        m = motion_between(self._poses[0], self._poses[-1])
        if m is None:
            return
        tm, v, wz = m
        self._publish_rpm(tm, v + random.gauss(0.0, self._v_noise))
        self._publish_imu(tm, wz + random.gauss(0.0, self._w_noise))

    def _gps_cb(self, msg: NavSatFix):
        t = to_sec(msg.header.stamp)
        if t <= self._last_gps_t:
            return
        self._last_gps_t = t
        out = NavSatFix()
        out.header.stamp = self._stamp(t - self._gps_delay)
        out.header.frame_id = self._gps_frame
        out.status.service = NavSatStatus.SERVICE_GPS
        out.status.status = NavSatStatus.STATUS_FIX
        out.latitude = msg.latitude
        out.longitude = msg.longitude
        out.altitude = 0.0  # come gps_can_node (zero_altitude negli EKF)
        v = self._gps_var
        out.position_covariance = [v, 0.0, 0.0, 0.0, v, 0.0, 0.0, 0.0, 9.0 * v]
        out.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
        self._gps_pub.publish(out)

    def _check_clock(self):
        n = self.count_publishers('/clock')
        if n > 1:
            infos = self.get_publishers_info_by_topic('/clock')
            names = ', '.join(f'{i.node_namespace.rstrip("/")}/{i.node_name}' for i in infos)
            self.get_logger().warn(
                f"/clock ha {n} publisher ({names}): l'orologio salta avanti e indietro. "
                "Il bridge FSDS lo pubblica gia': lascia publish_clock:=false.", throttle_duration_sec=10.0)


def main(args=None):
    rclpy.init(args=args)
    node = FsdsSensorAdapter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
