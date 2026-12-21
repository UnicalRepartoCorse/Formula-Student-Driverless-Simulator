"""
Pure Pursuit per il testing dei planner, non per la produzione.

Geometria all'asse posteriore: la formula delta = atan(2 L y / ld^2) vale solo se il target e'
misurato dall'asse posteriore. Odometria e /planning/trajectory sono al CoG, quindi entrambi
vengono arretrati di lr lungo lo yaw. Calcolata dal CoG (versione precedente, pure_pursuit_old.py)
l'auto si assestava all'interno delle curve di circa lr * ld * kappa (0.5 m nella chicane,
log del 2026-11-26).

- Lookahead lungo il path (arco), proporzionale alla velocita' e limitato.
- Oltre la fine del path il target prosegue lungo l'ultimo heading: mai un target dietro l'auto.
- Velocita' dalla curvatura del path (a_lat) con anticipo di frenata, non dallo sterzo: il tempo
  sul giro dipende dal path, non dalle oscillazioni del controllore.
- Path vecchio di path_timeout secondi o assente: freno.
- Solo per il testing: dopo la fine giro di rrt_node (lap_topic), al primo Path su global_path_topic
  (pronto quando global_node finisce il calcolo) passa a seguire la raceline e ignora path_topic.
Diagnostica: errore laterale su /control/cross_track_error, punto di lookahead su /viz/lookahead.
"""
import math

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from nav_msgs.msg import Path, Odometry
from fs_msgs.msg import ControlCommand
from std_msgs.msg import Bool, Float32
from tf2_ros import TransformBroadcaster
from geometry_msgs.msg import TransformStamped
from visualization_msgs.msg import Marker


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class PathRef:
    """
    Path all'asse posteriore con heading, ascissa curvilinea e curvatura per punto.
    yaw None: punti senza heading (centerline, o rrt_node senza stati), gia' riferiti come sono:
    heading dalla geometria e nessuno spostamento.
    Path chiuso (ultimo punto sul primo, entro 1 cm, come il giro di global_node): ascissa circolare, cioe'
    ricerca, lookahead e limite di velocita' proseguono oltre la giunzione.
    """

    def __init__(self, xy, yaw, lr):
        xy = np.asarray(xy, dtype=float)
        self.closed = len(xy) > 2 and float(np.hypot(*(xy[-1] - xy[0]))) < 0.01
        if yaw is None:
            d = np.diff(xy, axis=0)
            th = np.arctan2(d[:, 1], d[:, 0])
            th = np.append(th, th[0] if self.closed else th[-1])
        else:
            th = np.asarray(yaw, dtype=float)
            xy = xy - lr * np.column_stack((np.cos(th), np.sin(th)))  # CoG -> asse posteriore
        ds = np.hypot(*np.diff(xy, axis=0).T)
        self.xy = xy
        self.th = th
        self.s = np.concatenate(([0.0], np.cumsum(ds)))
        dth = (np.diff(th) + math.pi) % (2.0 * math.pi) - math.pi
        k = dth / np.maximum(ds, 1e-6)
        self.k = np.append(k, (k[0] if self.closed else k[-1]) if len(k) else 0.0)

    def nearest(self, p, prev=None, back=1.0, ahead=4.0):
        """Indice del punto piu' vicino; con prev cerca solo in [s_prev - back, s_prev + ahead] (avanzamento)."""
        d2 = ((self.xy - p) ** 2).sum(axis=1)
        if prev is not None:
            s0 = self.s[prev]
            if self.closed:
                d = (self.s - s0) % self.s[-1]
                mask = (d <= ahead) | (d >= self.s[-1] - back)
            else:
                mask = (self.s >= s0 - back) & (self.s <= s0 + ahead)
            d2 = np.where(mask, d2, np.inf)
        return int(np.argmin(d2))

    def point_at(self, s):
        """Punto all'ascissa s; oltre la fine prosegue lungo l'ultimo heading (path chiuso: ricomincia il giro)."""
        if self.closed:
            s %= self.s[-1]
        elif s >= self.s[-1]:
            extra = s - self.s[-1]
            return self.xy[-1] + extra * np.array([math.cos(self.th[-1]), math.sin(self.th[-1])])
        j = int(np.searchsorted(self.s, s, side='right'))
        j = min(max(j, 1), len(self.s) - 1)
        t = (s - self.s[j - 1]) / max(self.s[j] - self.s[j - 1], 1e-9)
        return self.xy[j - 1] + t * (self.xy[j] - self.xy[j - 1])

    def cross_track(self, p, i):
        """Errore laterale con segno (> 0: auto a sinistra del path)."""
        return float(-(p[0] - self.xy[i, 0]) * math.sin(self.th[i]) + (p[1] - self.xy[i, 1]) * math.cos(self.th[i]))

    def speed_limit(self, i, v_max, v_min, a_lat, a_brake):
        """
        Velocita' ammessa ora: in ogni punto davanti v = min(v_max, sqrt(a_lat/|k|)),
        raggiungibile frenando a a_brake sulla distanza che manca.
        """
        if self.closed:
            k, dist = np.abs(self.k), (self.s - self.s[i]) % self.s[-1]
        else:
            k, dist = np.abs(self.k[i:]), self.s[i:] - self.s[i]
        v_curve = np.minimum(v_max, np.sqrt(a_lat / np.maximum(k, 1e-6)))
        return float(max(v_min, min(v_max, np.sqrt(v_curve ** 2 + 2.0 * a_brake * dist).min())))


def steer_to(rear, yaw, target, wheelbase, delta_max):
    """Pure pursuit dall'asse posteriore: delta = atan(2 L y / ld^2), y laterale nel frame dell'auto."""
    dx, dy = target[0] - rear[0], target[1] - rear[1]
    c, s = math.cos(yaw), math.sin(yaw)
    lx, ly = c * dx + s * dy, -s * dx + c * dy
    ld2 = lx * lx + ly * ly
    if ld2 < 1e-6:
        return 0.0
    return max(-delta_max, min(delta_max, math.atan2(2.0 * wheelbase * ly, ld2)))


class PurePursuitNode(Node):

    def __init__(self):
        super().__init__('pure_pursuit_controller')

        # Veicolo: stessi valori di rrt_node
        self.declare_parameter('wheelbase', 1.58)                    # m
        self.declare_parameter('max_steering_angle', math.radians(21.4))  # rad alla ruota
        self.declare_parameter('lr', 0.745)                          # m, CoG -> asse posteriore (rrt_node)
        # Lookahead: ld = clip(gain * v, min, max), misurato lungo il path
        self.declare_parameter('lookahead_gain', 0.4)                # s
        self.declare_parameter('lookahead_min', 2.0)                 # m
        self.declare_parameter('lookahead_max', 5.0)                 # m
        # Velocita'
        self.declare_parameter('v_max', 10)                         # m/s
        self.declare_parameter('v_min', 1.0)                         # m/s
        self.declare_parameter('a_lat', 4.0)       # m/s^2, limite del modello cinematico misurato sui log
        self.declare_parameter('a_brake', 4.0)                       # m/s^2, anticipo di frenata
        self.declare_parameter('kp_throttle', 0.4)
        self.declare_parameter('kp_brake', 0.2)
        # m/s: freno solo oltre questa velocita' in eccesso, sotto si va in folle. Senza, sui rettilinei
        # acceleratore e freno si alternavano ogni tick (±0.3 m/s, log 2026-11-28 13:15)
        self.declare_parameter('brake_deadband', 0.5)
        # Sicurezza e ingressi
        self.declare_parameter('path_timeout', 2.0)  # s: oltre, path considerato vecchio e freno
        self.declare_parameter('path_topic', '/planning/trajectory')  # '/track/centerline' per seguire la centerline
        self.declare_parameter('rate', 20.0)                         # Hz
        # shortcut: passaggio automatico alla raceline solo per il testing; da sostituire con l'arbitraggio global/local
        self.declare_parameter('lap_topic', '/planning/lap_completed')            # fine giro da rrt_node
        self.declare_parameter('global_path_topic', '/planning/global_trajectory')  # raceline di global_node

        self.path = None
        self.path_time = None
        self.idx = None
        self.pose = None  # (x, y, yaw) al CoG
        self.speed = 0.0
        self.lap_time = None   # fine del giro 1
        self.on_global = False

        self.create_subscription(Path, self.get_parameter('path_topic').value, self.path_callback, 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Bool, self.get_parameter('lap_topic').value, self.lap_callback, latched)
        self.create_subscription(Path, self.get_parameter('global_path_topic').value, self.global_path_callback, 10)
        self.create_subscription(Odometry, '/fsds/testing_only/odom', self.odom_callback, 10)
        self.cmd_pub = self.create_publisher(ControlCommand, '/fsds/control_command', 10)
        self.cte_pub = self.create_publisher(Float32, '/control/cross_track_error', 10)
        self.look_pub = self.create_publisher(Marker, '/viz/lookahead', 10)
        self.car_viz_pub = self.create_publisher(Marker, '/viz/car_model', 10)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.create_timer(1.0 / self.get_parameter('rate').value, self.control_loop)
        self.create_timer(1.0, self.publish_car_model)  # 1 Hz: basta per RViz avviato dopo il nodo
        self.get_logger().info("Pure Pursuit (testing dei planner) avviato.")

    def param(self, name):
        return self.get_parameter(name).value

    # ------------------------------------------------------------------ ingressi

    def path_callback(self, msg):
        if not self.on_global:
            self.set_path(msg)

    def lap_callback(self, msg):
        if msg.data and self.lap_time is None:
            self.lap_time = self.get_clock().now()
            self.get_logger().info('Fine giro: raceline seguita appena pubblicata.')

    def global_path_callback(self, msg):
        if not self.on_global and self.lap_time is not None:
            self.on_global = True
            self.get_logger().info(f"Passaggio alla raceline ({self.param('global_path_topic')}).")
        if self.on_global:
            self.set_path(msg)

    def set_path(self, msg):
        if len(msg.poses) < 2:
            self.path = None
            return
        xy = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        q = [p.pose.orientation for p in msg.poses]
        # shortcut: un path tutto con orientazione identita' e' trattato come senza heading; un path
        # pubblicato con yaw esattamente 0 ovunque resta non arretrato (errore solo longitudinale, lr).
        has_yaw = any(abs(o.z) > 1e-9 or abs(o.w - 1.0) > 1e-9 for o in q)
        yaw = [yaw_from_quat(o) for o in q] if has_yaw else None
        self.path = PathRef(xy, yaw, self.param('lr'))
        self.path_time = self.get_clock().now()
        self.idx = None

    def odom_callback(self, msg):
        p = msg.pose.pose
        self.pose = (p.position.x, p.position.y, yaw_from_quat(p.orientation))
        self.speed = math.hypot(msg.twist.twist.linear.x, msg.twist.twist.linear.y)
        self.publish_car_tf(msg)

    # ------------------------------------------------------------------ controllo

    def control_loop(self):
        cmd = ControlCommand()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = 'driverless_car'

        stale = self.path_time is None or \
            (self.get_clock().now() - self.path_time).nanoseconds * 1e-9 > self.param('path_timeout')
        if self.path is None or self.pose is None or stale:
            cmd.throttle, cmd.steering, cmd.brake = 0.0, 0.0, 1.0
            self.cmd_pub.publish(cmd)
            return

        x, y, yaw = self.pose
        lr, wb, dmax = self.param('lr'), self.param('wheelbase'), self.param('max_steering_angle')
        rear = np.array([x - lr * math.cos(yaw), y - lr * math.sin(yaw)])
        path = self.path

        self.idx = path.nearest(rear, self.idx, ahead=4.0 + self.speed)  # finestra > 1 s di strada: regge un ciclo saltato
        ld = min(self.param('lookahead_max'), max(self.param('lookahead_min'), self.param('lookahead_gain') * self.speed))
        target = path.point_at(path.s[self.idx] + ld)
        delta = steer_to(rear, yaw, target, wb, dmax)

        v_ref = path.speed_limit(self.idx, self.param('v_max'), self.param('v_min'), self.param('a_lat'), self.param('a_brake'))
        err = v_ref - self.speed
        cmd.steering = -float(delta / dmax)  # FSDS: positivo = destra
        if err > 0.0:
            cmd.throttle, cmd.brake = float(min(1.0, self.param('kp_throttle') * err)), 0.0
        elif err < -self.param('brake_deadband'):
            cmd.throttle, cmd.brake = 0.0, float(min(1.0, -self.param('kp_brake') * (err + self.param('brake_deadband'))))
        else:
            cmd.throttle, cmd.brake = 0.0, 0.0
        self.cmd_pub.publish(cmd)

        cte = path.cross_track(rear, self.idx)
        self.cte_pub.publish(Float32(data=cte))
        self.publish_lookahead(target)
        self.get_logger().info(
            f"sterzo {cmd.steering:+.2f}  v {self.speed:.1f}/{v_ref:.1f} m/s  ld {ld:.1f} m  errore laterale {cte:+.2f} m",
            throttle_duration_sec=1.0)

    # ------------------------------------------------------------------ RViz

    def publish_lookahead(self, target):
        m = Marker()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'fsds/map'
        m.ns, m.id, m.type, m.action = 'lookahead', 0, Marker.SPHERE, Marker.ADD
        m.pose.position.x, m.pose.position.y = float(target[0]), float(target[1])
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = 0.4
        m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.0, 1.0, 0.9
        self.look_pub.publish(m)

    def publish_car_tf(self, msg):
        """TF fsds/map -> fsds/FSCar a ogni odometria: e' lui a muovere la sagoma in RViz."""
        t = TransformStamped()
        t.header.stamp = msg.header.stamp
        t.header.frame_id = 'fsds/map'
        t.child_frame_id = 'fsds/FSCar'
        t.transform.translation.x = msg.pose.pose.position.x
        t.transform.translation.y = msg.pose.pose.position.y
        t.transform.translation.z = msg.pose.pose.position.z
        t.transform.rotation = msg.pose.pose.orientation
        self.tf_broadcaster.sendTransform(t)

    def publish_car_model(self):
        """Sagoma dell'auto, fissa in fsds/FSCar: frame_locked la fa seguire il TF a ogni frame di RViz."""
        m = Marker()
        m.header.frame_id = 'fsds/FSCar'  # stamp 0: RViz usa l'ultimo TF disponibile
        m.ns, m.id, m.type, m.action = 'car', 0, Marker.CUBE, Marker.ADD
        m.frame_locked = True
        m.scale.x, m.scale.y, m.scale.z = 2.0, 1.2, 0.6
        m.pose.position.x, m.pose.position.z = 0.75, 0.3
        m.pose.orientation.w = 1.0
        m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.3, 0.0, 0.8
        self.car_viz_pub.publish(m)

def main(args=None):
    rclpy.init(args=args)
    node = PurePursuitNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
