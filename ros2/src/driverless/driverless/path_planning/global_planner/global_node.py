"""
Nodo ROS sottile del global planner: raccoglie i dati nel giro 1, a fine giro calcola la raceline
(raceline.plan_raceline) e la pubblica come Path chiuso.

Ingressi:
  coni           tutti i coni della pista (x, y, colore), letti in un solo punto (_read_cones): oggi
                 /fsds/testing_only/track, da sostituire con il database quando la sorgente è decisa
  centerline     /track/centerline di centerline_node, in fsds/map: i punti di ogni messaggio si accumulano
                 in memoria (centerline grezza) fino al calcolo, una volta sola al cm (da fermo il nodo
                 ripubblica la stessa centerline: memoria e log restano limitati alla pista coperta)
  fine giro      flag std_msgs/Bool di rrt_node (ri-incontro dei coni di partenza)
Uscita:
  /planning/global_trajectory  nav_msgs/Path in fsds/map: punti del centro dell'asse posteriore ogni ~ds,
                 orientazione identità (Pure Pursuit li usa come sono), primo punto ripetuto in fondo
                 (path chiuso). Ripubblicato a publish_rate, sotto il path_timeout di Pure Pursuit.

Il calcolo (qualche secondo) gira in un thread: il nodo resta reattivo. Se fallisce (centerline non
chiusa, QP impossibile, contatto, κ oltre il limite) il motivo va nel log e non si pubblica nulla; si
riprova solo quando la centerline grezza ha punti nuovi.
"""
import os
import threading

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from fs_msgs.msg import Track
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool

from driverless.utils.plan_logger import PlanLogger
from .raceline import plan_raceline


def _load_defaults():
    """Parametri da global_planner.yaml installato nella share del pacchetto."""
    path = os.path.join(get_package_share_directory('driverless'), 'config', 'global_planner.yaml')
    with open(path, encoding='utf-8') as f:
        return yaml.safe_load(f)['global_planner_node']['ros__parameters']


def _xy(points):
    return [[float(x), float(y)] for x, y in points]


class GlobalNode(Node):

    def __init__(self):
        super().__init__('global_planner_node')
        params = self.declare_parameters('', list(_load_defaults().items()))
        self.par = {p.name: p.value for p in params}

        self.cones = None          # (K, 3) x, y, colore
        self.raw = set()           # centerline grezza: punti (x, y) distinti al cm di tutti i messaggi
        self.lap_done = False
        self.path = None           # (N, 2) raceline calcolata
        self.worker = None
        self.tried_with = 0        # punti della centerline grezza all'ultimo tentativo fallito

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Track, self.par['cones_topic'], self._read_cones, latched)
        self.create_subscription(Path, self.par['centerline_topic'], self.centerline_callback, 10)
        self.create_subscription(Bool, self.par['lap_topic'], self.lap_callback, latched)
        self.pub = self.create_publisher(Path, self.par['output_topic'], 10)
        self.create_timer(1.0 / self.par['publish_rate'], self.timer_callback)

        self.logger = PlanLogger(self.par['log_dir'], prefix='global') if self.par['log_dir'] else None
        if self.logger:
            self.logger.write('session', params=self.par)
        self.get_logger().info('Global planner avviato: attende la fine del giro 1.')

    # ------------------------------------------------------------------ ingressi

    def _read_cones(self, msg):
        """Unico punto di lettura dei coni: da sostituire con il database."""
        self.cones = np.array([(c.location.x, c.location.y, c.color) for c in msg.track], dtype=float).reshape(-1, 3)

    def centerline_callback(self, msg):
        if self.path is None:
            self.raw.update((round(p.pose.position.x, 2), round(p.pose.position.y, 2)) for p in msg.poses)

    def lap_callback(self, msg):
        if msg.data and not self.lap_done:
            self.lap_done = True
            self.get_logger().info('Fine del giro 1 ricevuta da rrt_node: calcolo della raceline.')

    # ------------------------------------------------------------------ calcolo e uscita

    def timer_callback(self):
        if self.path is not None:
            self.pub.publish(self.path_msg())
            return
        busy = self.worker is not None and self.worker.is_alive()
        if (not self.lap_done or busy or self.cones is None or not len(self.cones)
                or len(self.raw) <= self.tried_with):
            return
        cones, raw = self.cones.copy(), np.array(sorted(self.raw))
        self.worker = threading.Thread(target=self.solve, args=(cones, raw), daemon=True)
        self.worker.start()

    def solve(self, cones, raw):
        try:
            P, diag = plan_raceline(cones, raw, self.par)
        except ValueError as ex:
            self.tried_with = len(raw)
            self.get_logger().error(f'Raceline non calcolata, nessuna pubblicazione: {ex}')
            self.log('solve', ok=False, error=str(ex), cones=cones.tolist(), raw=_xy(raw))
            return
        self.log('solve', ok=True, cones=cones.tolist(), raw=_xy(raw), path=_xy(P), diag=diag)
        self.get_logger().info(
            f"Raceline: {diag['n']} punti, {diag['length']:.1f} m, T stimato {diag['T']:.2f} s, "
            f"max|κ| {diag['kappa_max']:.3f}/{diag['kappa_bound']:.3f}, distanza minima {diag['d_min']:.3f} m, "
            f"{diag['time']:.1f} s di calcolo.")
        self.path = P

    def path_msg(self):
        msg = Path()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.par['frame_id']
        for x, y in np.vstack((self.path, self.path[:1])):   # primo punto in fondo: path chiuso
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x, ps.pose.position.y = float(x), float(y)
            ps.pose.orientation.w = 1.0
            msg.poses.append(ps)
        return msg

    def log(self, record_type, **fields):
        if self.logger:
            self.logger.write(record_type, t=self.get_clock().now().nanoseconds * 1e-9, **fields)


def main(args=None):
    rclpy.init(args=args)
    node = GlobalNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.logger:
            node.logger.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
