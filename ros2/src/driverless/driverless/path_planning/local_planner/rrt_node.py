import inspect
import math
import random
import os
import time
from types import SimpleNamespace

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from fs_msgs.msg import Track, ControlCommand
from geometry_msgs.msg import Point, PoseStamped
from visualization_msgs.msg import MarkerArray, Marker
from builtin_interfaces.msg import Duration
from std_msgs.msg import Bool

from nav_msgs.msg import Path, Odometry
from driverless.utils.collision_checker import CollisionChecker
from driverless.utils.utils import normalize_angle
from driverless.utils.plan_logger import PlanLogger
from .rrt_star import RRTStar

# Parametri YAML con lo stesso nome di un argomento di RRTStar: passati in blocco a ogni replan
_RRT_ARGS = inspect.signature(RRTStar).parameters

def _load_defaults():
    """Parametri del nodo da rrt_node.yaml installato nella share del pacchetto."""
    path = os.path.join(get_package_share_directory('driverless'), 'config', 'rrt_node.yaml')
    with open(path, encoding='utf-8') as f:
        return yaml.safe_load(f)['rrt_path_planner']['ros__parameters']

def overlap_start_index(states, overlap_m):
    """
    Indice del punto di states che sta overlap_m metri prima dell'ultimo, misurati lungo il path.
    Se il path e' piu' corto di overlap_m ritorna 0.
    """
    dist = 0.0
    for i in range(len(states) - 1, 0, -1):
        dist += math.hypot(states[i][0] - states[i - 1][0], states[i][1] - states[i - 1][1])
        if dist >= overlap_m:
            return i - 1
    return 0

def _as_list(arr):
    """Array numpy (o None) -> lista di [x, y] serializzabile in JSON."""
    if arr is None:
        return None
    return [[float(p[0]), float(p[1])] for p in arr]


class RRTNode(Node):
    """
    ROS 2 node that wraps the RRT* Path Planner.
    Subscribes to cones and centerline, publishes the trajectory for the Pure Pursuit controller.
    """

    def __init__(self):
        super().__init__('rrt_path_planner')

        # Parametri: default da rrt_node.yaml, sovrascrivibili con --ros-args
        params = self.declare_parameters('', list(_load_defaults().items()))
        # Valori correnti come attributi (self.cfg.step_size); ros2 param set li aggiorna
        self.cfg = SimpleNamespace(**{p.name: p.value for p in params})
        self.add_post_set_parameters_callback(
            lambda changed: vars(self.cfg).update({p.name: p.value for p in changed}))

        # State
        self.centerline = []  # list of (x, y) tuples in global frame
        self.car_x = 0.0
        self.car_y = 0.0
        self.car_yaw = 0.0
        # Cached trig for car_yaw — updated in odom_callback
        self._cos_yaw = 1.0
        self._sin_yaw = 0.0

        # --- Cone-triggered replanning state ---
        # Coni visti dall'inizio, usati per rilevare nuovi coni
        self.seen_blue_keys:   set = set()
        self.seen_yellow_keys: set = set()
        # Numero di coni visti all'ultimo plan
        self.n_blue_at_last_plan:   int = 0
        self.n_yellow_at_last_plan: int = 0
        # Ultimo punto del path precedente in frame GLOBALE (gx, gy, gtheta)
        self.last_goal_global = None
        # Ultima goal line calcolata in coordinate GLOBALI ((gx1, gy1), (gx2, gy2))
        self.last_goal_line_global = None
        # Path completo pubblicato in frame globale (lista di (gx, gy))
        self.published_path_global = []
        # Stati globali (gx, gy, gtheta, kappa) del path pubblicato, allineati a published_path_global:
        # la ripartenza si prende sul path che l'auto sta seguendo, non solo sull'ultimo piano
        self.published_states = []

        # --- Multi-lap detection (start-cone re-encounter) ---
        # Salva i primi coni visti come riferimento di partenza.
        # Quando il veicolo si allontana (nessun cono di partenza visibile)
        # e poi li ri-incontra, significa che ha completato un giro.
        self._start_cone_keys: set = set()     # chiavi dei coni visti al primo frame
        self._start_cones_captured: bool = False  # True dopo il primo salvataggio
        self._left_start_zone: bool = False       # True quando nessun cono di partenza è più visibile

        # --- Subscribers & Publishers ---
        cone_qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.cone_sub = self.create_subscription(
            Track,
            self.cfg.cones_topic,
            self.cones_callback,
            cone_qos
        )

        self.centerline_sub = self.create_subscription(
            Path,
            self.cfg.centerline_topic,
            self.centerline_callback,
            10
        )

        self.odom_sub = self.create_subscription(
            Odometry,
            self.cfg.odom_topic,
            self.odom_callback,
            10
        )

        self.trajectory_pub = self.create_publisher(
            Path,
            self.cfg.trajectory_topic,
            10
        )

        # Publisher for RViz visualization
        self.viz_pub = self.create_publisher(MarkerArray, self.cfg.viz_topic, 10)
        # Fine giro per global_node; TRANSIENT_LOCAL: lo riceve anche un nodo avviato dopo
        self.lap_pub = self.create_publisher(Bool, self.cfg.lap_topic, cone_qos)

        self.last_track_msg = None
        self.timer = self.create_timer(1.0 / self.cfg.plan_rate, self.plan_timer_callback)

        # Initialize the collision checker
        self.collision_checker = CollisionChecker(strategy=self.cfg.collision_strategy,
                                                  cone_radius=self.cfg.cone_radius)

        # --- Log diagnostico ---
        self._plan_seq = 0
        # Replan consecutivi senza goal: ognuno raddoppia la distanza di ripartenza (max_restart_doublings)
        self._failed_plans = 0
        self._car_speed = 0.0
        self._last_cmd = None
        self.plan_logger = None
        log_dir = self.cfg.log_dir
        if log_dir:
            self.plan_logger = PlanLogger(log_dir)
            self.plan_logger.write('session', t=self._now(), params=self._param_snapshot(),
                                   cone_radius=self.cfg.cone_radius)
            # Solo per il log: comando inviato dal controllore, per separare le oscillazioni
            # del path da quelle dell'inseguimento
            self.create_subscription(ControlCommand, self.cfg.control_command_topic, self._cmd_callback, 10)
            self.get_logger().info(f"Log diagnostico: {self.plan_logger.path}")

        self.get_logger().info(f"RRT* Node Initialized. Subscribed to {self.cfg.cones_topic} with strategy {self.cfg.collision_strategy}")

    # ------------------------------------------------------------------
    # Coordinate transforms (cached trig for car_yaw)
    # ------------------------------------------------------------------

    def to_global(self, lx, ly):
        """Convert local (vehicle frame) coordinates to global frame."""
        gx = self.car_x + lx * self._cos_yaw - ly * self._sin_yaw
        gy = self.car_y + lx * self._sin_yaw + ly * self._cos_yaw
        return gx, gy

    def to_local(self, gx, gy):
        """Convert global coordinates to local (vehicle frame)."""
        dx = gx - self.car_x
        dy = gy - self.car_y
        lx =  dx * self._cos_yaw + dy * self._sin_yaw
        ly = -dx * self._sin_yaw + dy * self._cos_yaw
        return lx, ly

    def to_local_pose(self, gx, gy, gtheta):
        """Convert a global pose (x, y, theta) to local (vehicle frame)."""
        lx, ly = self.to_local(gx, gy)
        ltheta = normalize_angle(gtheta - self.car_yaw)
        return lx, ly, ltheta

    # ------------------------------------------------------------------
    # Callbacks
    # ------------------------------------------------------------------

    def centerline_callback(self, msg: Path):
        """
        Callback triggered when a new centerline is received.
        Stores centerline as list of (x, y) tuples — no Node objects needed.
        """
        self.centerline = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]

    def odom_callback(self, msg: Odometry):
        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.car_yaw = math.atan2(siny_cosp, cosy_cosp)
        # Cache trig — used by to_global, to_local, to_local_pose, _trim_published_path
        self._cos_yaw = math.cos(self.car_yaw)
        self._sin_yaw = math.sin(self.car_yaw)
        # car_x, car_y = asse posteriore: tutto il nodo (frame veicolo, path, log) e' riferito li'
        lr = self.cfg.lr
        self.car_x = msg.pose.pose.position.x - lr * self._cos_yaw
        self.car_y = msg.pose.pose.position.y - lr * self._sin_yaw
        self._car_speed = math.hypot(msg.twist.twist.linear.x, msg.twist.twist.linear.y)

    def cones_callback(self, msg: Track):
        self.last_track_msg = msg

    # ------------------------------------------------------------------
    # Main planning loop
    # ------------------------------------------------------------------

    def plan_timer_callback(self): #TODO rivedere con coni da perception
        if self.plan_logger is not None:
            self.plan_logger.write('tick', t=self._now(), x=self.car_x, y=self.car_y, yaw=self.car_yaw,
                                   v=self._car_speed, cmd=self._last_cmd,
                                   n_published=len(self.published_path_global))
        if self.last_track_msg is None:
            return

        msg = self.last_track_msg #coni
        cone_range_sq = self.cfg.cone_range ** 2
        cos_y = self._cos_yaw
        sin_y = self._sin_yaw

        # 1. Extract cone coordinates from msg and transform to local frame
        global_blue_cones = []
        global_yellow_cones = []
        global_orange_cones = []

        local_blue_cones = []
        local_yellow_cones = []
        local_orange_cones = []

        for c in msg.track:
            gx, gy = c.location.x, c.location.y
            dx = gx - self.car_x
            dy = gy - self.car_y
            # Squared distance check (avoid sqrt)
            if dx*dx + dy*dy < cone_range_sq:
                lx =  dx * cos_y + dy * sin_y
                ly = -dx * sin_y + dy * cos_y
                pos_local = (lx, ly)
                pos_global = (gx, gy)

                if c.color == 0: # BLUE
                    local_blue_cones.append(pos_local)
                    global_blue_cones.append(pos_global)
                elif c.color == 1: # YELLOW
                    local_yellow_cones.append(pos_local)
                    global_yellow_cones.append(pos_global)
                elif c.color in (2, 3): # ORANGE
                    local_orange_cones.append(pos_local)
                    global_orange_cones.append(pos_global)

        # Contorni in frame locale: solo per il log (strategia 'boundaries')
        blue_boundary_local, yellow_boundary_local = self.collision_checker.update_cones(
            local_blue_cones, local_yellow_cones, local_orange_cones
        )

        # Collect all coordinates for bounds calculation
        all_local_cones = local_blue_cones + local_yellow_cones + local_orange_cones
        if not all_local_cones:
            return

        lx_coords = [c[0] for c in all_local_cones]

        # 2. Chiave arrotondata per robustezza float e set dei coni attualmente visibili
        def cone_key(gx, gy): return (round(gx, 1), round(gy, 1))

        current_visible_keys = set()
        for gx, gy in global_blue_cones + global_yellow_cones:
            current_visible_keys.add(cone_key(gx, gy))

        # ---- LOGICA MULTI-GIRO (ri-incontro coni di partenza) ----
        # Fase 1: al primo frame con coni, salva i coni visibili come riferimento.
        # Serve per far ripartire il plan. Ovvero quando vede NUOVI coni, se visti al giro precedente non sono nuovi
        if not self._start_cones_captured and current_visible_keys:
            self._start_cone_keys = current_visible_keys.copy()
            self._start_cones_captured = True
            self.get_logger().info(
                f"Salvati {len(self._start_cone_keys)} coni di partenza come riferimento giro.")

        elif self._start_cones_captured and not self._left_start_zone:
            # Fase 2: controlla se il veicolo si è allontanato dalla zona di partenza
            # (nessun cono di partenza è più nel raggio di visibilità)
            overlap = current_visible_keys & self._start_cone_keys
            if len(overlap) == 0:
                self._left_start_zone = True
                self.get_logger().info(
                    "Zona di partenza lasciata — inizio monitoraggio per completamento giro.")

        elif self._left_start_zone:
            # Fase 3: controlla se il veicolo rivede i coni di partenza
            overlap = current_visible_keys & self._start_cone_keys
            if len(overlap) >= self.cfg.min_start_reencounter:
                self.get_logger().info(
                    f"Giro completato! Ri-incontrati {len(overlap)} coni di partenza. Reset memoria coni.")
                # Reset solo della memoria dei coni — il path e il goal restano
                # intatti per garantire continuità. Il replan avverrà naturalmente
                # perché i contatori azzerati triggerano should_replan = True.
                self.seen_blue_keys.clear()
                self.seen_yellow_keys.clear()
                self.n_blue_at_last_plan = 0
                self.n_yellow_at_last_plan = 0
                # Reset multi-lap: pronto per il prossimo giro
                self._left_start_zone = False
                self.lap_pub.publish(Bool(data=True))

        # Aggiorna i coni visti cumulativamente
        for gx, gy in global_blue_cones:   self.seen_blue_keys.add(cone_key(gx, gy))
        for gx, gy in global_yellow_cones: self.seen_yellow_keys.add(cone_key(gx, gy))

        new_blue   = len(self.seen_blue_keys)   - self.n_blue_at_last_plan
        new_yellow = len(self.seen_yellow_keys) - self.n_yellow_at_last_plan

        # Replan solo se ci sono abbastanza nuovi coni su ENTRAMBI i lati
        # oppure se non abbiamo ancora nessun path
        path_ahead = self._path_ahead_length()
        should_replan = (
            self.last_goal_global is None or
            (new_blue >= self.cfg.new_cone_threshold and
             new_yellow >= self.cfg.new_cone_threshold) or
            path_ahead < self.cfg.min_path_ahead
        )
        # RRTStar campiona solo attorno alla centerline: senza (avvio) si aspetta, invece del TypeError
        # di xy_limit() TODO perché se la centerline sbaglia o non cè il campionamento va fatto comunque
        if len(self.centerline) < 2:
            should_replan = False

        if not should_replan:
            # Nessun replan: ripubblica il path già calcolato e aggiorna viz
            self._trim_published_path()
            self.publish_path(self.published_path_global)
            self.publish_viz(self.published_path_global, [], self.last_goal_line_global,
                             global_blue_cones, global_yellow_cones, global_orange_cones)
            return

        # 3. Centerline in frame locale (list of (x, y) tuples)
        local_centerline = []
        if self.centerline:
            for cx, cy in self.centerline:
                lx, ly = self.to_local(cx, cy)
                local_centerline.append((lx, ly))

        # 4. Goal line in frame locale
        goal_line = None

        if local_centerline and len(local_centerline) > 1:
            p1x, p1y = local_centerline[-2]
            p2x, p2y = local_centerline[-1]
            dx = p2x - p1x
            dy = p2y - p1y
            length = math.hypot(dx, dy)
            if length > 0:
                nx = -dy / length * self.cfg.goal_line_half_width
                ny =  dx / length * self.cfg.goal_line_half_width
                goal_line = ((p2x + nx, p2y + ny), (p2x - nx, p2y - ny))

        # CHECK VARI PER OTTENERE LA GOAL LINE, DA MODIFICARE POI CON IL DATABASE
        if goal_line is None and local_blue_cones and local_yellow_cones:
            last_blue   = max(local_blue_cones,   key=lambda c: c[0])
            last_yellow = max(local_yellow_cones, key=lambda c: c[0])
            goal_line = (last_blue, last_yellow)

        if goal_line is None and all_local_cones:
            furthest_x = max(lx_coords)
            goal_line = ((furthest_x, -self.cfg.goal_line_half_width), (furthest_x, self.cfg.goal_line_half_width))

        if goal_line is None:
            self.get_logger().warn("Goal None - skipping replan")
            return

        # Salva la goal_line in coordinate globali per visualizzarla in modo persistente RVIZ
        self.last_goal_line_global = (
            self.to_global(goal_line[0][0], goal_line[0][1]),
            self.to_global(goal_line[1][0], goal_line[1][1])
        )

        # 5. Start del nuovo RRT: il punto del path precedente a replan_overlap metri dalla fine,
        #    con la sua curvatura, cosi' la giunzione rispetta |dk| <= sigma*l come ogni arco;
        #    senza path precedente partiamo dall'origine (posizione auto) con kappa = 0.
        #    Dopo un piano fallito si riparte piu' indietro: il punto finale del piano precedente
        #    puo' essere in uno stato (heading, kappa) da cui il goal non e' raggiungibile.
        rrt_start, start_kappa, overlap_count, restart_info = self._compute_rrt_start(
            self.cfg.replan_overlap * (2 ** min(self._failed_plans, self.cfg.max_restart_doublings)))

        # TODO AGGIUNTO NEL CASO IN CUI SI PARTE CON LA VETTURA GIA VICINO AI CONI, COME IN ALCUNE MAPPE DEL SIM
        # Coni dietro la posa di partenza ed entro cone_radius: la posa e' gia' li' e ogni arco in avanti
        # se ne allontana. All'avvio l'asse posteriore sta a 0.66 m da un cono giallo alle spalle e senza
        # questo nessun arco era libero. I coni davanti restano tutti.
        sx, sy, sth = rrt_start
        cr = self.cfg.cone_radius
        def keep(c):
            dx, dy = c[0] - sx, c[1] - sy
            return dx * math.cos(sth) + dy * math.sin(sth) >= 0.0 or math.hypot(dx, dy) >= cr
        ignored_cones = [c for c in local_blue_cones + local_yellow_cones + local_orange_cones if not keep(c)]
        if ignored_cones:
            local_blue_cones = [c for c in local_blue_cones if keep(c)]
            local_yellow_cones = [c for c in local_yellow_cones if keep(c)]
            local_orange_cones = [c for c in local_orange_cones if keep(c)]
            self.collision_checker.update_cones(local_blue_cones, local_yellow_cones, local_orange_cones)


        # Seed per replan: con gli input registrati nel log il piano si ricostruisce offline
        self._plan_seq += 1
        seed = self._plan_seq
        random.seed(seed)
        t_plan = time.perf_counter()
        trees = []
        rrts = []
        tried = []  # tutti gli alberi costruiti, anche senza path, per RViz
        tree_info = [] #logging
        # Argomenti costanti del costruttore RRT
        rrt_kwargs = {k: v for k, v in vars(self.cfg).items() if k in _RRT_ARGS}
        rrt_kwargs['near_radius'] = self.cfg.near_radius if self.cfg.near_radius > 0.0 else None
        for i in range(self.cfg.num_trees):
            # 7. Run RRT* dal punto di estensione
            rrt = RRTStar(start=rrt_start,
                          goal_line=goal_line,
                          collision_checker=self.collision_checker,
                          centerline=local_centerline if local_centerline else None,
                          start_kappa=start_kappa,
                          **rrt_kwargs)
            result = rrt.plan()
            tried.append(rrt)
            if result is not None:
                new_path_local, path_cost = result
                trees.append((new_path_local, path_cost))
                rrts.append(rrt)
                tree_info.append(dict(cost=path_cost, nodes=len(rrt.node_list), terminal=rrt.on_terminal,
                                      goal=any(n.dist_to_goal <= 0 for n in rrt.node_list)))

        # TODO MAGARI DA FAR RESTITUIRE NONE DIRETTAMENTE A RRT
        # Si accetta solo un albero che ha superato la goal line: senza goal plan() restituisce il
        # path verso il nodo piu' vicino, che non va attaccato al path pubblicato
        reached = [k for k in range(len(trees)) if tree_info[k]['goal']]
        # Prima gli alberi che arrivano sulla posa d'arrivo: un path che finisce su un nodo puo' costare
        # meno solo perche' finisce altrove
        chosen = min(reached, key=lambda k: (not tree_info[k]['terminal'], trees[k][1])) if reached else None
        if chosen is not None:
            new_path_local, path_cost = trees[chosen]
            self._failed_plans = 0
        else:
            new_path_local = None
            self._failed_plans += 1
        #logging
        plan_ms = (time.perf_counter() - t_plan) * 1000.0
        self.get_logger().info(
            f"Replan: {plan_ms:.1f} ms, {len(trees)} alberi, start kappa {start_kappa:+.3f}, "
            f"sovrapposizione {overlap_count} punti, "
            + (f"costo {path_cost:.3f} s, {len(new_path_local)} punti" if new_path_local
               else f"nessun albero al goal ({self._failed_plans} di fila), path precedente mantenuto"))

        if new_path_local is not None:
            # Converti nuovo path in frame globale
            new_path_global = [self.to_global(p[0], p[1]) for p in new_path_local]

            # Stitch: trim path precedente (punti dietro la macchina)
            self._trim_published_path()

            # Rimuovi gli ultimi N elementi sovrapposti per collegare correttamente il nuovo percorso.
            # Con ripartenza dall'auto overlap_count e' la lunghezza prima del taglio: [:-n] con n oltre
            # la lunghezza svuota il path, che va sostituito per intero (prima la coda restava)
            if overlap_count > 0:
                self.published_path_global = self.published_path_global[:-overlap_count]
                self.published_states = self.published_states[:-overlap_count]

            self.published_path_global.extend(new_path_global)
            for p in new_path_local:
                gx, gy = self.to_global(p[0], p[1])
                self.published_states.append((gx, gy, normalize_angle(p[2] + self.car_yaw), p[3]))

            # Salva l'ultimo punto in globale per fallback
            last_local = new_path_local[-1]
            lgx, lgy   = self.to_global(last_local[0], last_local[1])
            lgtheta    = normalize_angle(last_local[2] + self.car_yaw)
            self.last_goal_global = (lgx, lgy, lgtheta)


            # Aggiorna soglia coni
            self.n_blue_at_last_plan   = len(self.seen_blue_keys)
            self.n_yellow_at_last_plan = len(self.seen_yellow_keys)

        if self.plan_logger is not None:
            # Piano rifiutato: si registra comunque l'albero meno costoso, per vedere cosa e' successo
            shown = chosen if chosen is not None else (
                min(range(len(trees)), key=lambda k: trees[k][1]) if trees else None)
            self._log_plan(accepted=chosen is not None, failed_plans=self._failed_plans,
                           path_ahead=path_ahead, restart=restart_info, seed=seed, plan_ms=plan_ms, start=rrt_start, start_kappa=start_kappa,
                           overlap_count=overlap_count, goal_line=goal_line,
                           centerline=local_centerline,
                           cones=dict(blue=local_blue_cones, yellow=local_yellow_cones,
                                      orange=local_orange_cones),
                           new_cones=[new_blue, new_yellow], trees=tree_info, chosen=shown,
                           ignored_cones=ignored_cones,
                           path=trees[shown][0] if shown is not None else None,
                           tree_nodes=self._tree_nodes(rrts[shown]) if (
                               shown is not None and self.cfg.log_tree) else None,
                           published=self.published_path_global,
                           boundaries=dict(blue=_as_list(blue_boundary_local),
                                           yellow=_as_list(yellow_boundary_local)),
                           samples=rrts[shown].sampled_points if (
                               shown is not None and self.cfg.log_tree) else None)

        # 8. Pubblica e visualizza
        self.publish_path(self.published_path_global)
        # Tutti gli alberi tentati, non solo quello scelto: si vede cosa sta esplorando l'algoritmo
        self.publish_viz(self.published_path_global, tried, self.last_goal_line_global,
                         global_blue_cones, global_yellow_cones, global_orange_cones)

    # ------------------------------------------------------------------
    # Helpers
    # ------------------------------------------------------------------

    # ------------------------------------------------------------------
    # Log diagnostico
    # ------------------------------------------------------------------

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _param_snapshot(self):
        return dict(vars(self.cfg))

    def _cmd_callback(self, msg: ControlCommand):
        self._last_cmd = [msg.steering, msg.throttle, msg.brake]

    def _log_plan(self, **fields):
        """Un record per replan: input in frame veicolo, seed e parametri bastano a ricostruirlo."""
        fields.update(seq=self._plan_seq, t=self._now(), params=self._param_snapshot(),
                      car=dict(x=self.car_x, y=self.car_y, yaw=self.car_yaw, v=self._car_speed))
        self.plan_logger.write('plan', **fields)

    @staticmethod
    def _tree_nodes(rrt):
        """Nodi dell'albero come [x, y, theta, kappa, indice del parent] (-1 per la radice)."""
        index = {id(n): i for i, n in enumerate(rrt.node_list)}
        return [[n.x, n.y, n.theta, n.kappa, index.get(id(n.parent), -1)] for n in rrt.node_list]

    def _closest_published_index(self):
        pub = self.published_path_global
        return min(range(len(pub)), key=lambda k: (pub[k][0] - self.car_x) ** 2 + (pub[k][1] - self.car_y) ** 2)

    def _path_ahead_length(self):
        """Lunghezza [m] del path pubblicato dal punto piu' vicino all'auto fino alla fine."""
        pub = self.published_path_global
        if len(pub) < 2:
            return 0.0
        i = self._closest_published_index()
        return sum(math.hypot(pub[k + 1][0] - pub[k][0], pub[k + 1][1] - pub[k][1]) for k in range(i, len(pub) - 1))

    def _compute_rrt_start(self, overlap_m):
        """
        Posa di partenza (frame veicolo) e curvatura del nuovo piano, sul path pubblicato.
        Si riparte dal punto a overlap_m metri prima della fine, misurati lungo il path, ma mai a meno
        di min_restart_ahead metri davanti al punto del path piu' vicino all'auto. Se il path davanti
        e' piu' corto, si riparte dalla sua fine; se l'auto ha superato la fine, dalla posa dell'auto.
        Ritorna (start, start_kappa, overlap_count, info): overlap_count sono i punti in coda al path
        pubblicato (dalla ripartenza alla fine) che il nuovo piano sostituisce.
        """
        states = self.published_states
        if len(states) >= 2 and len(states) == len(self.published_path_global):
            c = self._closest_published_index()
            s_along = [0.0] * len(states)
            for k in range(c + 1, len(states)):
                s_along[k] = s_along[k - 1] + math.hypot(states[k][0] - states[k - 1][0],
                                                         states[k][1] - states[k - 1][1])
            s_end = s_along[-1]
            d_min = self.cfg.min_restart_ahead
            if s_end > d_min:
                target = max(s_end - overlap_m, d_min)
                i = next(k for k in range(c, len(states)) if s_along[k] >= target)
                source = 'path'
            else:
                i = len(states) - 1
                source = 'fine path'
            gx, gy, gtheta, kappa = states[i]
            lx, ly, ltheta = self.to_local_pose(gx, gy, gtheta)
            if lx > 0.0:
                return (lx, ly, ltheta), kappa, len(states) - i, dict(source=source, ahead=s_along[i])
        # nessun path utile davanti all'auto: si riparte dalla sua posa e il path pubblicato viene
        # sostituito per intero
        return (0.0, 0.0, 0.0), 0.0, len(self.published_path_global), dict(source='auto', ahead=0.0)

    def _trim_published_path(self):
        """
        Rimuove i waypoint gia' percorsi: tutto cio' che precede, lungo il path, il punto trim_behind m
        prima del punto piu' vicino all'auto. (Prima si toglievano i punti con x locale < -3 m, che in un
        tornante include anche il tratto ancora da percorrere.)
        """
        pub = self.published_path_global
        if len(pub) < 2:
            return
        c = self._closest_published_index()
        back, k = 0.0, c
        while k > 0 and back < self.cfg.trim_behind:
            back += math.hypot(pub[k][0] - pub[k - 1][0], pub[k][1] - pub[k - 1][1])
            k -= 1
        self.published_path_global = pub[k:]
        if len(self.published_states) == len(pub):
            self.published_states = self.published_states[k:]

    # ------------------------------------------------------------------
    # Visualization helpers
    # ------------------------------------------------------------------

    def _make_marker(self, ns, marker_id, marker_type, color_rgba, scale, now, lifetime):
        """
        Factory for common Marker fields. Reduces boilerplate in publish_viz.
        color_rgba: (r, g, b, a)   scale: (x,) or (x, y) or (x, y, z)
        """
        m = Marker()
        m.header.frame_id = "fsds/map"
        m.header.stamp = now
        m.ns = ns
        m.id = marker_id
        m.type = marker_type
        m.action = Marker.ADD
        m.pose.orientation.w = 1.0
        m.scale.x = scale[0]
        m.scale.y = scale[1] if len(scale) > 1 else scale[0]
        m.scale.z = scale[2] if len(scale) > 2 else 0.0
        m.color.r = color_rgba[0]
        m.color.g = color_rgba[1]
        m.color.b = color_rgba[2]
        m.color.a = color_rgba[3]
        m.lifetime = lifetime
        return m

    def publish_viz(self, path, trees, goal, blue_cones, yellow_cones, orange_cones):
        """
        Publishes markers for the RRT* trees (one marker id per tree), the final path, the goal and the cones.
        trees: RRTStar tentati in questo replan, [] quando non si ripianifica.
        """
        marker_array = MarkerArray()
        now = self.get_clock().now().to_msg()
        lifetime_msg = Duration(sec=self.cfg.viz_lifetime)

        # 1. Tree Markers (Line List), uno per albero: vuoti fuori dal replan, come prima
        show_tree = self.cfg.viz_tree
        for i in range(self.cfg.num_trees):
            nodes = trees[i].node_list if (show_tree and i < len(trees)) else []
            tree_marker = self._make_marker("rrt_tree", i, Marker.LINE_LIST,
                                            (0.6, 0.1, 0.8, 0.8), (0.02,), now, lifetime_msg)
            for node in nodes:
                if node.parent is not None:
                    gx1, gy1 = self.to_global(node.parent.x, node.parent.y)
                    gx2, gy2 = self.to_global(node.x, node.y)
                    tree_marker.points.append(Point(x=float(gx1), y=float(gy1), z=0.0))
                    tree_marker.points.append(Point(x=float(gx2), y=float(gy2), z=0.0))
            marker_array.markers.append(tree_marker)

            # 1b. Tree Nodes Marker (Points)
            if nodes:
                tree_nodes_marker = self._make_marker("rrt_tree_nodes", i, Marker.POINTS,
                                                      (0.6, 0.1, 0.8, 0.7), (0.12, 0.12), now, lifetime_msg)
                for node in nodes:
                    gx, gy = self.to_global(node.x, node.y)
                    tree_nodes_marker.points.append(Point(x=float(gx), y=float(gy), z=0.0))
                marker_array.markers.append(tree_nodes_marker)

        # 1c. Sampled Points Marker (Points, semi-transparent orange), campioni di tutti gli alberi
        samples = [p for t in trees for p in t.sampled_points] if self.cfg.viz_samples else []
        if samples:
            samples_marker = self._make_marker("rrt_samples", 20, Marker.POINTS,
                                               (1.0, 0.4, 0.0, 0.7), (0.15, 0.08), now, lifetime_msg)
            for sx, sy in samples:
                gx, gy = self.to_global(sx, sy)
                samples_marker.points.append(Point(x=float(gx), y=float(gy), z=0.0))
            marker_array.markers.append(samples_marker)

        # 2. Path Marker (Line Strip)
        if path:
            path_marker = self._make_marker("rrt_path", 1, Marker.LINE_STRIP,
                                            (0.0, 1.0, 0.0, 1.0), (0.1,), now, lifetime_msg)
            for p in path:
                path_marker.points.append(Point(x=float(p[0]), y=float(p[1]), z=0.0))
            marker_array.markers.append(path_marker)

            # 2b. Path Points Marker (Sphere List)
            path_points_marker = self._make_marker("rrt_path_points", 10, Marker.SPHERE_LIST,
                                                   (1.0, 0.0, 0.0, 1.0), (0.15, 0.15, 0.15), now, lifetime_msg)
            for p in path:
                path_points_marker.points.append(Point(x=float(p[0]), y=float(p[1]), z=0.0))
            marker_array.markers.append(path_points_marker)

        # 3. Goal Marker (solo durante replan, quando goal non è None)
        if goal is not None:
            goal_marker = self._make_marker("rrt_goal", 2, Marker.LINE_STRIP,
                                            (1.0, 0.0, 1.0, 1.0), (0.1,), now, lifetime_msg)
            goal_marker.points.append(Point(x=float(goal[0][0]), y=float(goal[0][1]), z=0.0))
            goal_marker.points.append(Point(x=float(goal[1][0]), y=float(goal[1][1]), z=0.0))
        else:
            goal_marker = Marker()
            goal_marker.header.frame_id = "fsds/map"
            goal_marker.header.stamp = now
            goal_marker.ns = "rrt_goal"
            goal_marker.id = 2
            goal_marker.action = Marker.DELETE
        marker_array.markers.append(goal_marker)


        # 5. Cones Markers (CUBE_LIST for efficiency)
        def add_cones_marker(cones, marker_id, r, g, b):
            if not cones:
                return
            m = self._make_marker("rrt_cones", marker_id, Marker.CUBE_LIST,
                                  (r, g, b, 1.0), (0.2, 0.2, 0.3), now, lifetime_msg)
            for cx, cy in cones:
                m.points.append(Point(x=float(cx), y=float(cy), z=0.15))
            marker_array.markers.append(m)

        add_cones_marker(blue_cones, 4, 0.0, 0.0, 1.0) # Blue
        add_cones_marker(yellow_cones, 5, 1.0, 1.0, 0.0) # Yellow
        add_cones_marker(orange_cones, 6, 1.0, 0.5, 0.0) # Orange

        self.viz_pub.publish(marker_array)

    # ------------------------------------------------------------------
    # Publishers
    # ------------------------------------------------------------------

    def publish_path(self, path):
        """
        Pubblica il path come nav_msgs/Path in fsds/map, riferito al CoG come l'odometria:
        ogni punto dell'asse posteriore avanza di lr lungo lo yaw, che va nell'orientazione.
        Senza stati allineati (heading ignoto) pubblica i punti dell'asse posteriore.
        """
        msg = Path()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'fsds/map'

        lr = self.cfg.lr
        states = self.published_states if len(self.published_states) == len(path) else None
        for k, state in enumerate(path):
            pose = PoseStamped()
            pose.header = msg.header
            x, y = float(state[0]), float(state[1])
            if states is not None:
                theta = states[k][2]
                x += lr * math.cos(theta)
                y += lr * math.sin(theta)
                pose.pose.orientation.z = math.sin(theta / 2.0)
                pose.pose.orientation.w = math.cos(theta / 2.0)
            else:
                pose.pose.orientation.w = 1.0
            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.position.z = 0.0
            msg.poses.append(pose)

        self.trajectory_pub.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = RRTNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Publish empty path on shutdown to clear the path line in RViz
        try:
            empty_path = Path()
            empty_path.header.stamp = node.get_clock().now().to_msg()
            empty_path.header.frame_id = 'fsds/map'
            node.trajectory_pub.publish(empty_path)
            node.get_logger().info("Cleaning up and clearing path in RViz.")
        except Exception:
            pass
        if node.plan_logger is not None:
            node.plan_logger.close()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
