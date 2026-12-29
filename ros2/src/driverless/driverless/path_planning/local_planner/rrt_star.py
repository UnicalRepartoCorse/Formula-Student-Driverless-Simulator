import math
import random
from collections import deque
from math import inf
from typing import List,Tuple,Optional
import numpy as np
from scipy.spatial import cKDTree
from driverless.utils.collision_checker import CollisionChecker

TWO_PI = 2.0 * math.pi

'''
The state of the car in a 2-D Cartesian coordinates is defined as S = (x, y, θ), and the kinematic model is described by
the following equation
    - x = v · cos φ · cos θ
    - y = v · cos φ · sin θ
    - θ = v · sin φ/l
where v is the velocity of the rear wheels, θ is the orientation angle of the body with respect to the X-axis, 
φ is the steering angle of the front wheels, and l is the wheelbase
Turning radius ρ ≥ ρmin = l/ tan φmax
'''


class SamplePoint:
    """Punto campionato: solo posizione, lo steer non usa l'heading (lo impone l'arco)."""
    __slots__ = ('x','y')

    def __init__(self,x: float,y: float):
        self.x = x
        self.y = y


class Node:
    """
    Represents a node in the RRT* tree.
    """
    __slots__ = ('x','y','theta','cos_theta','sin_theta',
                 'cost','parent','children','dist_to_goal','path','kappa','segs')

    def __init__(self,x: float,y: float,theta: float,kappa: float = 0.0):
        self.x = x
        self.y = y
        self.theta = theta
        self.kappa = kappa  # curvatura [1/m] dell'arco che arriva sul nodo
        # Cache trigonometric functions of theta to avoid repeating math.cos/math.sin calls
        self.cos_theta = math.cos(theta)
        self.sin_theta = math.sin(theta)
        self.cost = 0.0
        self.parent = None
        self.children = []  # children list for efficiency
        self.dist_to_goal = inf  # storing dist to goal for efficiency
        self.path = []  # punti (x, y, theta, kappa) dal parent a questo nodo, l'ultimo e' il nodo
        self.segs = []  # archi (kappa, lunghezza) del collegamento dal parent, in ordine


class RRTStar:
    """
    Kinematic RRT* algorithm for path planning.
    Takes into account the maximum steering angle of a vehicle.
    """

    def __init__(self,
                 start: Tuple[float,float,float],
                 goal_line: Tuple[Tuple[float,float],Tuple[float,float]],
                 collision_checker: CollisionChecker,
                 max_iter: int = 500,
                 step_size: float = 1.0,
                 max_steering_angle: float = 0.4,
                 wheelbase: float = 1.5,
                 sample_radius_centerline: float = 1.4,
                 centerline: Optional[List[Tuple[float,float]]] = None,
                 max_kappa_rate: float = 0.4,
                 path_resolution: float = 0.1,
                 start_kappa: float = 0.0,
                 v_max: float = 7.0,
                 mu: float = 1.0,
                 w_curvature: float = 0.05,
                 rewire: bool = False,
                 near_radius: Optional[float] = 1.0,
                 shortcut: bool = False,
                 shortcut_centerline: bool = False,
                 goal_terminals: bool = True,
                 terminal_mode: str = 'end',
                 terminal_spacing: float = 0.25,
                 terminal_lateral_weight: float = 1.0,
                 goal_bias: float = 0.1,
                 corridor_check: bool = True):
        """
        Initialize the RRT* planner.

        Args:
            start: Starting pose (x, y, theta).
            goal_line: Goal line segment ((x1, y1), (x2, y2)).
            collision_checker: Instance of CollisionChecker.
            max_iter: Maximum number of iterations.
            step_size: Distance to extend the tree at each step.
            max_steering_angle: Maximum steering angle of the vehicle in radians.
            wheelbase: Wheelbase of the vehicle in meters.
            centerline: Optional list of (x, y) tuples representing the track centerline.
            max_kappa_rate: sigma [1/m^2], limite |dk| <= sigma * l tra un arco e il successivo.
            path_resolution: passo [m] dei punti campionati lungo ogni arco.
            start_kappa: curvatura alla posa di partenza.
            v_max: velocita' massima [m/s] nel costo.
            mu: aderenza, limita la velocita' in curva a sqrt(mu*g/|k|).
            w_curvature: peso [s/m] del termine di comfort (k/kappa_max)^2 nel costo.
            near_radius: raggio fisso [m] dei vicini per choose parent e rewire. None: formula
                RRT* r = 10*step*sqrt(log n / n), limitata tra 1.5*step e 5*step. Default 1
            shortcut: accorcia il path finale collegando con un arco esatto il nodo piu' lontano
                raggiungibile. Riduce le ondulazioni tra archi successivi.
            shortcut_centerline: nello shortcut usa come candidati anche pose della centerline. Richiede shortcut=True.
            goal_terminals: lo shortcut finisce su una posa d'arrivo allineata alla pista, scelta per
                costo tra piu' posizioni laterali, invece che sull'ultimo nodo (vedi _shortcut).
            goal_bias: probabilita' di campionare appena oltre la goal line. Lo steer non supera mai
                il campione e la centerline finisce sulla goal line: senza campioni oltre la linea il
                goal si raggiunge solo per caso.
            terminal_mode: 'end' (default, la traiettoria resta sui nodi) o 'direct'.
            terminal_spacing: passo laterale [m] delle pose d'arrivo.
            terminal_lateral_weight: penalita' [s/m^2] sullo scostamento laterale della posa d'arrivo
                dal centro. All'orizzonte la pista successiva non e' nota: finire su un lato per tagliare
                la curva visibile costringe il piano dopo ad attraversare la carreggiata. 0 = scelta solo per costo.
            corridor_check: lo shortcut resta entro sample_radius_centerline dalla centerline.
            rewire: abilita il rewire vincolato. Spento di default: nel confronto del 2026-11-05
                (step 0.5) costo -1/+0.5%, tempo +43%, goal non migliorati.
        """
        self.start = Node(start[0],start[1],start[2],start_kappa)
        self.goal_line = goal_line
        self.collision_checker = collision_checker

        self.max_iter = max_iter
        self.step_size = step_size
        self.max_steering_angle = max_steering_angle
        self.wheelbase = wheelbase
        self._inv_wheelbase = 1.0 / wheelbase
        self.kappa_max = math.tan(max_steering_angle) / wheelbase
        self.max_kappa_rate = max_kappa_rate
        self.path_resolution = path_resolution
        self.v_max = v_max
        self._inv_v_max = 1.0 / v_max
        self._mu_g = mu * 9.81
        self.w_curvature = w_curvature
        self.rewire = rewire
        self.near_radius = near_radius
        self.shortcut = shortcut
        self.shortcut_centerline = shortcut_centerline
        self.goal_terminals = goal_terminals
        self.terminal_mode = terminal_mode
        self.terminal_spacing = terminal_spacing
        self.terminal_lateral_weight = terminal_lateral_weight
        self.goal_bias = goal_bias
        self.corridor_check = corridor_check

        if centerline is not None:
            self.centerline = np.asarray(centerline,dtype=np.float64)
            self._cl_tree = cKDTree(self.centerline)
        else:
            self.centerline = np.empty((0,2),dtype=np.float64)
            self._cl_tree = None

        self.node_list = [self.start]
        # True se il path restituito da plan() finisce su una posa d'arrivo (shortcut riuscito):
        # i costi di path con arrivi diversi non sono confrontabili da soli (vedi rrt_node)
        self.on_terminal = False
        self.sampled_points = []  # JUST FOR GRAPHIC DESIGN
        self.sample_radius_centerline = sample_radius_centerline

        # Preallocate numpy array for node coordinates to enable vectorized distance checks
        self.node_coords = np.zeros((self.max_iter + 1,2))
        self.node_coords[0] = [self.start.x,self.start.y]

        # Goal line precomputations
        a,b = self.goal_line
        self.ax,self.ay = a
        self.bx,self.by = b
        self.goal_dx = self.bx - self.ax
        self.goal_dy = self.by - self.ay
        self.goal_len_sq = self.goal_dx * self.goal_dx + self.goal_dy * self.goal_dy

        self.goal_mx = (self.ax + self.bx) / 2.0
        self.goal_my = (self.ay + self.by) / 2.0
        self.goal_nx = -self.goal_dy
        self.goal_ny = self.goal_dx
        fx = self.goal_mx - self.start.x
        fy = self.goal_my - self.start.y
        if (self.goal_nx * fx + self.goal_ny * fy) < 0:
            self.goal_nx = -self.goal_nx
            self.goal_ny = -self.goal_ny

        # Pre-compute constants for _get_near_nodes radius formula
        self._gamma = self.step_size * 10.0
        self._radius_max = self.step_size * 5.0
        self._radius_min = self.step_size * 1.5

        # Early termination: once a goal is found, allow this many extra iterations for refinement
        self._refinement_iters = min(100,max_iter // 4)

    def _dist_to_goal_line(self,x,y):
        """
        Calculates the shortest distance from a point (x, y) to the goal line segment.
        If the point is past the goal line and alongside the segment, it returns 0.0.
        """
        # 1. Calcola il punto più vicino sul segmento goal_line
        on_segment = False
        if self.goal_len_sq == 0:
            dist_seg = math.hypot(x - self.ax,y - self.ay)
        else:
            t = ((x - self.ax) * self.goal_dx + (y - self.ay) * self.goal_dy) / self.goal_len_sq
            on_segment = 0.0 <= t <= 1.0
            t = max(0.0,min(1.0,t))
            proj_x = self.ax + t * self.goal_dx
            proj_y = self.ay + t * self.goal_dy
            dist_seg = math.hypot(x - proj_x,y - proj_y)

        # 2. Verifica se il punto ha superato la goal line
        wx = x - self.goal_mx
        wy = y - self.goal_my

        # Oltre la linea e di fianco al segmento: un punto oltre il prolungamento della goal line
        # e' fuori pista, non al traguardo
        if on_segment and (wx * self.goal_nx + wy * self.goal_ny) > 0:
            return 0.0

        return dist_seg

    def plan(self) -> Optional[Tuple[List[Tuple[float,float,float,float]],float]]:
        """
        Execute the RRT* planning algorithm.

        Returns:
            Tuple of (path, cost) where path is a list of (x, y, theta, kappa), or None if no path found.
            kappa e' la curvatura dell'arco che arriva sul punto (il primo punto ha start_kappa).
        """
        goal_found_at = -1  # iteration index when first goal node was found

        for i in range(self.max_iter):

            sample = self._sample_free_space()  # SamplePoint: x, y
            self.sampled_points.append((sample.x,sample.y))  #ONLY FOR GRAPHICS

            nearest_index = self._get_nearest_node_index(sample)
            nearest_node = self.node_list[nearest_index]

            new_node = self._steer(nearest_node,sample)
            # SCARTO (2/2): scommentare insieme a SCARTO (1/2) in _steer
            if new_node is None:#
                continue#
            new_node.dist_to_goal = self._dist_to_goal_line(new_node.x,new_node.y)

            # collision check
            if not self.collision_checker.is_path_free(new_node.path):
                continue

            nearest_indeces = self._get_near_nodes(new_node)

            new_node = self._choose_parent(new_node,nearest_indeces)  #update parent, cost and path of the new node

            n_idx = len(self.node_list)
            self.node_list.append(new_node)
            # Maintain node_coords
            self.node_coords[n_idx] = [new_node.x,new_node.y]

            # Register as child of parent for efficient cost propagation
            if new_node.parent is not None:
                new_node.parent.children.append(new_node)

            if self.rewire:
                self._rewire(new_node,nearest_indeces)

            # Early termination: once goal is found, refine for a limited budget then stop
            #if new_node.dist_to_goal <= 0 and goal_found_at < 0:
            #    goal_found_at = i
            #if goal_found_at >= 0 and (i - goal_found_at) >= self._refinement_iters:
            #    break

        # Selezione del percorso migliore
        # Filtra tutti i nodi che hanno raggiunto o superato il traguardo
        goal_nodes = [node for node in self.node_list if node.dist_to_goal <= 0]

        if goal_nodes:
            # Tra quelli al traguardo, il meno costoso la cui catena dell'albero resta nel corridoio:
            # e' il path restituito se lo shortcut fallisce. Nessuno: piano fallito
            goal_nodes.sort(key=lambda n: n.cost)
            best_node = next((n for n in goal_nodes if self._in_corridor(self._chain_points(n))),None)
            if best_node is None:
                return None
        else:
            # Fallback: se nessuno ha raggiunto il traguardo, prendiamo il più vicino
            best_node = min(self.node_list,key=lambda n: n.dist_to_goal)

        return self._extract_path(best_node)

    #CORRECT
    def _sample_free_space(self) -> SamplePoint:
        """
        Randomly sample a point (x, y).
        Returns a lightweight SamplePoint (no trig computation) instead of a full Node.
        If a centerline is provided, strictly sample within a configurable radius
        of a randomly chosen point on that centerline.
        Otherwise, sample uniformly within the bounds.
        """
        if self.goal_bias > 0.0 and random.random() < self.goal_bias:
            # Goal bias: point 0.3-1.0 m after goal line, at a random lateral position along it, within `sample_radius_centerline` of its center
            glenght = math.sqrt(self.goal_len_sq)
            nn = math.hypot(self.goal_nx,self.goal_ny)
            if glenght > 1e-9 and nn > 1e-9:
                lateral_deviation = random.uniform(-1.0,1.0) * min(0.5 * glenght,self.sample_radius_centerline)
                forward_deviation = random.uniform(0.3,1.0)
                #Point = centro + lateral_deviation · (unit vector along the line) + forward_deviation · (unit vector along forward normal)
                x = self.goal_mx + lateral_deviation * self.goal_dx / glenght + forward_deviation * self.goal_nx / nn
                y = self.goal_my + lateral_deviation * self.goal_dy / glenght + forward_deviation * self.goal_ny / nn
                return SamplePoint(x,y)

        if len(self.centerline) > 0:
            # Pick a random reference segment on the centerline
            i = random.randint(0,len(self.centerline) - 2)
            ref_pt = self.centerline[i]

            # Sample within a circle of radius R around the reference point
            r = self.sample_radius_centerline * math.sqrt(random.random())
            alpha = random.uniform(0,2 * math.pi)
            x = ref_pt[0] + r * math.cos(alpha)
            y = ref_pt[1] + r * math.sin(alpha)
            return SamplePoint(x,y)

        else:
            x_min,x_max,y_min,y_max = self.collision_checker.xy_limit()
            x = random.uniform(x_min,x_max)
            y = random.uniform(y_min,y_max)
            return SamplePoint(x,y)

    def _steer(self,nearest_node: Node,sample) -> Optional[Node]:
        """
        Steer from nearest_node towards sample along an exact constant-curvature arc
        (closed-form solution of the kinematic bicycle model at constant steering).
        sample can be a Node or SamplePoint (only .x, .y are accessed).

        The curvature is the one of the arc through the sample, saturated to
        |k| <= kappa_max and |k - k_parent| <= max_kappa_rate * l.
        node.path holds (x, y, theta) points along the arc and ends on the node.
        Returns None if the sample is behind nearest_node (see SCARTO comments).
        """
        c0,s0 = nearest_node.cos_theta,nearest_node.sin_theta
        dx = sample.x - nearest_node.x
        dy = sample.y - nearest_node.y
        dist = math.hypot(dx,dy)
        step_len = min(dist,self.step_size)

        # Campione nel frame della posa di partenza
        xl = c0 * dx + s0 * dy
        yl = c0 * dy - s0 * dx
        d2 = xl * xl + yl * yl
        if xl > 0.0 and d2 > 1e-12:
            kappa = 2.0 * yl / d2  # arco tangente all'heading che passa per il campione
        else:
            # SCARTO (1/2): per scartare il campione dietro, sostituire la riga sotto con `return None`
            # e scommentare SCARTO (2/2) in plan(). Misura e confronto: local_planner_options.md, sezione 8
            # SENZA SCARTO
            #kappa = self.kappa_max if yl >= 0.0 else -self.kappa_max  # campione dietro: sterzo massimo
            return None

        # Saturazioni: curvatura massima e variazione di curvatura sul passo
        dk = self.max_kappa_rate * step_len
        kappa = max(nearest_node.kappa - dk,min(nearest_node.kappa + dk,kappa))
        kappa = max(-self.kappa_max,min(self.kappa_max,kappa))

        path = self._arc_points(nearest_node.x,nearest_node.y,nearest_node.theta,kappa,step_len)
        new_x,new_y,new_theta,_ = path[-1]
        newNode = Node(new_x,new_y,new_theta,kappa)
        newNode.cost = nearest_node.cost + self._arc_cost(kappa,step_len)
        newNode.parent = nearest_node
        newNode.path = path
        newNode.segs = [(kappa,step_len)]

        return newNode

    def _arc_points(self,x0: float,y0: float,th0: float,kappa: float,length: float) -> List[Tuple[float,float,float,float]]:
        """
        Punti (x, y, theta, kappa) lungo l'arco esatto dalla posa (x0, y0, th0), passo <= path_resolution,
        ultimo = fine arco. Tutti i sotto-archi sono uguali: stessa corda (a, b) nel frame locale
        e stessa rotazione d, quindi un solo sin/cos.
        """
        c0,s0 = math.cos(th0),math.sin(th0)
        n = max(1,int(math.ceil(length / self.path_resolution - 1e-9)))
        h = length / n  # lunghezza di ogni pezzo, ≤ 0.1 m
        d = kappa * h   # di quanto ruota l'heading in ogni pezzo
        if abs(d) < 1e-6:
            a = h * (1.0 - d * d / 6.0)
            b = h * d / 2.0
            cd = 1.0 - d * d / 2.0
            sd = d
        else:
            sd = math.sin(d)
            cd = math.cos(d)
            a = sd / kappa
            b = (1.0 - cd) / kappa
        path = []
        x,y,c,s = x0,y0,c0,s0
        for i in range(1,n + 1):
            x += a * c - b * s
            y += a * s + b * c
            c,s = c * cd - s * sd,s * cd + c * sd
            path.append((x,y,(th0 + i * d + math.pi) % TWO_PI - math.pi,kappa))
        return path

    def _propagate_cost_to_children(self,parent_node: Node,old_cost: float,new_cost: float):
        """
        Propagate cost delta to all descendants using children lists.
        O(subtree_size) — tree structure is maintained by construction,
        so no cycle detection is needed.
        """
        delta = new_cost - old_cost

        queue = deque(parent_node.children)
        while queue:
            node = queue.popleft()
            node.cost += delta
            queue.extend(node.children)

    def _arc_cost(self,kappa: float,length: float) -> float:
        """
        Costo di un arco a curvatura costante: tempo di percorrenza piu' penalita' di comfort,
        l / v(k) + w * l * (k / kappa_max)^2, con v(k) = min(v_max, sqrt(mu*g/|k|)).
        """
        ak = abs(kappa)
        inv_v = self._inv_v_max
        if ak * self.v_max * self.v_max > self._mu_g:
            inv_v = math.sqrt(ak / self._mu_g)
        r = kappa / self.kappa_max
        return length * (inv_v + self.w_curvature * r * r)

    def _get_near_nodes(self,new_node: Node) -> List[int]:
        """
        Find all nodes in the tree within the RRT* optimal radius.
        Uses the asymptotically optimal formula: r = γ · (log(n)/n)^(1/d)
        capped to a maximum and floored to a minimum for practical effectiveness.
        """
        n = len(self.node_list)
        if n <= 1:
            return []

        # RRT* optimal radius formula (d=2 dimensions) with pre-computed constants
        radius = min(
            self._gamma * (math.log(n) / n) ** 0.5,  # optimal shrinking radius
            self._radius_max  # maximum cap
        )
        # Minimum radius to ensure at least some rewiring
        radius = max(radius,self._radius_min)
        if self.near_radius is not None:
            radius = self.near_radius

        # NumPy vectorized radius query
        r_sq = radius * radius
        dists_sq = (self.node_coords[:n,0] - new_node.x) ** 2 + (self.node_coords[:n,1] - new_node.y) ** 2
        near_indices = np.where(dists_sq < r_sq)[0].tolist()

        return near_indices

    #CORRECT
    def _get_nearest_node_index(self,rnd_point) -> int:
        """
        Find the index of the nearest node in the tree to the sampled point.
        Accepts any object with .x and .y attributes (Node or SamplePoint).
        """
        n = len(self.node_list)
        dists_sq = (self.node_coords[:n,0] - rnd_point.x) ** 2 + (self.node_coords[:n,1] - rnd_point.y) ** 2
        return int(np.argmin(dists_sq))

    def _choose_parent(self,new_node: Node,near_node_indices: List[int]) -> Node:
        """
        Choose parent (RRT*): cerca tra i vicini il padre che raggiunge new_node al costo minore.
        new_node e' una foglia, quindi il suo heading e' libero: da ogni vicino q esiste al piu'
        un arco a curvatura costante tangente a q che arriva esattamente su new_node.
        L'arco e' ammesso se va in avanti, |k| <= kappa_max e |k - k_q| <= sigma * l.
        Se vince, new_node prende heading, curvatura, costo e path dell'arco.
        """
        if not near_node_indices:
            return new_node

        best_cost = new_node.cost
        best = None
        nx,ny = new_node.x,new_node.y

        for i in near_node_indices:
            q = self.node_list[i]
            if q is new_node.parent:
                continue
            dx = nx - q.x
            dy = ny - q.y
            d2 = dx * dx + dy * dy
            # Lower bound: nessun arco e' piu' corto della corda ne' piu' veloce di v_max
            if q.cost + math.sqrt(d2) * self._inv_v_max >= best_cost:
                continue

            arc = self._arc_connect(q.x,q.y,q.cos_theta,q.sin_theta,nx,ny)
            if arc is None:
                continue
            kappa,length,dth = arc
            if abs(kappa - q.kappa) > self.max_kappa_rate * length:
                continue

            cost = q.cost + self._arc_cost(kappa,length)
            if cost >= best_cost:
                continue
            # Collision check solo se il costo e' migliorativo
            path = self._arc_points(q.x,q.y,q.theta,kappa,length)
            if not self.collision_checker.is_path_free(path):
                continue
            best_cost = cost
            best = (q,kappa,length,dth,path)

        if best is not None:
            q,kappa,length,dth,path = best
            if new_node.parent is not None and new_node in new_node.parent.children:
                new_node.parent.children.remove(new_node)
            new_node.parent = q
            new_node.cost = best_cost
            new_node.kappa = kappa
            new_node.segs = [(kappa,length)]
            self._set_heading(new_node,q.theta + dth)
            # L'ultimo punto coincide con il nodo a meno dell'errore di arrotondamento
            new_node.path = path[:-1] + [(nx,ny,new_node.theta,kappa)]

        return new_node

    @staticmethod
    def _set_heading(node: Node,theta: float):
        node.theta = (theta + math.pi) % TWO_PI - math.pi
        node.cos_theta = math.cos(node.theta)
        node.sin_theta = math.sin(node.theta)

    def _arc_connect(self,x: float,y: float,c: float,s: float,tx: float,ty: float):
        """
        Arco a curvatura costante tangente alla posa (x, y, heading c/s) che passa per (tx, ty).
        Ritorna (kappa, lunghezza, dtheta), oppure None se il punto e' dietro o |kappa| > kappa_max.
        """
        dx = tx - x
        dy = ty - y
        xl = c * dx + s * dy
        yl = c * dy - s * dx
        d2 = xl * xl + yl * yl
        if xl <= 0.0 or d2 < 1e-12:
            return None
        kappa = 2.0 * yl / d2
        # Tolleranza: un arco di _steer saturato a kappa_max, ricalcolato dalla corda, esce fino a 1e-14
        # oltre il limite; senza, il 55% di questi archi era scartato (shortcut bloccato nel log 18:13)
        if abs(kappa) > self.kappa_max + 1e-9:
            return None
        dth = 2.0 * math.atan2(yl,xl)
        length = dth / kappa if abs(kappa) > 1e-9 else math.sqrt(d2)
        return kappa,length,dth

    def _biarc(self,p: Node,q: Node):
        """
        Due archi tangenti da posa p a posa q, con tangenti di ugual lunghezza d:
        il punto di giunzione e' il medio tra p + d*t_p e q - d*t_q.
        Ritorna [(k1, l1, dth1), (k2, l2, dth2)] oppure None.
        """
        c0,s0,c1,s1 = p.cos_theta,p.sin_theta,q.cos_theta,q.sin_theta
        vx = q.x - p.x
        vy = q.y - p.y
        tt = c0 * c1 + s0 * s1
        vt = vx * (c0 + c1) + vy * (s0 + s1)
        vv = vx * vx + vy * vy
        den = 2.0 * (1.0 - tt)
        if den < 1e-9:
            proj = vx * c1 + vy * s1
            if proj <= 0.0:
                return None
            d = vv / (4.0 * proj)
        else:
            d = (-vt + math.sqrt(vt * vt + den * vv)) / den
        if d <= 0.0:
            return None
        q1x = p.x + d * c0
        q1y = p.y + d * s0
        q2x = q.x - d * c1
        q2y = q.y - d * s1
        tx = q2x - q1x
        ty = q2y - q1y
        n = math.hypot(tx,ty)
        if n < 1e-9:
            return None
        mx = 0.5 * (q1x + q2x)
        my = 0.5 * (q1y + q2y)
        a1 = self._arc_connect(p.x,p.y,c0,s0,mx,my)
        if a1 is None:
            return None
        a2 = self._arc_connect(mx,my,tx / n,ty / n,q.x,q.y)
        if a2 is None:
            return None
        return [a1,a2]

    # TODO DA RIVEDERE PERCHÉ NON PERFORMA BENE
    def _rewire(self,new_node: Node,near_node_indices: List[int]):
        """
        Rewire (RRT*): ricollega i vicini a new_node se il costo scende, solo con collegamenti esatti.
        - Vicino foglia: heading libero, basta un arco che arriva sul nodo (heading e kappa aggiornati).
        - Altrimenti biarc che conserva posizione e heading del vicino.
        Vincoli: |k| <= kappa_max su ogni arco; |dk| <= sigma*l alla partenza da new_node e tra i due
        archi; la kappa d'arrivo resta compatibile con il primo arco di ogni figlio del vicino.
        Cicli impossibili: un antenato di new_node ha costo minore, quindi il lower bound lo scarta.
        """
        sigma = self.max_kappa_rate
        for i in near_node_indices:
            q = self.node_list[i]
            if q is new_node or q is new_node.parent or q is self.start:
                continue
            dx = q.x - new_node.x
            dy = q.y - new_node.y
            if new_node.cost + math.sqrt(dx * dx + dy * dy) * self._inv_v_max >= q.cost:
                continue

            arcs = None
            new_heading = None
            if not q.children:
                arc = self._arc_connect(new_node.x,new_node.y,new_node.cos_theta,new_node.sin_theta,q.x,q.y)
                if arc is not None and abs(arc[0] - new_node.kappa) <= sigma * arc[1]:
                    arcs = [arc]
                    new_heading = new_node.theta + arc[2]
            if arcs is None:
                arcs = self._biarc(new_node,q)
                if arcs is None:
                    continue
                (k1,l1,_),(k2,l2,_) = arcs
                if abs(k1 - new_node.kappa) > sigma * l1 or abs(k2 - k1) > sigma * l2:
                    continue
                if any(abs(ch.segs[0][0] - k2) > sigma * ch.segs[0][1] for ch in q.children):
                    continue

            cost = new_node.cost
            for k,l,_ in arcs:
                cost += self._arc_cost(k,l)
            if cost >= q.cost:
                continue

            # Punti lungo gli archi, collision check solo se il costo e' migliorativo
            path = []
            x,y,th = new_node.x,new_node.y,new_node.theta
            for k,l,dth in arcs:
                pts = self._arc_points(x,y,th,k,l)
                path.extend(pts)
                x,y = pts[-1][0],pts[-1][1]
                th = th + dth
            if not self.collision_checker.is_path_free(path):
                continue

            if q.parent is not None and q in q.parent.children:
                q.parent.children.remove(q)
            old_cost = q.cost
            q.parent = new_node
            q.cost = cost
            q.kappa = arcs[-1][0]
            q.segs = [(k,l) for k,l,_ in arcs]
            if new_heading is not None:
                self._set_heading(q,new_heading)
            q.path = path[:-1] + [(q.x,q.y,q.theta,q.kappa)]
            new_node.children.append(q)
            self._propagate_cost_to_children(q,old_cost,cost)

    def _goal_terminals(self) -> List[Node]:
        """
        Pose d'arrivo candidate per lo shortcut: punti su una retta trasversale alla pista 0.3 m
        oltre la fine della centerline, ogni terminal_spacing m entro sample_radius_centerline dal
        centro, con l'heading della pista (direzione degli ultimi ~1.5 m di centerline). Si tengono
        solo quelli oltre la goal line e senza collisioni. Senza centerline: lungo la goal line, con
        heading normale alla goal line.
        """
        if len(self.centerline) >= 2:
            cl = self.centerline
            a,b = cl[max(0,len(cl) - 4)],cl[-1]
            h = math.atan2(b[1] - a[1],b[0] - a[0])
            cx,cy = b[0] + 0.3 * math.cos(h),b[1] + 0.3 * math.sin(h)
        else:
            n = math.hypot(self.goal_nx,self.goal_ny)
            h = math.atan2(self.goal_ny,self.goal_nx)
            cx = self.goal_mx + 0.3 * self.goal_nx / n
            cy = self.goal_my + 0.3 * self.goal_ny / n
        lx,ly = -math.sin(h),math.cos(h)
        half = self.sample_radius_centerline
        m = int(half / self.terminal_spacing)
        out = []
        for i in range(-m,m + 1):
            x = cx + i * self.terminal_spacing * lx
            y = cy + i * self.terminal_spacing * ly
            if self._dist_to_goal_line(x,y) <= 0 and self.collision_checker.is_point_free(x,y):
                T = Node(float(x),float(y),h,0.0)
                T.cost = self.terminal_lateral_weight * (i * self.terminal_spacing) ** 2
                out.append(T)
        return out

    @staticmethod
    def _chain_points(node: Node):
        """Punti della catena dell'albero dalla radice a node (radice esclusa: e' la posa di partenza)."""
        pts = []
        while node.parent is not None:
            pts.extend(node.path)
            node = node.parent
        return pts

    def _in_corridor(self,pts) -> bool:
        """True se tutti i punti stanno entro sample_radius_centerline dalla centerline (la zona che
        l'RRT campiona): lo shortcut non deve uscire dalla pista passando tra due coni. I punti prima
        dell'inizio della centerline non contano: alla partenza puo' iniziare 2.5 m davanti all'auto."""
        if not self.corridor_check or self._cl_tree is None:
            return True
        xy = np.array([(p[0],p[1]) for p in pts])
        d,i = self._cl_tree.query(xy)
        cl = self._cl_tree.data
        before = (i == 0) & ((xy - cl[0]) @ (cl[min(1,len(cl) - 1)] - cl[0]) < 0)
        return bool(np.all(before | (d <= self.sample_radius_centerline + 0.1)))

    def _shortcut(self,nodes: List[Node],anchored: bool = False):
        """
        Shortcutting del path con primitive esatte, sui nodi dell'albero. Dalla posa corrente P
        (all'inizio la radice) si collega con un solo arco il nodo piu' lontano della catena
        raggiungibile; la sua posa diventa P. Se da P nessun arco funziona, biarc verso la posa
        originale di un nodo (heading ripristinato, kappa compatibile con il suo arco originale
        successivo), da cui la catena originale torna valida.
        Fine del path (goal_terminals): invece dell'ultimo nodo, che sta in un punto laterale casuale,
        una posa d'arrivo di _goal_terminals raggiunta con un biarc allineato alla pista, la meno
        costosa tra quelle fattibili. terminal_mode 'end': si prova solo quando il nodo piu' lontano
        raggiungibile e' l'ultimo (la traiettoria resta quella dei nodi). 'direct': si prova da ogni P
        prima dei nodi (piu' dritto, ma quando riesce la forma e' quella del biarc).
        Quando un passo raggiunge l'ultimo nodo (con un arco o un biarc) si prova la posa d'arrivo da
        P; se nessun biarc e' libero, arco fino a un nodo intermedio e biarc da li' (finish).
        anchored=True (secondo tentativo di _extract_path, se il primo restituisce None): niente archi
        verso nodi lontani, che lasciano P con un heading nuovo da cui puo' non esserci uscita; ogni
        passo finisce su una posa originale (biarc compatibile con l'arco successivo, oppure l'arco
        dell'albero verso il nodo successivo), quindi il passo successivo esiste sempre.
        Vincoli su ogni arco: |k| <= kappa_max, |dk| <= sigma*l, nessuna collisione, dentro la fascia
        di campionamento (_in_corridor). Ritorna (path denso, costo) oppure None (path originale).
        """
        sigma = self.max_kappa_rate
        terminals = self._goal_terminals() if self.goal_terminals else []

        def free(pts):
            return self.collision_checker.is_path_free(pts) and self._in_corridor(pts)

        def biarc_to(P,q,k_next=None,l_next=None):
            b = self._biarc(P,q)
            if b is None:
                return None
            (k1,l1,d1),(k2,l2,_) = b
            if abs(k1 - P.kappa) > sigma * l1 or abs(k2 - k1) > sigma * l2:
                return None
            if k_next is not None and abs(k_next - k2) > sigma * l_next:
                return None
            pts1 = self._arc_points(P.x,P.y,P.theta,k1,l1)
            pts2 = self._arc_points(pts1[-1][0],pts1[-1][1],P.theta + d1,k2,l2)
            pts = pts1 + pts2
            if not free(pts):
                return None
            return (pts[:-1] + [(q.x,q.y,q.theta,k2)],self._arc_cost(k1,l1) + self._arc_cost(k2,l2),
                    Node(q.x,q.y,q.theta,k2))

        def best_terminal(P):
            best = None
            best_score = inf
            for T in terminals:
                st = biarc_to(P,T)
                # T.cost: penalita' sullo scostamento laterale, solo per la scelta (non entra nel path)
                if st is not None and st[1] + T.cost < best_score:
                    best,best_score = st,st[1] + T.cost
            return best

        def arc_to(P,j):
            q = nodes[j]
            arc = self._arc_connect(P.x,P.y,P.cos_theta,P.sin_theta,q.x,q.y)
            if arc is None:
                return None
            k,l,dth = arc
            if abs(k - P.kappa) > sigma * l:
                return None
            pts = self._arc_points(P.x,P.y,P.theta,k,l)
            if not free(pts):
                return None
            theta = (P.theta + dth + math.pi) % TWO_PI - math.pi
            return (j,pts[:-1] + [(q.x,q.y,theta,k)],self._arc_cost(k,l),Node(q.x,q.y,theta,k))

        def finish(P,i):
            """Arrivo su una posa d'arrivo da P, oppure arco fino a un nodo intermedio e da li' biarc
            (nei log, all'ingresso delle curve il biarc diretto da P tocca un cono)."""
            t = best_terminal(P)
            if t is not None:
                return t
            for j in range(last - 1,i,-1):
                a = arc_to(P,j)
                t = best_terminal(a[3]) if a is not None else None
                if t is not None:
                    return a[1] + t[0],a[2] + t[1],t[2]
            return None

        root = nodes[0]
        P = Node(root.x,root.y,root.theta,root.kappa)
        dense = [(P.x,P.y,P.theta,P.kappa)]
        cost = root.cost
        i = 0
        last = len(nodes) - 1
        while i < last:
            step = None
            on_terminal = False
            if terminals and self.terminal_mode == 'direct':
                t = best_terminal(P)
                if t is not None:
                    step = (last,) + t
                    on_terminal = True
            if step is None and not anchored:
                for j in range(last,i,-1):
                    step = arc_to(P,j)
                    if step is not None:
                        break
            if step is None:
                for j in range(last,i,-1):
                    nxt = nodes[j + 1].segs[0] if j < last else (None,None)
                    st = biarc_to(P,nodes[j],*nxt)
                    if st is not None:
                        step = (j,) + st
                        break
            if step is None and anchored:
                # Da una posa originale si prende l'arco dell'albero verso il nodo successivo cosi' com'e'
                # (gia' libero da collisioni, Δκ compatibile per costruzione): nel peggiore dei casi il
                # risultato e' la catena originale, che era il ripiego, quindi qui non ci si blocca mai
                q = nodes[i + 1]
                step = (i + 1,list(q.path),q.cost - nodes[i].cost,Node(q.x,q.y,q.theta,q.kappa))
            if step is None:
                return None
            if step[0] == last and terminals and not on_terminal:
                t = finish(P,i)
                if t is not None:
                    step = (last,) + t
                    on_terminal = True
            i,pts,c,P = step
            dense.extend(pts)
            cost += c
        self.on_terminal = on_terminal
        return dense,cost

    def _shortcut_centerline(self,nodes: List[Node]):
        """
        Shortcutting come _shortcut, ma i candidati sono anche pose della centerline (punto e
        direzione locale, una ogni ~1.5 m), raggiunte con un biarc che arriva allineato. I candidati
        sono ordinati per avanzamento lungo la centerline (indice del punto piu' vicino) e si prende
        il piu' avanzato fattibile: nodo dell'albero con un arco (o, se l'arco non va, biarc verso la
        sua posa originale, compatibile con il suo arco successivo), oppure posa della centerline.
        Obiettivo finale preferito: la posa della centerline 0.3 m oltre la goal line (biarc
        allineato); altrimenti l'ultimo nodo dell'albero, oltre la goal line.
        Vincoli su ogni arco: |k| <= kappa_max, |dk| <= sigma*l, nessuna collisione.
        Nei rettilinei la centerline e' dritta: il path vi si aggancia invece di passare per i nodi,
        che sono sparsi entro sample_radius_centerline. Ritorna (path, costo) oppure None.
        """
        if self._cl_tree is None or len(self.centerline) < 3:
            return None
        sigma = self.max_kappa_rate
        cl = self.centerline
        poses = []
        run = 0.0
        kept = -inf
        for m in range(1,len(cl) - 1):
            run += math.hypot(cl[m][0] - cl[m - 1][0],cl[m][1] - cl[m - 1][1])
            if run - kept >= 1.5:
                h = math.atan2(cl[m + 1][1] - cl[m - 1][1],cl[m + 1][0] - cl[m - 1][0])
                poses.append((float(m),Node(float(cl[m][0]),float(cl[m][1]),h,0.0)))
                kept = run
        _,prog = self._cl_tree.query(np.array([[n.x,n.y] for n in nodes]))
        prog = [float(p) for p in prog]
        last = len(nodes) - 1
        prog[last] = inf
        # Obiettivo finale preferito: posa della centerline appena oltre la goal line, allineata alla
        # direzione degli ultimi punti. L'ultimo nodo dell'albero e' in un punto laterale casuale
        # (entro sample_radius_centerline): finire li' fa derivare il piano successivo.
        a,b = cl[max(0,len(cl) - 4)],cl[-1]
        h_end = math.atan2(b[1] - a[1],b[0] - a[0])
        tx,ty = b[0] + 0.3 * math.cos(h_end),b[1] + 0.3 * math.sin(h_end)
        terminal = Node(float(tx),float(ty),h_end,0.0) if self._dist_to_goal_line(tx,ty) <= 0 else None

        def try_arc(P,q):
            arc = self._arc_connect(P.x,P.y,P.cos_theta,P.sin_theta,q.x,q.y)
            if arc is None:
                return None
            k,l,dth = arc
            if abs(k - P.kappa) > sigma * l:
                return None
            pts = self._arc_points(P.x,P.y,P.theta,k,l)
            if not self.collision_checker.is_path_free(pts):
                return None
            theta = (P.theta + dth + math.pi) % TWO_PI - math.pi
            return pts[:-1] + [(q.x,q.y,theta,k)],self._arc_cost(k,l),Node(q.x,q.y,theta,k)

        def try_biarc(P,q,k_next=None,l_next=None):
            b = self._biarc(P,q)
            if b is None:
                return None
            (k1,l1,d1),(k2,l2,_) = b
            if abs(k1 - P.kappa) > sigma * l1 or abs(k2 - k1) > sigma * l2:
                return None
            if k_next is not None and abs(k_next - k2) > sigma * l_next:
                return None
            pts1 = self._arc_points(P.x,P.y,P.theta,k1,l1)
            pts2 = self._arc_points(pts1[-1][0],pts1[-1][1],P.theta + d1,k2,l2)
            pts = pts1 + pts2
            if not self.collision_checker.is_path_free(pts):
                return None
            return (pts[:-1] + [(q.x,q.y,q.theta,k2)],self._arc_cost(k1,l1) + self._arc_cost(k2,l2),
                    Node(q.x,q.y,q.theta,k2))

        root = nodes[0]
        P = Node(root.x,root.y,root.theta,root.kappa)
        cur = prog[0]
        dense = [(P.x,P.y,P.theta,P.kappa)]
        cost = root.cost
        done = False
        while not done:
            cands = [(prog[j],0,j) for j in range(1,last + 1) if prog[j] > cur]
            cands += [(pm,1,k) for k,(pm,_) in enumerate(poses) if pm > cur]
            cands.sort(key=lambda c: -c[0])
            if terminal is not None:
                cands.insert(0,(inf,2,-1))
            step = None
            for pr,kind,idx in cands:
                if kind == 0:
                    q = nodes[idx]
                    step = try_arc(P,q)
                    if step is None:
                        nxt = nodes[idx + 1].segs[0] if idx < last else (None,None)
                        step = try_biarc(P,q,*nxt)
                elif kind == 1:
                    step = try_biarc(P,poses[idx][1])
                else:
                    step = try_biarc(P,terminal)
                if step is not None:
                    done = (kind == 0 and idx == last) or kind == 2
                    self.on_terminal = kind == 2
                    cur = pr
                    break
            if step is None:
                return None
            pts,c,P = step
            dense.extend(pts)
            cost += c
        return dense,cost

    def _extract_path(self,last_node: Node) -> Tuple[List[Tuple[float,float,float,float]],float]:
        """
        Extract the full dense path from root to last_node by tracing parent chain
        and concatenating all intermediate kinematic paths.
        Il path e' quello esatto dell'albero: punti ogni <= path_resolution lungo archi che
        rispettano kappa_max e sigma per costruzione. Niente B-spline, che ne alterava
        curvatura e clearance.

        Returns:
            Tuple of (dense_path, cost) where dense_path is a list of (x, y, theta, kappa).
        """
        # Risali la catena di nodi
        nodes = []
        curr = last_node
        while curr is not None:
            nodes.append(curr)
            curr = curr.parent
        nodes.reverse()

        # Concatena i path cinematici intermedi di ogni nodo
        dense = [(nodes[0].x,nodes[0].y,nodes[0].theta,nodes[0].kappa)]
        for node in nodes[1:]:
            dense.extend(node.path)  # (x, y, theta) da _steer

        if self.shortcut and len(nodes) > 2:
            short = self._shortcut_centerline(nodes) if self.shortcut_centerline else None
            if short is None:
                short = self._shortcut(nodes)
            if short is None:
                short = self._shortcut(nodes,anchored=True)
            if short is not None:
                return short
        self.on_terminal = False
        # Path esatto: archi a curvatura costante, nessuno smoothing a valle
        return dense,last_node.cost
