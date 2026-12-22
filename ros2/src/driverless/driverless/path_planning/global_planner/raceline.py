"""
QP del global planner. Indipendente da ROS.

Spec (docs/Global_Path_Planner_architecture.md), sezioni "Variabili di decisione e geometria" e
"Funzione obiettivo". Incognite: α_i, spostamento del nodo p_i lungo la normale n_i, r_i = p_i + α_i n_i.
Spline cubica chiusa con parametro t in [0, 1] su ogni tratto: x'' = M x, x' = D1 x.
Curvatura linearizzata con le derivate prime del riferimento: κ ≈ κ_ref + E_κ α.
Obiettivo J = J_κ / J_κ⁰ + ε J_s / J_s⁰ = ½ αᵀ H α + fᵀ α + const.

Passi della roadmap: 3 matrici e obiettivo; 4 margine, limiti semplici su α e soluzione con quadprog;
5 iterazione con smorzamento e arresto (iterate); 6 ingombro con γ (footprint_limits), verifica esatta
rettangolo-coni con aumento di w_s,i (footprint_clearance, solve_raceline); 7 vincolo di sterzo nel QP
(solve_qp con steering) e verifica della κ esatta; 8 profilo di velocità e T (speed_profile).
I parametri fisici (vettura, coni, margini) arrivano dal chiamante: i valori stanno in global_planner.yaml.
"""
import numpy as np
import quadprog
from scipy.spatial import cKDTree
import time

from .preprocessing import BLUE, ORANGE_SMALL, YELLOW, closed_centerline, resample_closed, track_geometry


def spline_matrices(n):
    """M e D1 della spline cubica chiusa per n nodi (spec: B ciclica 4/1, C ciclica −12/6, S scorrimento)."""
    I = np.eye(n)
    S = np.roll(I, 1, axis=1)  # (S x)_i = x_{i+1}
    M = np.linalg.solve(4 * I + S + S.T, -12 * I + 6 * (S + S.T))
    D1 = (S - I) - (I / 3 + S / 6) @ M
    return M, D1


def curvature_terms(P, normals, M, D1):
    """κ_ref e E_κ: curvatura del riferimento P e sua derivata rispetto ad α, a derivate prime fisse."""
    xp, yp = D1 @ P[:, 0], D1 @ P[:, 1]
    den = (xp ** 2 + yp ** 2) ** 1.5
    kref = (xp * (M @ P[:, 1]) - yp * (M @ P[:, 0])) / den
    # E_κ = Q_y M N_y − Q_x M N_x, con Q_x = diag(ȳ'/den), Q_y = diag(x̄'/den), N = diag(n)
    Ek = (xp / den)[:, None] * (M * normals[:, 1]) - (yp / den)[:, None] * (M * normals[:, 0])
    return kref, Ek


def objective(P, normals, eps=0.0, norm=None):
    """
    Obiettivo del QP nella forma ½ αᵀ H α + fᵀ α + const.

    P (N, 2) riferimento chiuso; normals (N, 2) normali unitarie a sinistra (le stesse di track_geometry,
    lungo cui sono misurate le larghezze); eps peso della distanza;
    norm = (J_κ⁰, J_s⁰): fissati alla prima iterazione e passati alle successive; None = calcolali su P.

    Ritorna dict: H, f, const, kref, Ek, Jk0, Js0, M, D1.
    """
    P = np.asarray(P, dtype=float)
    normals = np.asarray(normals, dtype=float)
    M, D1 = spline_matrices(len(P))
    kref, Ek = curvature_terms(P, normals, M, D1)

    # J_s: A = S − I differenza in avanti ciclica; A N_x = differenza in avanti delle colonne di diag(n_x)
    dx = np.roll(P[:, 0], -1) - P[:, 0]
    dy = np.roll(P[:, 1], -1) - P[:, 1]
    I = np.eye(len(P))
    A = np.roll(I, 1, axis=1) - I
    ANx, ANy = A * normals[:, 0], A * normals[:, 1]

    Jk0, Js0 = norm if norm is not None else (kref @ kref, dx @ dx + dy @ dy)
    H = 2 / Jk0 * Ek.T @ Ek + 2 * eps / Js0 * (ANx.T @ ANx + ANy.T @ ANy)
    f = 2 / Jk0 * Ek.T @ kref + 2 * eps / Js0 * (ANx.T @ dx + ANy.T @ dy)
    const = kref @ kref / Jk0 + eps * (dx @ dx + dy @ dy) / Js0
    return dict(H=(H + H.T) / 2, f=f, const=const, kref=kref, Ek=Ek, Jk0=Jk0, Js0=Js0, M=M, D1=D1)


def exact_curvature(R, M, D1):
    """Curvatura esatta nei nodi della spline cubica chiusa (parametro uniforme) per i punti R."""
    xp, yp = D1 @ R[:, 0], D1 @ R[:, 1]
    return (xp * (M @ R[:, 1]) - yp * (M @ R[:, 0])) / (xp ** 2 + yp ** 2) ** 1.5


def safety_margin(P, g, cones, half_small, half_big, d_map, d_track):
    """
    Margine per nodo w_s,i = r_c,i + d_map + d_track (spec, "Margine per nodo").

    r_c,i: metà base del cono più grande tra il più vicino a sinistra e il più vicino a destra del nodo P_i.
    g: uscita di track_geometry (coni per lato); cones: (K, 3) con il colore, per la dimensione della base.
    half_small: blu, gialli, arancioni piccoli; half_big: arancioni grandi e colori sconosciuti (prudenza).
    d_track: errore d'inseguimento, all'inizio uguale in tutti i nodi, poi da misurare nodo per nodo in FSDS.
    """
    cones = np.asarray(cones, dtype=float).reshape(-1, 3)
    half = np.where(np.isin(cones[:, 2], (BLUE, YELLOW, ORANGE_SMALL)), half_small, half_big)
    by_pos = cKDTree(cones[:, :2])
    rc = np.zeros(len(P))
    for side in (g['cones_left'], g['cones_right']):
        nearest = side[cKDTree(side).query(P)[1]]
        rc = np.maximum(rc, half[by_pos.query(nearest)[1]])
    return rc + d_map + d_track


def box_limits(g, b, w_s):
    """Limiti semplici su α (spec eq. di Heilmeier, ingombro senza γ): −w_R + b/2 + w_s ≤ α ≤ w_L − b/2 − w_s."""
    lo = -g['w_right'] + b / 2 + w_s
    up = g['w_left'] - b / 2 - w_s
    return lo, up


def lateral_extent(gamma, b, a_f, a_r):
    """e(γ): sporgenza del rettangolo verso il bordo, misurata perpendicolarmente al bordo (spec, eq. di Zhang)."""
    s = np.sin(gamma)
    return b / 2 * np.cos(gamma) + a_f * np.maximum(s, 0) + a_r * np.maximum(-s, 0)


def _wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def footprint_limits(g, b, a_f, a_r, ws_left, ws_right, max_gamma):
    """
    Limiti su α con l'ingombro del rettangolo (spec, "Limiti su α"):
      α ≤ w_L − (e(γ_L) + w_s,L) / cos γ_L,   α ≥ −w_R + (e(γ_R) + w_s,R) / cos γ_R
    γ_L = ψ − θ_L, γ_R = θ_R − ψ (positivo quando il muso punta verso quel bordo), dal riferimento in g
    (iterate passa θ dalla corda lunga quanto l'auto, chord_angles).
    ws_left, ws_right: margine per lato (w_s,i più gli aumenti della verifica esatta).
    Ritorna lo, up, gamma_left, gamma_right. ValueError se |γ| > max_gamma in qualche nodo.
    """
    gl = _wrap(g['psi'] - g['theta_left'])
    gr = _wrap(g['theta_right'] - g['psi'])
    bad = np.flatnonzero((np.abs(gl) > max_gamma) | (np.abs(gr) > max_gamma))
    if len(bad):
        raise ValueError(f"angolo linea-bordo oltre {np.degrees(max_gamma):.0f}° in {len(bad)} nodi, "
                         f"primi: {bad[:10].tolist()}")
    up = g['w_left'] - (lateral_extent(gl, b, a_f, a_r) + ws_left) / np.cos(gl)
    lo = -g['w_right'] + (lateral_extent(gr, b, a_f, a_r) + ws_right) / np.cos(gr)
    return lo, up, gl, gr


def chord_angles(poly, pts, half_len):
    """Direzione del bordo chiuso poly (campionato a passo ~costante) nei punti pts, presa dalla corda tra i punti
    del bordo a ±half_len di arco. Con half_len = metà lunghezza dell'auto rispetta l'ipotesi della spec (bordo
    rettilineo lungo la vettura): uno scalino di coni più corto dell'auto (porta di partenza in D: 0.35 m su
    0.5 m, 35° nel punto) non si legge come una vettura storta. Lo scalino vero lo controlla la verifica esatta."""
    step = np.mean(np.hypot(*np.diff(poly, axis=0).T))
    k = max(1, int(round(half_len / step)))
    i = cKDTree(poly).query(pts)[1]
    d = poly[(i + k) % len(poly)] - poly[(i - k) % len(poly)]
    return np.arctan2(d[:, 1], d[:, 0])


def cone_squares(g, cones, half_small, half_big):
    """
    Coni come quadrati con un lato parallelo al bordo (utente, 2026-12-21): la distanza dal centro al lato
    verso la pista è metà base, la stessa r_c di safety_margin.
    Ritorna xy (K, 2), half (K,), angle (K,) direzione del bordo nel cono, side (K,) 0 sinistra, 1 destra.
    """
    cones = np.asarray(cones, dtype=float).reshape(-1, 3)
    half_all = np.where(np.isin(cones[:, 2], (BLUE, YELLOW, ORANGE_SMALL)), half_small, half_big)
    by_pos = cKDTree(cones[:, :2])
    out = []
    for side, C in enumerate((g['cones_left'], g['cones_right'])):
        t = np.roll(C, -1, axis=0) - np.roll(C, 1, axis=0)   # coni ordinati lungo il bordo chiuso
        out.append((C, half_all[by_pos.query(C)[1]], np.arctan2(t[:, 1], t[:, 0]), np.full(len(C), side)))
    return tuple(np.concatenate(v) for v in zip(*out))


def _box(center, ang, x0, x1, hy):
    """Vertici (K, 4, 2) in senso antiorario del rettangolo [x0, x1] × [−hy, hy] ruotato di ang e traslato."""
    lx = np.stack((x0, x1, x1, x0), axis=-1)
    ly = np.stack((-hy, -hy, hy, hy), axis=-1)
    c, s = np.cos(ang)[:, None], np.sin(ang)[:, None]
    return np.stack((center[:, None, 0] + c * lx - s * ly, center[:, None, 1] + s * lx + c * ly), axis=-1)


def _point_edges(p, poly):
    """Distanza minima (K,) tra i vertici p (K, 4, 2) e i lati di poly (K, 4, 2)."""
    a = poly[:, None, :, :]
    d = np.roll(poly, -1, axis=1)[:, None, :, :] - a
    w = p[:, :, None, :] - a
    t = np.clip(np.sum(w * d, axis=-1) / np.sum(d * d, axis=-1), 0, 1)
    return np.hypot(*np.moveaxis(w - t[..., None] * d, -1, 0)).min(axis=(1, 2))


def polygon_distance(A, B):
    """Distanza con segno tra coppie di quadrilateri convessi A, B (K, 4, 2): > 0 separati (distanza esatta),
    < 0 sovrapposti (−profondità minima sugli assi dei lati, teorema dell'asse separatore)."""
    sep = np.full(len(A), -np.inf)
    for P in (A, B):
        for e in (0, 1):
            ax = P[:, e + 1] - P[:, e]
            ax = np.stack((-ax[:, 1], ax[:, 0]), axis=-1) / np.hypot(ax[:, 0], ax[:, 1])[:, None]
            pa, pb = np.einsum('kvj,kj->kv', A, ax), np.einsum('kvj,kj->kv', B, ax)
            sep = np.maximum(sep, np.maximum(pb.min(1) - pa.max(1), pa.min(1) - pb.max(1)))
    dist = np.minimum(_point_edges(A, B), _point_edges(B, A))
    return np.where(sep > 0, dist, sep)


def footprint_clearance(R, squares, b, a_f, a_r, reach=3.0):
    """
    Verifica esatta: in ogni nodo di R il rettangolo della vettura (P al centro dell'asse posteriore, direzione
    della spline chiusa della linea) contro i quadrati dei coni entro reach dal rettangolo.
    Ritorna d_left, d_right (N,): distanza con segno minima dai coni di ciascun lato (inf se nessuno),
    e i dati per i grafici: heading (N,), nearest_left, nearest_right (indice del cono più vicino, −1 se nessuno).
    """
    xy, half, ang, side = squares
    M, D1 = spline_matrices(len(R))
    heading = np.arctan2(D1 @ R[:, 1], D1 @ R[:, 0])
    u = np.column_stack((np.cos(heading), np.sin(heading)))
    center = R + (a_f - a_r) / 2 * u
    rad = np.hypot((a_f + a_r) / 2, b / 2) + np.sqrt(2) * half.max() + reach
    pairs = [(i, j) for i, near in enumerate(cKDTree(xy).query_ball_point(center, rad)) for j in near]
    i, j = np.array(pairs, dtype=int).reshape(-1, 2).T
    n = len(i)
    car = _box(R[i], heading[i], np.full(n, -a_r), np.full(n, a_f), np.full(n, b / 2))
    cone = _box(xy[j], ang[j], -half[j], half[j], half[j])
    d = polygon_distance(car, cone)
    out = []
    for s in (0, 1):
        m = side[j] == s
        dmin = np.full(len(R), np.inf)
        np.minimum.at(dmin, i[m], d[m])
        near = np.full(len(R), -1)
        hit = m & (d == dmin[i])
        near[i[hit]] = j[hit]
        out += [dmin, near]
    return out[0], out[2], heading, out[1], out[3]


def _extra_on_nodes(P, extra):
    """Aumenti di w_s (verifica esatta) portati sui nodi di P: ogni nodo prende il massimo degli aumenti salvati
    entro radius dalla sua posizione. extra = (xy (K, 2), extra_left (K,), extra_right (K,), radius) o None."""
    eL, eR = np.zeros(len(P)), np.zeros(len(P))
    if extra is None or not len(extra[0]):
        return eL, eR
    xy, el, er, radius = extra
    for i, near in enumerate(cKDTree(xy).query_ball_point(P, radius)):
        if near:
            eL[i], eR[i] = el[near].max(), er[near].max()
    return eL, eR


def solve_qp(H, f, lo, up, steering=None):
    """
    min ½ αᵀ H α + fᵀ α con lo ≤ α ≤ up, risolto con quadprog (minimizza ½ xᵀGx − aᵀx con Cᵀx ≥ b).
    steering = (Ek, kref, kappa_bound): aggiunge il vincolo di sterzo della spec sulla curvatura linearizzata,
    −κ_bound ≤ κ_ref + E_κ α ≤ κ_bound, cioè E_κ α ≥ −κ_bound − κ_ref e −E_κ α ≥ −κ_bound + κ_ref.
    ValueError se un nodo ha lo > up (nessuno spazio) o se quadprog non trova soluzione.

    Diagnostica possibile, non implementata (utente, 2026-12-21: per ora non serve). Con il vincolo di sterzo i
    nodi sono legati tra loro e quadprog dice solo "vincoli incompatibili", senza dove. Per dire dove e di quanto:
    secondo QP sempre risolvibile con scarti s ≥ 0, −κ_bound − s ≤ κ_ref + E_κ α ≤ κ_bound + s, costo ½ρ‖s‖²
    con ρ grande (variabili [α, s], H a blocchi con ρ I su s). I nodi con s_i > 0 sono quelli dove lo sterzo non
    basta e s_i è la curvatura che manca: si riportano nodi, posizione, |κ| richiesta e κ_bound. Solo per il
    messaggio: la linea di quel QP non si usa (il rilassamento del vincolo è una decisione aperta dell'utente).
    """
    bad = np.flatnonzero(lo > up)
    if len(bad):
        raise ValueError(f"limiti impossibili (lo > up) in {len(bad)} nodi, primi: {bad[:10].tolist()}")
    I = np.eye(len(f))
    C, b = [I, -I], [lo, -up]
    if steering is not None:
        Ek, kref, kb = steering
        C += [Ek.T, -Ek.T]
        b += [-kb - kref, -kb + kref]
    try:
        return quadprog.solve_qp(H, -f, np.hstack(C), np.concatenate(b), 0)[0]
    except ValueError as e:
        what = f"vincolo di sterzo κ_bound {steering[2]:.4f} 1/m" if steering is not None else "limiti di pista"
        raise ValueError(f"QP impossibile con {what}: {e}") from e


def iterate(P0, cones, car_width, half_small, half_big, d_map, d_track, ds, eps=0.0, damping=(1 / 3, 2 / 3),
            stop_dkappa=0.005, max_iterations=10, step=0.1, max_width=10.0, footprint=None, norm=None, extra=None,
            kappa_bound=None):
    """
    Ciclo interno della spec (sezione "Iterazione").

    footprint: None = limiti semplici con b/2 (passo 5); (a_f, a_r, max_gamma) = ingombro con γ (passo 6).
    norm: (J_κ⁰, J_s⁰) già fissati (ripartenza dopo la verifica esatta); None = dalla prima iterazione.
    extra: aumenti di w_s dalla verifica esatta (vedi _extra_on_nodes), riportati sui nodi a ogni iterazione.
    kappa_bound: None = senza vincolo di sterzo (passi 5-6); valore = |κ linearizzata| ≤ kappa_bound nel QP (passo 7).

    Iterazione k: geometria e margini sul riferimento P (k = 1: P0, la centerline), obiettivo con J⁰ fissati
    alla prima iterazione, QP, passo smorzato α̃ = c_k α* (c = damping[k-1], poi 1), nuova linea
    R = P + α̃ n. Arresto: Δκ = max |κ linearizzata − κ esatta| sui nodi di R sotto stop_dkappa, controllato
    solo a passo intero (c = 1): con lo smorzamento il passo è piccolo e Δκ lo è per forza, anche lontano
    dalla soluzione. Poi R ricampionata a passo ds diventa il riferimento successivo (o l'uscita).

    Ritorna (P, history, converged): P linea finale a passo ~ds; history: un dict per iterazione.
    """
    P = np.asarray(P0, dtype=float)
    history = []
    for k in range(1, max_iterations + 1):
        t0 = time.perf_counter()
        g = track_geometry(P, cones, step, max_width)
        w_s = safety_margin(P, g, cones, half_small, half_big, d_map, d_track)
        gmax = 0.0
        if footprint is None:
            lo, up = box_limits(g, car_width, w_s)
        else:
            eL, eR = _extra_on_nodes(P, extra)
            a_f, a_r, max_gamma = footprint
            half = (a_f + a_r) / 2
            gc = dict(g, theta_left=chord_angles(g['left'], P + g['w_left'][:, None] * g['n'], half),
                      theta_right=chord_angles(g['right'], P - g['w_right'][:, None] * g['n'], half))
            lo, up, gl, gr = footprint_limits(gc, car_width, a_f, a_r, w_s + eL, w_s + eR, max_gamma)
            gmax = float(np.degrees(np.maximum(np.abs(gl), np.abs(gr)).max()))
        o = objective(P, g['n'], eps, norm)
        norm = (o['Jk0'], o['Js0'])
        steering = None if kappa_bound is None else (o['Ek'], o['kref'], kappa_bound)
        a = solve_qp(o['H'], o['f'], lo, up, steering)
        k_qp = o['kref'] + o['Ek'] @ a
        steer_active = 0 if kappa_bound is None else int(np.sum(np.abs(k_qp) > kappa_bound - 1e-6))
        Rs = P + a[:, None] * g['n']   # α* prima dello smorzamento: i due termini dell'obiettivo (diagnostica, passo 9)
        Js_rel = float(np.sum((np.roll(Rs, -1, axis=0) - Rs) ** 2) / o['Js0'])
        Jk_rel = float(k_qp @ k_qp / o['Jk0'])
        c = damping[k - 1] if k <= len(damping) else 1.0
        at = c * a
        R = P + at[:, None] * g['n']
        k_lin = o['kref'] + o['Ek'] @ at
        k_ex = exact_curvature(R, o['M'], o['D1'])
        dk = float(np.abs(k_lin - k_ex).max())
        history.append(dict(k=k, c=c, n=len(P), dkappa=dk, J=float(0.5 * at @ o['H'] @ at + o['f'] @ at + o['const']),
                            sum_k2_exact=float(k_ex @ k_ex), kmax_exact=float(np.abs(k_ex).max()),
                            max_shift=float(np.abs(at).max()), gamma_max_deg=gmax, steer_active=steer_active,
                            Js_rel=Js_rel, Jk_rel=Jk_rel,
                            active=float(np.mean((np.abs(a - lo) < 1e-6) | (np.abs(a - up) < 1e-6))),
                            line=R, time=time.perf_counter() - t0))
        P = resample_closed(R, ds)
        if c == 1.0 and dk < stop_dkappa:
            return P, history, True, norm
    return P, history, False, norm


def speed_profile(P, kappa, a_x_max, a_y_max, v_max):
    """
    Profilo di velocità avanti-indietro con ellisse g-g (spec, "Profilo di velocità"; Heilmeier sez. 3.5).
    Solo per stimare T e ordinare le linee: non si pubblica.

    P (N, 2) linea chiusa (senza ripetere il primo punto), kappa (N,) curvatura esatta nei nodi.
    v_lim,i = min(v_max, √(a_y,max/|κ_i|)). Avanti: v²_{i+1} = min(v²_lim, v²_i + 2 Δs_i a_libera(i)); indietro:
    v²_i = min(v²_i, v²_{i+1} + 2 Δs_i a_libera(i+1)), con a_libera = a_x,max √(1 − (v² κ / a_y,max)²) l'accelerazione
    che l'ellisse lascia nel nodo da cui si integra. Ogni passata fa due giri: la giunzione è coerente.
    Ritorna dict: v, v_lim (N,), a_x (N,) sul tratto i -> i+1, ds (N,), T (s).
    """
    kappa = np.abs(np.asarray(kappa, dtype=float))
    n = len(P)
    ds = np.hypot(*(np.roll(P, -1, axis=0) - P).T)
    v2_lim = np.minimum(v_max ** 2, a_y_max / np.maximum(kappa, 1e-12))
    v2 = v2_lim.copy()

    def free(v2_i, k_i):
        return a_x_max * np.sqrt(max(0.0, 1.0 - (v2_i * k_i / a_y_max) ** 2))

    for m in range(2 * n):
        i = m % n
        j = (i + 1) % n
        v2[j] = min(v2[j], v2[i] + 2 * ds[i] * free(v2[i], kappa[i]))
    for m in range(2 * n):
        i = (n - 1 - m) % n
        j = (i + 1) % n
        v2[i] = min(v2[i], v2[j] + 2 * ds[i] * free(v2[j], kappa[j]))
    v = np.sqrt(v2)
    vn = np.roll(v, -1)
    return dict(v=v, v_lim=np.sqrt(v2_lim), a_x=(vn ** 2 - v2) / (2 * ds), ds=ds,
                T=float(np.sum(2 * ds / (v + vn))))


def solve_raceline(P0, cones, car_width, a_f, a_r, half_small, half_big, d_map, d_track, ds, eps=0.0,
                   damping=(1 / 3, 2 / 3), stop_dkappa=0.005, max_iterations=10, step=0.1, max_width=10.0,
                   max_gamma=np.radians(80), slack=0.01, max_rounds=5, kappa_bound=None):
    """
    Iterazione con l'ingombro con γ (e, se kappa_bound non è None, il vincolo di sterzo nel QP), poi verifica
    esatta (spec, "Iterazione" punto 7).

    Giro 0: iterate dalla centerline P0 con lo smorzamento. Poi, finché la verifica esatta trova un nodo il cui
    rettangolo sta a meno di d_map + d_track dal quadrato di un cono (cioè sotto w_s,i dal centro, contando
    metà base), quel lato del nodo riceve un aumento di w_s pari al deficit più slack (sommato a quelli già
    dati), e iterate riparte dalla linea finale a passo intero (niente smorzamento: si è già vicini), con J⁰
    del giro 0. Gli aumenti stanno nelle posizioni dei nodi e passano ai nodi nuovi entro ds.
    Al più max_rounds giri di correzione.
    Curvatura: sulla linea finale si controlla la κ esatta della spline (|κ_i| ≤ κ_bound). Oggi solo verifica,
    senza correzione: la proposta di abbassare κ_bound nei nodi che sforano (come gli aumenti di w_s) aspetta
    la decisione dell'utente dopo la prova su A-E (2026-12-21).

    Ritorna (P, report): report con rounds (per giro: history, converged, contatti, deficit max, distanza
    minima), ok (nessun contatto alla fine), d_left, d_right, heading, nearest, squares, extra; kappa (κ esatta
    nei nodi), kappa_over (nodi con |κ| > kappa_bound; vuoto senza vincolo).
    """
    footprint = (a_f, a_r, max_gamma)
    need = d_map + d_track
    squares = None
    extra = (np.zeros((0, 2)), np.zeros(0), np.zeros(0), ds)
    norm, P, rounds = None, np.asarray(P0, dtype=float), []
    for r in range(max_rounds + 1):
        P, hist, conv, norm = iterate(P, cones, car_width, half_small, half_big, d_map, d_track, ds, eps,
                                      damping if r == 0 else (), stop_dkappa, max_iterations, step, max_width,
                                      footprint, norm, extra, kappa_bound)
        if squares is None:  # i coni non cambiano: ordine e direzione dei bordi dal primo riferimento
            squares = cone_squares(track_geometry(np.asarray(P0, dtype=float), cones, step, max_width), cones,
                                   half_small, half_big)
        dL, dR, heading, nL, nR = footprint_clearance(P, squares, car_width, a_f, a_r)
        defL, defR = np.maximum(need - dL, 0), np.maximum(need - dR, 0)
        contact = (defL > 0) | (defR > 0)
        rounds.append(dict(history=hist, converged=conv, contacts=int(contact.sum()),
                           deficit_max=float(max(defL.max(), defR.max())), d_min=float(min(dL.min(), dR.min()))))
        if not contact.any() or r == max_rounds:
            break
        # aumenti già presenti sui nodi della linea finale, più il deficit trovato ora
        eL, eR = _extra_on_nodes(P, extra)
        eL = np.where(defL > 0, eL + defL + slack, eL)
        eR = np.where(defR > 0, eR + defR + slack, eR)
        keep = (eL > 0) | (eR > 0)
        extra = (P[keep], eL[keep], eR[keep], ds)
    kappa = exact_curvature(P, *spline_matrices(len(P)))
    over = np.flatnonzero(np.abs(kappa) > kappa_bound) if kappa_bound is not None else np.zeros(0, dtype=int)
    return P, dict(rounds=rounds, ok=not contact.any(), d_left=dL, d_right=dR, heading=heading,
                   nearest_left=nL, nearest_right=nR, squares=squares, extra=extra, need=need,
                   kappa=kappa, kappa_over=over)


def plan_raceline(cones, raw, par):
    """
    Ingresso del modulo, usato dal nodo: coni (K, 3) (x, y, colore) e centerline grezza (M, 2) -> raceline.

    par: dizionario dei parametri con i nomi di global_planner.yaml. Passi: centerline chiusa, solve_raceline
    con ingombro, verifica esatta e sterzo, profilo di velocità (solo per T, nel log).
    Ritorna (P, diag): P (N, 2) punti dell'asse posteriore, senza ripetere il primo in fondo; diag con i dati
    per il log. ValueError con il motivo se la centerline non chiude, il QP è impossibile, resta un contatto
    o la κ esatta supera κ_bound (G1, G2: la linea non va pubblicata).
    """
    t0 = time.perf_counter()
    P0, cl = closed_centerline(raw, cones, ds=par['ds'], cell=par['cl_cell'], coarse_smooth=par['cl_coarse_smooth'],
                               bin_len=par['cl_bin_len'], max_offset=par['cl_max_offset'], smooth=par['cl_smooth'])
    kb = float(np.tan(par['max_steering_angle']) / par['wheelbase'])
    try:
        P, rep = solve_raceline(P0, cones, par['car_width'], par['a_f'], par['a_r'], par['cone_half_base_small'],
                                par['cone_half_base_big'], par['d_map'], par['d_track'], par['ds'], par['epsilon'],
                                (par['damping_1'], par['damping_2']), par['stop_dkappa'], par['max_iterations'],
                                par['boundary_step'], par['max_width'], par['max_gamma'], par['footprint_slack'],
                                par['footprint_rounds'], kb)
    except ValueError as e:
        # Un riferimento già oltre κ_bound è il sospetto più probabile (C in FSDS, 2026-12-21: piega da 2.27 1/m).
        k0 = np.abs(exact_curvature(P0, *spline_matrices(len(P0))))
        i = int(np.argmax(k0))
        if k0[i] > kb:
            raise ValueError(f"{e}; probabile piega della centerline di riferimento in ({P0[i, 0]:.1f}, "
                             f"{P0[i, 1]:.1f}): |κ| {k0[i]:.3f} 1/m > κ_bound {kb:.3f}") from e
        raise
    if not rep['ok']:
        last = rep['rounds'][-1]
        raise ValueError(f"contatto ingombro-coni dopo {len(rep['rounds'])} giri di verifica: {last['contacts']} nodi, "
                         f"distanza minima {last['d_min']:.3f} m < {rep['need']:.3f} m")
    if len(rep['kappa_over']):
        raise ValueError(f"κ esatta oltre κ_bound {kb:.3f} in {len(rep['kappa_over'])} nodi "
                         f"(max {np.abs(rep['kappa']).max():.4f} 1/m)")
    sp = speed_profile(P, rep['kappa'], par['a_x_max'], par['a_y_max'], par['v_max'])
    diag = dict(n=len(P), length=float(sp['ds'].sum()), T=sp['T'], kappa_max=float(np.abs(rep['kappa']).max()),
                kappa_bound=kb, d_min=rep['rounds'][-1]['d_min'], centerline=cl,
                rounds=[dict(iterations=len(r['history']), converged=r['converged'], contacts=r['contacts'],
                             d_min=r['d_min'], dkappa=r['history'][-1]['dkappa'] if r['history'] else None)
                        for r in rep['rounds']],
                time=time.perf_counter() - t0)
    return P, diag
